using Sticker.Core;

namespace Sticker.Geometry.Scene3D;

public readonly record struct Vector3D(double X, double Y, double Z);

public readonly record struct CameraJacobian2x3(
    double DSxDCx,
    double DSxDCy,
    double DSxDCz,
    double DSyDCx,
    double DSyDCy,
    double DSyDCz);

/// <summary>
/// Fixed-pitch, zero-yaw/roll pinhole camera model matching Petscop's world convention:
/// +X right, +Y forward into room, +Z up. World origin (0, 0, 0) is the sticker center
/// on the present front face (Y = 0), and the brick floor lies on Z = ZFloor.
/// </summary>
public sealed class Camera3DModel
{
    public int VideoWidth { get; }
    public int VideoHeight { get; }
    public double FovDegrees { get; }
    public double PitchDegrees { get; }
    public double ZFloor { get; }

    public double FocalPixels { get; }
    public double CosPitch { get; }
    public double SinPitch { get; }
    public double HalfWidth { get; }
    public double HalfHeight { get; }

    public Camera3DModel(
        double fovDegrees = 30.0,
        double pitchDegrees = -22.5,
        double zFloor = -0.70,
        int videoWidth = CalibratedConstants.VideoWidth,
        int videoHeight = CalibratedConstants.VideoHeight)
    {
        VideoWidth = videoWidth;
        VideoHeight = videoHeight;
        FovDegrees = fovDegrees;
        PitchDegrees = pitchDegrees;
        ZFloor = zFloor;

        HalfWidth = videoWidth * 0.5;
        HalfHeight = videoHeight * 0.5;
        double halfFovRad = fovDegrees * (Math.PI / 360.0);
        FocalPixels = HalfHeight / Math.Tan(halfFovRad);
        double pitchRad = pitchDegrees * (Math.PI / 180.0);
        CosPitch = Math.Cos(pitchRad);
        SinPitch = Math.Sin(pitchRad);
    }

    public (double Sx, double Sy, double Xc, double Yc, double Zc) ProjectPoint(Vector3D p, Vector3D cameraPos)
    {
        double dx = p.X - cameraPos.X;
        double dy = p.Y - cameraPos.Y;
        double dz = p.Z - cameraPos.Z;

        double xc = dx;
        double yc = -dy * SinPitch + dz * CosPitch;
        double zc = dy * CosPitch + dz * SinPitch;

        double invZ = 1.0 / Math.Max(zc, 1e-6);
        double sx = HalfWidth + FocalPixels * xc * invZ;
        double sy = HalfHeight - FocalPixels * yc * invZ;
        return (sx, sy, xc, yc, zc);
    }

    /// <summary>
    /// Analytical derivative d(sx, sy) / d(Cx, Cy, Cz) evaluated at camera-space coordinates (xc, yc, zc).
    /// </summary>
    public CameraJacobian2x3 ComputeProjectionJacobian(double xc, double yc, double zc)
    {
        double fz2 = FocalPixels / (zc * zc);
        return new CameraJacobian2x3(
            DSxDCx: -fz2 * zc,
            DSxDCy: fz2 * xc * CosPitch,
            DSxDCz: fz2 * xc * SinPitch,
            DSyDCx: 0.0,
            DSyDCy: -fz2 * (zc * SinPitch + yc * CosPitch),
            DSyDCz: -fz2 * (-zc * CosPitch + yc * SinPitch));
    }

    /// <summary>
    /// Initializes camera position C placing the sticker origin (0, 0, 0) at screen (sx, sy)
    /// with apparent horizontal sticker width appWidthPx (1.0 world unit wide).
    /// </summary>
    public Vector3D InitCameraFromSticker(double sx, double sy, double appWidthPx)
    {
        double depth = FocalPixels / Math.Max(appWidthPx, 1e-3);
        double rx = (sx - HalfWidth) / FocalPixels;
        double ry = (HalfHeight - sy) / FocalPixels;
        double dx = depth * rx;
        double dy = depth * (CosPitch - ry * SinPitch);
        double dz = depth * (SinPitch + ry * CosPitch);
        return new Vector3D(-dx, -dy, -dz);
    }

    public Vector3D UnprojectToFloor(double sx, double sy, Vector3D cameraPos)
    {
        (double dx, double dy, double dz) = ScreenRayDirection(sx, sy);
        double denom = Math.Abs(dz) < 1e-6 ? (dz >= 0 ? 1e-6 : -1e-6) : dz;
        double t = (ZFloor - cameraPos.Z) / denom;
        return new Vector3D(cameraPos.X + t * dx, cameraPos.Y + t * dy, ZFloor);
    }

    public Vector3D UnprojectToFrontPlane(double sx, double sy, Vector3D cameraPos)
    {
        (double dx, double dy, double dz) = ScreenRayDirection(sx, sy);
        double denom = Math.Abs(dy) < 1e-6 ? 1e-6 : dy;
        double t = -cameraPos.Y / denom;
        return new Vector3D(cameraPos.X + t * dx, 0.0, cameraPos.Z + t * dz);
    }

    /// <summary>
    /// Finds the world floor elevation Z = zFloor so that (0, 0, zFloor) below the sticker
    /// projects onto the measured box-floor junction scanline floorJunctionScreenY.
    /// </summary>
    public double SolveZFloorFromJunctionY(Vector3D anchorCamera, double floorJunctionScreenY)
    {
        double ry = (HalfHeight - floorJunctionScreenY) / FocalPixels;
        // On Y=0: Yc = ry * Zc => cy*sin + (zf - cz)*cos = ry * (-cy*cos + (zf - cz)*sin)
        double denom = CosPitch - ry * SinPitch;
        if (Math.Abs(denom) < 1e-6) denom = 1e-6;
        double dz = (-anchorCamera.Y * SinPitch - ry * anchorCamera.Y * CosPitch) / denom;
        return anchorCamera.Z + dz;
    }

    public Camera3DModel WithZFloor(double zFloor) =>
        new(FovDegrees, PitchDegrees, zFloor, VideoWidth, VideoHeight);

    /// <summary>
    /// Computes the exact 8-DOF 2D homography mapping template coordinates (u, v) to screen (sx, sy)
    /// induced by the Y=0 world plane moving from anchorCamera to currentCamera.
    /// </summary>
    public double[] ComputePlaneHomography(
        Vector3D anchorCamera,
        double anchorCenterX,
        double anchorCenterY,
        Vector3D currentCamera)
    {
        double[,] mAnchor = BuildFrontPlaneProjectionMatrix(anchorCamera);
        double[,] mCurrent = BuildFrontPlaneProjectionMatrix(currentCamera);
        if (!TryInvert3x3(mAnchor, out double[,] mAnchorInv))
        {
            return [1.0, 0.0, anchorCenterX, 0.0, 1.0, anchorCenterY, 0.0, 0.0];
        }

        double[,] sAnchor =
        {
            { 1.0, 0.0, anchorCenterX },
            { 0.0, 1.0, anchorCenterY },
            { 0.0, 0.0, 1.0 },
        };

        double[,] p = Multiply3x3(mCurrent, Multiply3x3(mAnchorInv, sAnchor));
        double norm = Math.Abs(p[2, 2]) < 1e-9 ? 1.0 : 1.0 / p[2, 2];
        return
        [
            p[0, 0] * norm, p[0, 1] * norm, p[0, 2] * norm,
            p[1, 0] * norm, p[1, 1] * norm, p[1, 2] * norm,
            p[2, 0] * norm, p[2, 1] * norm,
        ];
    }

    private (double Dx, double Dy, double Dz) ScreenRayDirection(double sx, double sy)
    {
        double rx = (sx - HalfWidth) / FocalPixels;
        double ry = (HalfHeight - sy) / FocalPixels;
        return (rx, -SinPitch * ry + CosPitch, CosPitch * ry + SinPitch);
    }

    private double[,] BuildFrontPlaneProjectionMatrix(Vector3D cam)
    {
        double ty = cam.Y * SinPitch - cam.Z * CosPitch;
        double tz = -cam.Y * CosPitch - cam.Z * SinPitch;

        return new double[,]
        {
            { FocalPixels, HalfWidth * SinPitch, -FocalPixels * cam.X + HalfWidth * tz },
            { 0.0, -FocalPixels * CosPitch + HalfHeight * SinPitch, -FocalPixels * ty + HalfHeight * tz },
            { 0.0, SinPitch, tz },
        };
    }

    private static double[,] Multiply3x3(double[,] a, double[,] b)
    {
        var r = new double[3, 3];
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
            {
                r[i, j] = a[i, 0] * b[0, j] + a[i, 1] * b[1, j] + a[i, 2] * b[2, j];
            }
        }
        return r;
    }

    private static bool TryInvert3x3(double[,] m, out double[,] inv)
    {
        double c00 = m[1, 1] * m[2, 2] - m[1, 2] * m[2, 1];
        double c01 = m[1, 2] * m[2, 0] - m[1, 0] * m[2, 2];
        double c02 = m[1, 0] * m[2, 1] - m[1, 1] * m[2, 0];
        double det = m[0, 0] * c00 + m[0, 1] * c01 + m[0, 2] * c02;
        if (Math.Abs(det) < 1e-12)
        {
            inv = new double[3, 3];
            return false;
        }

        double s = 1.0 / det;
        inv = new double[,]
        {
            { c00 * s, (m[0, 2] * m[2, 1] - m[0, 1] * m[2, 2]) * s, (m[0, 1] * m[1, 2] - m[0, 2] * m[1, 1]) * s },
            { c01 * s, (m[0, 0] * m[2, 2] - m[0, 2] * m[2, 0]) * s, (m[0, 2] * m[1, 0] - m[0, 0] * m[1, 2]) * s },
            { c02 * s, (m[0, 1] * m[2, 0] - m[0, 0] * m[2, 1]) * s, (m[0, 0] * m[1, 1] - m[0, 1] * m[1, 0]) * s },
        };
        return true;
    }
}

