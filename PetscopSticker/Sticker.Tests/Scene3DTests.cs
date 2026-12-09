using Sticker.Core;
using Sticker.Geometry;
using Sticker.Geometry.Scene3D;

namespace Sticker.Tests;

public class Scene3DTests
{
    [Fact]
    public void Camera3DModel_AnalyticalJacobian_MatchesCentralFiniteDifferences()
    {
        var camModel = new Camera3DModel(fovDegrees: 32.0, pitchDegrees: -22.5, zFloor: -0.72);
        Vector3D cam = camModel.InitCameraFromSticker(225.0, 460.0, 86.0);
        var pt = new Vector3D(0.45, -1.2, -0.52);

        (_, _, double xc, double yc, double zc) = camModel.ProjectPoint(pt, cam);
        CameraJacobian2x3 ana = camModel.ComputeProjectionJacobian(xc, yc, zc);

        const double eps = 1e-5;
        (double pxp, double pyp, _, _, _) = camModel.ProjectPoint(pt, cam with { X = cam.X + eps });
        (double pxm, double pym, _, _, _) = camModel.ProjectPoint(pt, cam with { X = cam.X - eps });
        (double qxp, double qyp, _, _, _) = camModel.ProjectPoint(pt, cam with { Y = cam.Y + eps });
        (double qxm, double qym, _, _, _) = camModel.ProjectPoint(pt, cam with { Y = cam.Y - eps });
        (double rxp, double ryp, _, _, _) = camModel.ProjectPoint(pt, cam with { Z = cam.Z + eps });
        (double rxm, double rym, _, _, _) = camModel.ProjectPoint(pt, cam with { Z = cam.Z - eps });

        Assert.InRange(Math.Abs(ana.DSxDCx - (pxp - pxm) / (2 * eps)), 0.0, 1e-6);
        Assert.InRange(Math.Abs(ana.DSyDCx - (pyp - pym) / (2 * eps)), 0.0, 1e-6);
        Assert.InRange(Math.Abs(ana.DSxDCy - (qxp - qxm) / (2 * eps)), 0.0, 1e-6);
        Assert.InRange(Math.Abs(ana.DSyDCy - (qyp - qym) / (2 * eps)), 0.0, 1e-6);
        Assert.InRange(Math.Abs(ana.DSxDCz - (rxp - rxm) / (2 * eps)), 0.0, 1e-6);
        Assert.InRange(Math.Abs(ana.DSyDCz - (ryp - rym) / (2 * eps)), 0.0, 1e-6);
    }

    [Fact]
    public void Camera3DModel_PlaneHomography_MatchesExact3DProjection()
    {
        var camModel = new Camera3DModel(fovDegrees: 30.0, pitchDegrees: -22.5, zFloor: -0.70);
        const float anchorX = 218.0f;
        const float anchorY = 464.8f;
        Vector3D anchorC = camModel.InitCameraFromSticker(anchorX, anchorY, 86.0);
        Vector3D movedC = new(anchorC.X + 1.15, anchorC.Y - 1.85, anchorC.Z + 0.12);

        double[] h3d = camModel.ComputePlaneHomography(anchorC, anchorX, anchorY, movedC);

        foreach ((float u, float v) in new[] { (0.0f, 0.0f), (-35.0f, -20.0f), (42.0f, 25.0f), (-20.0f, 18.0f) })
        {
            Vector3D worldPt = camModel.UnprojectToFrontPlane(anchorX + u, anchorY + v, anchorC);
            (double ex, double ey, _, _, _) = camModel.ProjectPoint(worldPt, movedC);
            (float hx, float hy) = HomographyTracker.WarpPoint(h3d, u, v);

            Assert.InRange(Math.Abs(hx - ex), 0.0, 1e-3);
            Assert.InRange(Math.Abs(hy - ey), 0.0, 1e-3);
        }
    }

    [Fact]
    public void Scene3DTracker_RecoversFullyOccludedStickerPoseFromFloorBricks()
    {
        var camModel = new Camera3DModel(fovDegrees: 30.0, pitchDegrees: -22.5, zFloor: -0.72);
        const float anchorX = 220.0f;
        const float anchorY = 462.0f;
        const float appWidth = 86.0f;
        Vector3D anchorC = camModel.InitCameraFromSticker(anchorX, anchorY, appWidth);
        const float junctionY = 515.0f;

        YuvFrame anchorFrame = RenderSynthetic3DRoomFrame(camModel, anchorC, junctionY, blackOutSticker: false);

        // Move camera in (X, Y) AND completely censor-blackout the entire sticker & box front!
        Vector3D trueMovedC = new(anchorC.X + 0.85, anchorC.Y - 0.55, anchorC.Z);
        YuvFrame occludedFrame = RenderSynthetic3DRoomFrame(camModel, trueMovedC, junctionY, blackOutSticker: true);
        (double expectedSx, double expectedSy, _, _, _) = camModel.ProjectPoint(new Vector3D(0, 0, 0), trueMovedC);

        var tracker = new Scene3DTracker(camModel, anchorFrame, anchorX, anchorY, appWidth, junctionY);
        TrackedPose3D tracked = tracker.TrackFrame(
            occludedFrame,
            anchorC,
            floorOnly: false,
            tryCoarseFallback: true,
            zPriorWeight: 4.0);

        (double predSx, double predSy, _, _, _) = camModel.ProjectPoint(new Vector3D(0, 0, 0), tracked.CameraPos);
        Assert.True(tracked.FloorNcc > 0.90f, $"FloorNCC was {tracked.FloorNcc:F3}");
        Assert.InRange(Math.Abs(predSx - expectedSx), 0.0, 0.50);
        Assert.InRange(Math.Abs(predSy - expectedSy), 0.0, 0.50);
    }

    private static YuvFrame RenderSynthetic3DRoomFrame(Camera3DModel model, Vector3D cam, float junctionY, bool blackOutSticker)
    {
        int w = model.VideoWidth;
        int h = model.VideoHeight;
        float[] yPlane = new float[w * h];
        float[] cbPlane = new float[(w / 2) * (h / 2)];
        float[] crPlane = new float[(w / 2) * (h / 2)];

        // Determine floor cutoff on screen by projecting a point on Z=ZFloor at Y=0..+8
        for (int py = 0; py < h; py++)
        {
            for (int px = 0; px < w; px++)
            {
                Vector3D pf = model.UnprojectToFloor(px, py, cam);
                double luma = 0.05;

                // Brick pattern on floor for Y <= +4 (in front of present/back wall) and py >= junctionY - 45
                if (pf.Y < 4.5 && py >= 280)
                {
                    double bx = Math.Sin(pf.X * 6.5) * Math.Cos(pf.Y * 4.5);
                    double lowFreq = Math.Cos(pf.X * 0.55 + 0.4) * Math.Sin(pf.Y * 0.45);
                    double mortar = (Math.Abs(((pf.X * 1.4) % 1.0 + 1.0) % 1.0 - 0.5) > 0.42
                                  || Math.Abs(((pf.Y * 2.2) % 1.0 + 1.0) % 1.0 - 0.5) > 0.42) ? -0.06 : 0.06;
                    luma = 0.24 + 0.07 * bx + 0.09 * lowFreq + mortar;
                }

                // Present box front face on Y=0: X in [-1.2, 1.2], Z in [ZFloor, 0.9]
                Vector3D pp = model.UnprojectToFrontPlane(px, py, cam);
                if (pp.X >= -1.2 && pp.X <= 1.2 && pp.Z >= model.ZFloor && pp.Z <= 0.9)
                {
                    if (blackOutSticker)
                    {
                        luma = 0.0; // TV-black censor box covering the entire present front face!
                    }
                    else
                    {
                        double rn = (pp.X / 0.5) * (pp.X / 0.5) + (pp.Z / 0.32) * (pp.Z / 0.32);
                        luma = rn <= 1.0 && rn >= 0.72 ? 0.05 : 0.35;
                    }
                }

                yPlane[py * w + px] = (float)Math.Clamp(luma, 0.0, 0.95);
            }
        }

        return new YuvFrame(0, "synth", 0.0, 'I', 0, w, h, yPlane, cbPlane, crPlane);
    }
}

