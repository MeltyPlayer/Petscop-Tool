using Sticker.Core;

namespace Sticker.Geometry.Scene3D;

/// <summary>
/// Calibrates shared pinhole intrinsics (FovDegrees, PitchDegrees) and floor elevation ZFloor
/// directly from the anchor present-floor junction and clean Step 2 frames across depths/pans.
/// </summary>
public static class Scene3DCalibrator
{
    public static float DetectFloorJunctionY(YuvFrame anchorFrame, float anchorX, float anchorY)
    {
        int x0 = Math.Max(4, (int)MathF.Round(anchorX) - 32);
        int x1 = Math.Min(anchorFrame.Width - 5, (int)MathF.Round(anchorX) + 32);
        int yStart = Math.Max(6, (int)MathF.Round(anchorY) + 40);
        int yEnd = Math.Min(anchorFrame.Height - 6, (int)MathF.Round(anchorY) + 76);

        float bestScore = float.NegativeInfinity;
        int bestY = (int)MathF.Round(anchorY + 53.0f);

        for (int y = yStart; y <= yEnd; y++)
        {
            double upper = 0, lower = 0;
            int count = 0;
            for (int x = x0; x <= x1; x++)
            {
                upper += anchorFrame.Y[(y - 4) * anchorFrame.Width + x];
                lower += anchorFrame.Y[(y + 4) * anchorFrame.Width + x];
                count++;
            }
            float diff = (float)((upper - lower) / Math.Max(count, 1));
            if (diff > bestScore)
            {
                bestScore = diff;
                bestY = y;
            }
        }

        return bestScore > 0.015f ? bestY : anchorY + 53.0f;
    }

    public static Camera3DModel Calibrate(
        YuvFrame anchorFrame,
        float anchorX,
        float anchorY,
        float anchorAppWidthPx,
        IReadOnlyList<AlignedFrame> step2Frames)
    {
        float junctionY = DetectFloorJunctionY(anchorFrame, anchorX, anchorY);

        var clean = step2Frames
            .Where(f => f.NccScore >= 0.80f && f.InlierFraction >= 0.72f)
            .ToList();

        AlignedFrame? panProbe = clean
            .Where(f => Math.Abs(f.Homography[2] - anchorX) >= 55.0 && Math.Abs(HomographyTracker.GetLocalScale(f.Homography).ScaleX - 1.0f) < 0.06f)
            .OrderByDescending(f => Math.Abs(f.Homography[2] - anchorX) * f.InlierFraction)
            .FirstOrDefault();

        var depthProbes = SelectSpreadProbes(clean, 8);

        double bestFov = 30.0;
        double bestPitch = -22.5;
        double bestZFloor = SolveZFloor(30.0, -22.5, anchorX, anchorY, anchorAppWidthPx, junctionY);
        double bestLoss = double.MaxValue;

        if (panProbe is null && depthProbes.Count < 2)
        {
            return new Camera3DModel(bestFov, bestPitch, bestZFloor, anchorFrame.Width, anchorFrame.Height);
        }

        float[]? panBlur = panProbe is not null
            ? StickerTemplate.GaussianBlur(panProbe.Frame.Y, panProbe.Frame.Width, panProbe.Frame.Height, 2.0f)
            : null;
        float[] anchorBlur = StickerTemplate.GaussianBlur(anchorFrame.Y, anchorFrame.Width, anchorFrame.Height, 2.0f);

        void EvaluateGrid(double[] fovs, double[] pitches)
        {
            foreach (double fov in fovs)
            {
                foreach (double pitch in pitches)
                {
                    var baseCam = new Camera3DModel(fov, pitch, -0.70, anchorFrame.Width, anchorFrame.Height);
                    Vector3D anchorC = baseCam.InitCameraFromSticker(anchorX, anchorY, anchorAppWidthPx);
                    double zFloor = baseCam.SolveZFloorFromJunctionY(anchorC, junctionY);
                    var cam = baseCam.WithZFloor(zFloor);

                    double loss = 0.0;

                    // 1. Constant-Cz consistency across clean depth-varying Step 2 poses
                    if (depthProbes.Count >= 2)
                    {
                        double sumZ = 0, sumZ2 = 0;
                        foreach (AlignedFrame af in depthProbes)
                        {
                            (float sx, float sy) = HomographyTracker.GetLocalScale(af.Homography);
                            float appScale = MathF.Sqrt(MathF.Max(sx * sy, 0.25f));
                            Vector3D c = cam.InitCameraFromSticker(af.Homography[2], af.Homography[5], anchorAppWidthPx * appScale);
                            sumZ += c.Z;
                            sumZ2 += c.Z * c.Z;
                        }
                        double meanZ = sumZ / depthProbes.Count;
                        double varZ = Math.Max(sumZ2 / depthProbes.Count - meanZ * meanZ, 0.0);
                        loss += 16.0 * varZ;
                    }

                    // 2. Floor-only 2-frame pan-coupling accuracy against known panProbe center
                    if (panProbe is not null && panBlur is not null)
                    {
                        var tracker = new Scene3DTracker(cam, anchorFrame, anchorX, anchorY, anchorAppWidthPx, junctionY, anchorBlur);
                        (float psx, float psy) = HomographyTracker.GetLocalScale(panProbe.Homography);
                        float pScale = MathF.Sqrt(MathF.Max(psx * psy, 0.25f));
                        Vector3D pInit = cam.InitCameraFromSticker(panProbe.Homography[2], panProbe.Homography[5], anchorAppWidthPx * pScale);
                        // Start slightly displaced on X from anchor (forcing floor bricks to drive the lock)
                        Vector3D floorSeed = new(pInit.X, anchorC.Y, anchorC.Z);
                        TrackedPose3D tracked = tracker.TrackFrame(panProbe.Frame, floorSeed, floorOnly: true, tryCoarseFallback: false, zPriorWeight: 1e4, precomputedFrameBlur2: panBlur);
                        (double predX, double predY, _, _, _) = cam.ProjectPoint(new Vector3D(0, 0, 0), tracked.CameraPos);
                        double errX = predX - panProbe.Homography[2];
                        double errY = predY - panProbe.Homography[5];
                        loss += errX * errX + errY * errY;
                    }

                    if (loss < bestLoss)
                    {
                        bestLoss = loss;
                        bestFov = fov;
                        bestPitch = pitch;
                        bestZFloor = zFloor;
                    }
                }
            }
        }

        // Coarse pass
        EvaluateGrid([26.0, 28.0, 30.0, 32.0, 34.0, 36.0], [-25.0, -23.5, -22.0, -20.5, -19.0, -17.5]);
        // Fine pass around best
        EvaluateGrid(
            [bestFov - 1.0, bestFov - 0.5, bestFov, bestFov + 0.5, bestFov + 1.0],
            [bestPitch - 1.0, bestPitch - 0.5, bestPitch, bestPitch + 0.5, bestPitch + 1.0]);

        return new Camera3DModel(bestFov, bestPitch, bestZFloor, anchorFrame.Width, anchorFrame.Height);
    }

    private static double SolveZFloor(double fov, double pitch, float ax, float ay, float appW, float junctionY)
    {
        var cam = new Camera3DModel(fov, pitch);
        Vector3D ac = cam.InitCameraFromSticker(ax, ay, appW);
        return cam.SolveZFloorFromJunctionY(ac, junctionY);
    }

    private static List<AlignedFrame> SelectSpreadProbes(List<AlignedFrame> clean, int maxCount)
    {
        if (clean.Count <= maxCount) return clean;
        var sorted = clean.OrderBy(a => HomographyTracker.GetLocalScale(a.Homography).ScaleX).ToList();
        var picks = new List<AlignedFrame>(maxCount);
        for (int i = 0; i < maxCount; i++)
        {
            int idx = (int)Math.Round(i * (sorted.Count - 1.0) / Math.Max(maxCount - 1, 1));
            picks.Add(sorted[idx]);
        }
        return picks;
    }
}
