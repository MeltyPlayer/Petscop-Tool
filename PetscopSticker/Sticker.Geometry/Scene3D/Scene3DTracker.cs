using Sticker.Core;

namespace Sticker.Geometry.Scene3D;

public readonly record struct ScenePoint3D(
    Vector3D WorldPos,
    float[] TemplateValuesPerScale,
    bool IsFloor,
    float BaseWeight);

public readonly record struct TrackedPose3D(
    Vector3D CameraPos,
    float FloorNcc,
    float RingNcc,
    float ResidualRmse,
    float InlierFraction,
    bool IsStep2Seeded);

public sealed record Scene3DResult(
    Camera3DModel Camera,
    Vector3D AnchorCamera,
    double FloorJunctionScreenY,
    IReadOnlyList<AlignedFrame> AlignedFrames,
    int TotalFrames,
    int RecoveredGapFrames,
    float MeanFloorNcc);

/// <summary>
/// Tracks the 3-DOF camera position (Cx, Cy, Cz) jointly across the brick floor (Z = ZFloor)
/// and the present front face (Y = 0) with Huber IRLS occlusion rejection, temporal seeding
/// from clean 2D detections, and bidirectional propagation across censored/occluded intervals.
/// </summary>
public sealed class Scene3DTracker
{
    public Camera3DModel Camera { get; }
    public Vector3D AnchorCamera { get; }
    public YuvFrame AnchorFrame { get; }
    public float AnchorCenterX { get; }
    public float AnchorCenterY { get; }
    public double FloorJunctionScreenY { get; }

    private readonly List<ScenePoint3D> _floorPoints;
    private readonly List<ScenePoint3D> _presentPoints;
    private readonly List<ScenePoint3D> _allPoints;
    private readonly float[] _anchorBlur2;

    // Coarse floor search patch inside anchorFrame
    private const int CoarsePatchX0 = 430;
    private const int CoarsePatchY0 = 550;
    private const int CoarsePatchW = 240;
    private const int CoarsePatchH = 104;
    private readonly float[] _coarseFloorPatch;
    private readonly float _coarsePatchMean;
    private readonly float _coarsePatchNorm;
    private readonly double _floorMeanDepth;

    public Scene3DTracker(
        Camera3DModel camera,
        YuvFrame anchorFrame,
        float anchorCenterX,
        float anchorCenterY,
        float anchorAppWidthPx,
        double floorJunctionScreenY,
        float[]? precomputedAnchorBlur2 = null)
    {
        Camera = camera;
        AnchorFrame = anchorFrame;
        AnchorCenterX = anchorCenterX;
        AnchorCenterY = anchorCenterY;
        FloorJunctionScreenY = floorJunctionScreenY;
        AnchorCamera = camera.InitCameraFromSticker(anchorCenterX, anchorCenterY, anchorAppWidthPx);

        _anchorBlur2 = precomputedAnchorBlur2 ?? StickerTemplate.GaussianBlur(anchorFrame.Y, anchorFrame.Width, anchorFrame.Height, 2.0f);
        _floorPoints = BuildFloorPoints();
        _presentPoints = BuildPresentPoints();
        _allPoints = new List<ScenePoint3D>(_floorPoints.Count + _presentPoints.Count);
        _allPoints.AddRange(_floorPoints);
        _allPoints.AddRange(_presentPoints);

        double depthSum = 0;
        foreach (var pt in _floorPoints)
        {
            (_, _, _, _, double zc) = camera.ProjectPoint(pt.WorldPos, AnchorCamera);
            depthSum += zc;
        }
        _floorMeanDepth = _floorPoints.Count > 0 ? depthSum / _floorPoints.Count : Math.Abs(AnchorCamera.Y);

        (_coarseFloorPatch, _coarsePatchMean, _coarsePatchNorm) = BuildCoarsePatch(anchorFrame);
    }

    public TrackedPose3D TrackFrame(
        YuvFrame frame,
        Vector3D initialCamera,
        bool floorOnly = false,
        bool tryCoarseFallback = true,
        double zPriorWeight = 2.0,
        float[]? precomputedFrameBlur2 = null)
    {
        var points = floorOnly ? _floorPoints : _allPoints;
        Vector3D bestCam = initialCamera;
        float[] blurred = precomputedFrameBlur2 ?? StickerTemplate.GaussianBlur(frame.Y, frame.Width, frame.Height, 2.0f);

        (Vector3D cam1, float nccF1, float nccR1, float rmse1, float inl1) =
            OptimizeCamera(frame, blurred, bestCam, points, zPriorWeight);

        if (tryCoarseFallback && nccF1 < 0.72f)
        {
            if (TryCoarseFloorInit(frame, out Vector3D coarseCam))
            {
                (Vector3D cam2, float nccF2, float nccR2, float rmse2, float inl2) =
                    OptimizeCamera(frame, blurred, coarseCam, points, zPriorWeight);
                if (nccF2 > nccF1)
                {
                    return new TrackedPose3D(cam2, nccF2, nccR2, rmse2, inl2, false);
                }
            }
        }

        return new TrackedPose3D(cam1, nccF1, nccR1, rmse1, inl1, false);
    }

    public Scene3DResult TrackSequence(
        IReadOnlyList<YuvFrame> allFrames,
        StickerTemplate template,
        IReadOnlyList<AlignedFrame> step2Frames,
        float anchorAppWidthPx)
    {
        var step2ByIndex = new Dictionary<int, AlignedFrame>(step2Frames.Count);
        foreach (AlignedFrame af in step2Frames)
        {
            step2ByIndex[af.Frame.FrameIndex] = af;
        }

        // Order allFrames by (SegmentName order in input, FrameIndex)
        var bySegment = new Dictionary<string, List<YuvFrame>>();
        var segmentOrder = new List<string>();
        foreach (YuvFrame f in allFrames)
        {
            if (!bySegment.TryGetValue(f.SegmentName, out var list))
            {
                list = new List<YuvFrame>();
                bySegment[f.SegmentName] = list;
                segmentOrder.Add(f.SegmentName);
            }
            list.Add(f);
        }

        var finalAligned = new List<AlignedFrame>(allFrames.Count);
        int recoveredGapCount = 0;
        double floorNccSum = 0;

        foreach (string seg in segmentOrder)
        {
            List<YuvFrame> frames = bySegment[seg].OrderBy(f => f.FrameIndex).ToList();
            int n = frames.Count;
            var poses = new TrackedPose3D?[n];

            // 1. Seed & polish frames with strong Step 2 detections
            for (int i = 0; i < n; i++)
            {
                if (!step2ByIndex.TryGetValue(frames[i].FrameIndex, out AlignedFrame? af)) continue;
                if (af.InlierFraction < 0.70f || af.NccScore < 0.75f) continue;

                (float sx, float sy) = HomographyTracker.GetLocalScale(af.Homography);
                float appScale = MathF.Sqrt(MathF.Max(sx * sy, 0.25f));
                Vector3D seed = Camera.InitCameraFromSticker(af.Homography[2], af.Homography[5], anchorAppWidthPx * appScale);
                TrackedPose3D polished = TrackFrame(frames[i], seed, floorOnly: false, tryCoarseFallback: false, zPriorWeight: 2.0);
                // Keep camera pose consistent: if joint polish drifted far from Step 2 center, keep seed or floor-regularized
                (double px, double py, _, _, _) = Camera.ProjectPoint(new Vector3D(0, 0, 0), polished.CameraPos);
                if (Math.Abs(px - af.Homography[2]) <= 3.0 && Math.Abs(py - af.Homography[5]) <= 3.0)
                {
                    poses[i] = polished with { IsStep2Seeded = true };
                }
                else
                {
                    // Evaluate RawY-normalized residual at seed so ScaleWeighting matches Scene3D frames
                    poses[i] = new TrackedPose3D(seed, polished.FloorNcc, af.NccScore, 0.08f, af.InlierFraction, true);
                }
            }

            // 2. Forward & backward bidirectional propagation across unseeded gaps (censored/occluded frames)
            var fwd = new TrackedPose3D?[n];
            Vector3D? prevCam = null;
            for (int i = 0; i < n; i++)
            {
                if (poses[i] is { } seeded)
                {
                    fwd[i] = seeded;
                    prevCam = seeded.CameraPos;
                    continue;
                }

                Vector3D init = prevCam ?? AnchorCamera;
                TrackedPose3D tracked = TrackFrame(frames[i], init, floorOnly: false, tryCoarseFallback: prevCam is null, zPriorWeight: 3.0);
                if (tracked.FloorNcc >= 0.70f)
                {
                    fwd[i] = tracked;
                    prevCam = tracked.CameraPos;
                }
            }

            var bwd = new TrackedPose3D?[n];
            Vector3D? nextCam = null;
            for (int i = n - 1; i >= 0; i--)
            {
                if (poses[i] is { } seeded)
                {
                    bwd[i] = seeded;
                    nextCam = seeded.CameraPos;
                    continue;
                }

                if (nextCam is not { } nCam) continue;
                TrackedPose3D tracked = TrackFrame(frames[i], nCam, floorOnly: false, tryCoarseFallback: false, zPriorWeight: 3.0);
                if (tracked.FloorNcc >= 0.70f)
                {
                    bwd[i] = tracked;
                    nextCam = tracked.CameraPos;
                }
            }

            for (int i = 0; i < n; i++)
            {
                TrackedPose3D? chosen = poses[i];
                if (chosen is null)
                {
                    TrackedPose3D? fCand = fwd[i];
                    TrackedPose3D? bCand = bwd[i];
                    if (fCand is not null && bCand is not null)
                    {
                        chosen = fCand.Value.FloorNcc >= bCand.Value.FloorNcc ? fCand : bCand;
                    }
                    else
                    {
                        chosen = fCand ?? bCand;
                    }
                    if (chosen is not null && !step2ByIndex.ContainsKey(frames[i].FrameIndex))
                    {
                        recoveredGapCount++;
                    }
                }

                if (chosen is not { } p) continue;

                // Reject blackouts / non-present frames where floor match failed or sticker sits completely offscreen
                if (p.FloorNcc < 0.70f && !p.IsStep2Seeded) continue;
                (double scx, double scy, _, _, double szc) = Camera.ProjectPoint(new Vector3D(0, 0, 0), p.CameraPos);
                if (szc < 1.0 || scx < 25 || scx > Camera.VideoWidth - 25 || scy < 25 || scy > Camera.VideoHeight - 25) continue;

                double[] h3d = Camera.ComputePlaneHomography(AnchorCamera, AnchorCenterX, AnchorCenterY, p.CameraPos);
                (float gain, float gradU, float gradV, float bias) = PhotometricNormalizer.FitSpotlightRamp(frames[i], template, h3d);
                (float rmse, float inlFrac) = EvaluateStickerRingResidual(frames[i], template, h3d, gain, gradU, gradV, bias);

                // Accept if clean ring inliers OR strong floor+ring lock (allowing partial upper censor overlap!)
                if (inlFrac < 0.45f || rmse > 0.22f) continue;

                floorNccSum += p.FloorNcc;
                finalAligned.Add(new AlignedFrame(
                    frames[i],
                    h3d,
                    gain,
                    gradU,
                    gradV,
                    bias,
                    Math.Max(p.FloorNcc, p.RingNcc),
                    rmse,
                    inlFrac,
                    1.0f));
            }
        }

        float meanFloorNcc = finalAligned.Count > 0 ? (float)(floorNccSum / finalAligned.Count) : 0.0f;
        return new Scene3DResult(Camera, AnchorCamera, FloorJunctionScreenY, finalAligned, allFrames.Count, recoveredGapCount, meanFloorNcc);
    }

    private (Vector3D Camera, float FloorNcc, float RingNcc, float Rmse, float InlierFraction) OptimizeCamera(
        YuvFrame frame,
        float[] frameBlur2,
        Vector3D initCam,
        IReadOnlyList<ScenePoint3D> points,
        double zPriorWeight)
    {
        double cx = initCam.X, cy = initCam.Y, cz = initCam.Z;
        double gain = 1.0, bias = 0.0;
        int w = frame.Width;
        int h = frame.Height;

        double[,] ata = new double[5, 5];
        double[] atb = new double[5];
        double[] dp = new double[5];

        for (int scaleIdx = 0; scaleIdx < 2; scaleIdx++)
        {
            float[] src = scaleIdx == 0 ? frameBlur2 : frame.Y;
            int maxIter = scaleIdx == 0 ? 12 : 15;

            for (int iter = 0; iter < maxIter; iter++)
            {
                Array.Clear(ata);
                Array.Clear(atb);
                int count = 0;
                var curCam = new Vector3D(cx, cy, cz);

                for (int pi = 0; pi < points.Count; pi++)
                {
                    ScenePoint3D pt = points[pi];
                    (double sx, double sy, double xc, double yc, double zc) = Camera.ProjectPoint(pt.WorldPos, curCam);
                    if (zc <= 1.0 || sx < 2.0 || sx > w - 3.0 || sy < 2.0 || sy > h - 3.0) continue;

                    float fx = (float)sx;
                    float fy = (float)sy;
                    float iw = YuvFrame.BilinearSample(src, w, h, fx, fy);

                    // Ignore censor box and blackout border regions
                    if (iw <= 0.015f) continue;

                    float ix = 0.5f * (YuvFrame.BilinearSample(src, w, h, fx + 1.0f, fy) - YuvFrame.BilinearSample(src, w, h, fx - 1.0f, fy));
                    float iy = 0.5f * (YuvFrame.BilinearSample(src, w, h, fx, fy + 1.0f) - YuvFrame.BilinearSample(src, w, h, fx, fy - 1.0f));

                    float tVal = pt.TemplateValuesPerScale[scaleIdx];
                    double r = iw - (gain * tVal + bias);
                    double absR = Math.Abs(r);
                    double huber = absR <= 0.035 ? 1.0 : 0.035 / (absR * Math.Sqrt(absR) + 1e-6);
                    double shadowAtten = iw < 0.03f ? 0.25 : 1.0;
                    double wt = pt.BaseWeight * huber * shadowAtten;

                    CameraJacobian2x3 jac = Camera.ComputeProjectionJacobian(xc, yc, zc);
                    double j0 = ix * jac.DSxDCx + iy * jac.DSyDCx;
                    double j1 = ix * jac.DSxDCy + iy * jac.DSyDCy;
                    double j2 = ix * jac.DSxDCz + iy * jac.DSyDCz;
                    double j3 = -tVal;
                    const double j4 = -1.0;

                    double[] jRow = [j0, j1, j2, j3, j4];
                    for (int a = 0; a < 5; a++)
                    {
                        atb[a] -= wt * jRow[a] * r;
                        for (int b = a; b < 5; b++)
                        {
                            ata[a, b] += wt * jRow[a] * jRow[b];
                        }
                    }
                    count++;
                }

                if (count < 25) break;

                for (int a = 0; a < 5; a++)
                {
                    for (int b = 0; b < a; b++) ata[a, b] = ata[b, a];
                }

                // Anchor Cz regularization + mild damping
                ata[0, 0] += 1e-3;
                ata[1, 1] += 1e-3;
                ata[2, 2] += zPriorWeight;
                atb[2] -= zPriorWeight * (cz - AnchorCamera.Z);
                ata[3, 3] += 1e-2;
                ata[4, 4] += 1e-2;

                if (!LinearSolver.TrySolve(ata, atb, dp)) break;

                cx += dp[0];
                cy += dp[1];
                cz += dp[2];
                gain = Math.Clamp(gain + dp[3], 0.35, 2.5);
                bias = Math.Clamp(bias + dp[4], -0.3, 0.3);

                if (Math.Max(Math.Max(Math.Abs(dp[0]), Math.Abs(dp[1])), Math.Abs(dp[2])) < 2e-4) break;
            }
        }

        var finalCam = new Vector3D(cx, cy, cz);
        float floorNcc = ComputePointCloudNcc(frame.Y, w, h, _floorPoints, finalCam);
        float ringNcc = ComputePointCloudNcc(frame.Y, w, h, _presentPoints, finalCam);
        (float err, float inl) = ComputePointCloudRmse(frame.Y, w, h, points, finalCam, (float)gain, (float)bias);
        return (finalCam, floorNcc, ringNcc, err, inl);
    }

    private float ComputePointCloudNcc(float[] plane, int w, int h, IReadOnlyList<ScenePoint3D> pts, Vector3D cam)
    {
        double sumT = 0, sumI = 0, sumTT = 0, sumII = 0, sumTI = 0;
        int n = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            (double sx, double sy, _, _, double zc) = Camera.ProjectPoint(pts[i].WorldPos, cam);
            if (zc <= 1.0 || sx < 2 || sx > w - 3 || sy < 2 || sy > h - 3) continue;
            float iw = YuvFrame.BilinearSample(plane, w, h, (float)sx, (float)sy);
            if (iw <= 0.015f) continue;
            float t = pts[i].TemplateValuesPerScale[1];
            sumT += t;
            sumI += iw;
            sumTT += t * t;
            sumII += iw * iw;
            sumTI += t * iw;
            n++;
        }
        if (n < 25) return 0.0f;
        double meanT = sumT / n;
        double meanI = sumI / n;
        double cov = sumTI - n * meanT * meanI;
        double varT = Math.Max(sumTT - n * meanT * meanT, 0.0);
        double varI = Math.Max(sumII - n * meanI * meanI, 0.0);
        double denom = Math.Sqrt(varT * varI);
        return denom > 1e-6 ? (float)(cov / denom) : 0.0f;
    }

    private (float Rmse, float InlierFrac) ComputePointCloudRmse(
        float[] plane, int w, int h, IReadOnlyList<ScenePoint3D> pts, Vector3D cam, float gain, float bias)
    {
        double sq = 0;
        int n = 0, inl = 0;
        for (int i = 0; i < pts.Count; i++)
        {
            (double sx, double sy, _, _, double zc) = Camera.ProjectPoint(pts[i].WorldPos, cam);
            if (zc <= 1.0 || sx < 2 || sx > w - 3 || sy < 2 || sy > h - 3) continue;
            float iw = YuvFrame.BilinearSample(plane, w, h, (float)sx, (float)sy);
            if (iw <= 0.015f) continue;
            double r = Math.Abs(iw - (gain * pts[i].TemplateValuesPerScale[1] + bias));
            sq += r * r;
            if (r < 0.08) inl++;
            n++;
        }
        return n > 0 ? ((float)Math.Sqrt(sq / n), (float)inl / n) : (1.0f, 0.0f);
    }

    private (float Rmse, float InlierFrac) EvaluateStickerRingResidual(
        YuvFrame frame, StickerTemplate template, double[] h3d,
        float gain, float gradU, float gradV, float bias)
    {
        float invRx = 1.0f / template.OvalRadiusX;
        float invRy = 1.0f / template.OvalRadiusY;
        double sq = 0, wSum = 0, wInl = 0;

        var tempAf = new AlignedFrame(frame, h3d, gain, gradU, gradV, bias, 0, 0, 0, 0);
        for (int ty = 0; ty < template.Height; ty += 2)
        {
            float v = ty - template.HalfHeight;
            float vn = v * invRy;
            for (int tx = 0; tx < template.Width; tx += 2)
            {
                int tidx = ty * template.Width + tx;
                float u = tx - template.HalfWidth;
                float un = u * invRx;
                float r2 = un * un + vn * vn;
                // Only evaluate over the oval ring itself + lower margin so censor box on upper ribbon never penalizes!
                if (r2 < 0.55f || r2 > 1.35f) continue;

                (float sx, float sy) = HomographyTracker.WarpPoint(h3d, u, v);
                if (sx < 1 || sx > frame.Width - 2 || sy < 1 || sy > frame.Height - 2) continue;

                float obs = frame.SampleYBilinear(sx, sy);
                if (obs <= 0.012f && v < -12.0f) continue;

                float normObs = PhotometricNormalizer.NormalizePixel(tempAf, obs, un, vn);
                float err = MathF.Abs(normObs - template.RawY[tidx]);
                sq += err * err;
                wSum += 1.0;
                if (err < 0.14f) wInl += 1.0;
            }
        }

        if (wSum < 15.0) return (1.0f, 0.0f);
        return ((float)Math.Sqrt(sq / wSum), (float)(wInl / wSum));
    }

    private bool TryCoarseFloorInit(YuvFrame frame, out Vector3D cameraPos)
    {
        double bestNcc = -1.0;
        int bestDx = 0, bestDy = 0;
        int w = frame.Width;
        int h = frame.Height;

        for (int dy = -64; dy <= 64; dy += 4)
        {
            int y0 = CoarsePatchY0 + dy;
            if (y0 < 16 || y0 + CoarsePatchH > h - 16) continue;
            for (int dx = -240; dx <= 240; dx += 4)
            {
                int x0 = CoarsePatchX0 + dx;
                if (x0 < 16 || x0 + CoarsePatchW > w - 16) continue;

                double sumI = 0, sumII = 0, sumTI = 0;
                int k = 0;
                for (int py = 0; py < CoarsePatchH; py += 4)
                {
                    int row = (y0 + py) * w + x0;
                    for (int px = 0; px < CoarsePatchW; px += 4)
                    {
                        float p = frame.Y[row + px];
                        float t = _coarseFloorPatch[k++];
                        sumI += p;
                        sumII += p * p;
                        sumTI += t * p;
                    }
                }

                if (k == 0) continue;
                double meanI = sumI / k;
                if (meanI < 0.025) continue;

                double cov = sumTI - k * _coarsePatchMean * meanI;
                double varI = Math.Max(sumII - k * meanI * meanI, 0.0);
                double denom = _coarsePatchNorm * Math.Sqrt(varI);
                if (denom < 1e-6) continue;
                double ncc = cov / denom;
                if (ncc > bestNcc)
                {
                    bestNcc = ncc;
                    bestDx = dx;
                    bestDy = dy;
                }
            }
        }

        if (bestNcc < 0.50)
        {
            cameraPos = AnchorCamera;
            return false;
        }

        Vector3D patchCenter = Camera.UnprojectToFloor(
            CoarsePatchX0 + CoarsePatchW * 0.5,
            CoarsePatchY0 + CoarsePatchH * 0.5,
            AnchorCamera);
        (_, _, double pxc, double pyc, double pzc) = Camera.ProjectPoint(patchCenter, AnchorCamera);
        CameraJacobian2x3 pJac = Camera.ComputeProjectionJacobian(pxc, pyc, pzc);
        double dCy = Math.Abs(pJac.DSyDCy) > 1e-6 ? bestDy / pJac.DSyDCy : 0.0;
        double dCx = Math.Abs(pJac.DSxDCx) > 1e-6 ? (bestDx - pJac.DSxDCy * dCy) / pJac.DSxDCx : 0.0;
        cameraPos = new Vector3D(AnchorCamera.X + dCx, AnchorCamera.Y + dCy, AnchorCamera.Z);
        return true;
    }

    private List<ScenePoint3D> BuildFloorPoints()
    {
        var pts = new List<ScenePoint3D>(800);
        int w = AnchorFrame.Width;
        int h = AnchorFrame.Height;
        int yStart = Math.Clamp((int)Math.Ceiling(FloorJunctionScreenY) + 12, 360, 620);

        for (int y = yStart; y <= h - 32; y += 6)
        {
            for (int x = 48; x <= w - 80; x += 6)
            {
                if (x < 360 && y < 140) continue; // HUD region
                float lum = AnchorFrame.Y[y * w + x];
                if (lum <= 0.025f) continue;

                Vector3D world = Camera.UnprojectToFloor(x, y, AnchorCamera);
                float tBlur = YuvFrame.BilinearSample(_anchorBlur2, w, h, x, y);
                pts.Add(new ScenePoint3D(world, [tBlur, lum], true, 1.0f));
            }
        }

        // Also sample unoccluded mid-right floor right of the present
        int rightStart = (int)Math.Ceiling(AnchorCenterX + 120.0f);
        for (int y = Math.Max(340, yStart - 160); y < yStart; y += 6)
        {
            for (int x = rightStart; x <= Math.Min(w - 180, 740); x += 6)
            {
                float lum = AnchorFrame.Y[y * w + x];
                if (lum <= 0.025f) continue;

                Vector3D world = Camera.UnprojectToFloor(x, y, AnchorCamera);
                float tBlur = YuvFrame.BilinearSample(_anchorBlur2, w, h, x, y);
                pts.Add(new ScenePoint3D(world, [tBlur, lum], true, 1.0f));
            }
        }

        return pts;
    }

    private List<ScenePoint3D> BuildPresentPoints()
    {
        var pts = new List<ScenePoint3D>(250);
        int w = AnchorFrame.Width;
        int h = AnchorFrame.Height;

        for (int v = -96; v <= 46; v += 5)
        {
            float sy = AnchorCenterY + v;
            if (sy < 10 || sy >= FloorJunctionScreenY - 3.0) continue;

            for (int u = -112; u <= 84; u += 5)
            {
                float sx = AnchorCenterX + u;
                if (sx < 10 || sx >= w - 10) continue;

                float r2 = (u / 38.0f) * (u / 38.0f) + (v / 24.0f) * (v / 24.0f);
                if (r2 < 0.85f) continue; // keep text interior untouched

                float lum = AnchorFrame.SampleYBilinear(sx, sy);
                if (lum <= 0.02f) continue;

                Vector3D world = Camera.UnprojectToFrontPlane(sx, sy, AnchorCamera);
                float tBlur = YuvFrame.BilinearSample(_anchorBlur2, w, h, sx, sy);
                pts.Add(new ScenePoint3D(world, [tBlur, lum], false, 1.4f));
            }
        }

        return pts;
    }

    private static (float[] Patch, float Mean, float Norm) BuildCoarsePatch(YuvFrame frame)
    {
        var vals = new List<float>((CoarsePatchW / 4 + 1) * (CoarsePatchH / 4 + 1));
        double sum = 0, sum2 = 0;
        for (int py = 0; py < CoarsePatchH; py += 4)
        {
            int row = (CoarsePatchY0 + py) * frame.Width + CoarsePatchX0;
            for (int px = 0; px < CoarsePatchW; px += 4)
            {
                float v = frame.Y[row + px];
                vals.Add(v);
                sum += v;
                sum2 += v * v;
            }
        }
        float mean = (float)(sum / Math.Max(vals.Count, 1));
        float norm = MathF.Sqrt((float)Math.Max(sum2 - vals.Count * mean * mean, 1e-6));
        return (vals.ToArray(), mean, norm);
    }
}
