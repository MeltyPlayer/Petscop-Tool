using Sticker.Core;
using Sticker.Geometry;

namespace Sticker.Reconstruction;

public sealed record OvalSharpnessMetrics(
    float RingMinLuma,
    float RingContrast,
    float EdgeMaxSlopePerVideoPx,
    float TransitionWidthVideoPx,
    float MeanRingObsRmse);

public sealed record CrispOvalResult(
    IReadOnlyList<AlignedFrame> RefinedFrames,
    float CalibratedSigmaH,
    float CalibratedSigmaV,
    float[] FinalHrY,
    OvalSharpnessMetrics BeforeMetrics,
    OvalSharpnessMetrics AfterMetrics);

/// <summary>
/// Optimizes oval-outline crispness via alternating self-sharpened ring target modeling,
/// per-frame sub-pixel (dx, dy) bundle adjustment in observation space (masked strictly to
/// the oval border ring + ribbon so the text interior stays unbiased), PSF (sigmaH, sigmaV)
/// calibration across all sharp frames, and ring-RMSE sharpness reweighting.
/// </summary>
public sealed class CrispOvalRefiner
{
    public CrispOvalResult RefineAndReconstruct(
        IReadOnlyList<AlignedFrame> initialFrames,
        StickerTemplate template,
        AspectRectifier rectifier,
        float[] initialPullY,
        float initSigmaH = 1.55f,
        float initSigmaV = 0.22f,
        float tvLambda = 0.0025f,
        int mapIterations = 220,
        int outerCycles = 2)
    {
        var curFrames = initialFrames.ToList();
        float curSigmaH = initSigmaH;
        float curSigmaV = initSigmaV;

        var initSolver = new MapSuperResolver(curSigmaH, curSigmaV);
        float[] curHrY = initSolver.Solve(curFrames, template, rectifier, initialPullY, iterations: 100, tvLambda: tvLambda);
        OvalSharpnessMetrics beforeMetrics = MeasureOvalSharpness(curHrY, template, rectifier, curFrames, initSolver);

        for (int cycle = 0; cycle < outerCycles; cycle++)
        {
            float[] crispTarget = BuildCrispRingTarget(curHrY, template, rectifier);

            // 1. Calibrate (sigmaH, sigmaV) directly on ring observations across sharpest frames
            (curSigmaH, curSigmaV) = CalibratePsfOnRing(crispTarget, curFrames, template, rectifier, curSigmaH, curSigmaV);
            var cycleSolver = new MapSuperResolver(curSigmaH, curSigmaV);

            // 2. Refine per-frame (h2, h5) sub-pixel alignment against exact ForwardSimulateRoi(crispTarget)
            //    and downweight motion-smeared / blurry frames cleanly.
            curFrames = BundleAdjustFrameShifts(crispTarget, curFrames, template, rectifier, cycleSolver);

            // 3. Re-solve MAP-SR on refined alignments & PSF with crisp ring sharpness
            int iters = (cycle == outerCycles - 1) ? mapIterations : 100;
            curHrY = cycleSolver.Solve(curFrames, template, rectifier, curHrY, iterations: iters, tvLambda: tvLambda);
        }

        var finalSolver = new MapSuperResolver(curSigmaH, curSigmaV);
        OvalSharpnessMetrics afterMetrics = MeasureOvalSharpness(curHrY, template, rectifier, curFrames, finalSolver);

        return new CrispOvalResult(curFrames, curSigmaH, curSigmaV, curHrY, beforeMetrics, afterMetrics);
    }

    /// <summary>
    /// Creates a crisp ring target over r^2 in [0.64..1.35] by clamping the ring border toward its
    /// dark black stroke and local surround, leaving the interior text (r^2 &lt; 0.62) untouched.
    /// </summary>
    public static float[] BuildCrispRingTarget(float[] hrY, StickerTemplate template, AspectRectifier rectifier)
    {
        int w = rectifier.HrWidth;
        int h = rectifier.HrHeight;
        float[] dst = (float[])hrY.Clone();

        float invRx = 1.0f / template.OvalRadiusX;
        float invRy = 1.0f / template.OvalRadiusY;

        var innerSamples = new List<float>();
        var outerSamples = new List<float>();
        var ringDarkSamples = new List<float>();

        for (int hy = 0; hy < h; hy++)
        {
            for (int hx = 0; hx < w; hx++)
            {
                (float u, float v) = rectifier.HrToTemplate(hx, hy);
                float r2 = (u * invRx) * (u * invRx) + (v * invRy) * (v * invRy);
                float val = hrY[hy * w + hx];

                if (r2 >= 0.45f && r2 <= 0.60f) innerSamples.Add(val);
                else if (r2 >= 1.38f && r2 <= 1.75f && u > -8.0f) outerSamples.Add(val);
                else if (r2 >= 0.80f && r2 <= 1.12f) ringDarkSamples.Add(val);
            }
        }

        if (innerSamples.Count < 20 || ringDarkSamples.Count < 20) return dst;

        innerSamples.Sort();
        outerSamples.Sort();
        ringDarkSamples.Sort();

        float whiteLevel = innerSamples[innerSamples.Count / 2];
        float grayOuter = outerSamples.Count > 10 ? outerSamples[outerSamples.Count / 2] : whiteLevel * 0.65f;
        float blackLevel = ringDarkSamples[(int)(ringDarkSamples.Count * 0.12)];

        float threshInner = 0.50f * (blackLevel + whiteLevel);
        float threshOuter = 0.50f * (blackLevel + grayOuter);

        for (int hy = 0; hy < h; hy++)
        {
            for (int hx = 0; hx < w; hx++)
            {
                (float u, float v) = rectifier.HrToTemplate(hx, hy);
                float r2 = (u * invRx) * (u * invRx) + (v * invRy) * (v * invRy);
                if (r2 < 0.62f || r2 > 1.36f) continue;

                int idx = hy * w + hx;
                float val = hrY[idx];
                bool isInnerSide = r2 < 0.96f;
                float thresh = isInnerSide ? threshInner : threshOuter;
                float highTarget = isInnerSide ? whiteLevel : val;

                // Smoothly blend 90% toward crisp step over transition zone while preserving exact staircase outline
                float sharpVal = val <= thresh ? blackLevel : highTarget;
                dst[idx] = 0.90f * sharpVal + 0.10f * val;
            }
        }

        return dst;
    }

    public static (float SigmaH, float SigmaV) CalibratePsfOnRing(
        float[] hrCrispRing,
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier,
        float initSigmaH,
        float initSigmaV)
    {
        var probeFrames = frames
            .Where(f => HomographyTracker.GetLocalScale(f.Homography).ScaleX >= 0.85f)
            .OrderByDescending(f => f.Weight)
            .Take(28)
            .ToList();
        if (probeFrames.Count == 0) probeFrames = frames.Take(Math.Min(20, frames.Count)).ToList();

        float bestSh = initSigmaH;
        float bestSv = initSigmaV;
        float bestErr = EvaluateRingRmseMean(hrCrispRing, probeFrames, template, rectifier, new MapSuperResolver(bestSh, bestSv));

        for (int pass = 0; pass < 2; pass++)
        {
            for (float sh = 1.05f; sh <= 1.851f; sh += 0.10f)
            {
                float err = EvaluateRingRmseMean(hrCrispRing, probeFrames, template, rectifier, new MapSuperResolver(sh, bestSv));
                if (err < bestErr) { bestErr = err; bestSh = sh; }
            }
            for (float sv = 0.15f; sv <= 0.451f; sv += 0.05f)
            {
                float err = EvaluateRingRmseMean(hrCrispRing, probeFrames, template, rectifier, new MapSuperResolver(bestSh, sv));
                if (err < bestErr) { bestErr = err; bestSv = sv; }
            }
        }

        return (bestSh, bestSv);
    }

    public static List<AlignedFrame> BundleAdjustFrameShifts(
        float[] hrCrispRing,
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier,
        MapSuperResolver solver)
    {
        var refined = new AlignedFrame[frames.Count];
        var ringRmses = new float[frames.Count];
        float invRx = 1.0f / template.OvalRadiusX;
        float invRy = 1.0f / template.OvalRadiusY;

        Parallel.For(0, frames.Count, i =>
        {
            AlignedFrame af = frames[i];
            double[] curH = (double[])af.Homography.Clone();
            float finalRmse = 0.25f;

            for (int step = 0; step < 3; step++)
            {
                AlignedFrame curAf = af with { Homography = curH };
                MapSuperResolver.FrameOperatorCache? c = solver.BuildCacheForFrame(curAf, template, rectifier);
                if (c is null) break;

                float[] sim = solver.ForwardSimulateRoi(hrCrispRing, rectifier.HrWidth, rectifier.HrHeight, c);

                double a00 = 1e-4, a01 = 0, a11 = 1e-4, b0 = 0, b1 = 0;
                double sq = 0;
                int count = 0;

                for (int py = 1; py < c.RoiH - 1; py++)
                {
                    int ny = py / CalibratedConstants.ScaleFactor;
                    for (int px = 1; px < c.RoiW - 1; px++)
                    {
                        int rIdx = py * c.RoiW + px;
                        if (!c.ValidMask[rIdx]) continue;
                        int nIdx = ny * c.RoiW + px;
                        if (!c.SampleInBounds[nIdx]) continue;

                        (float u, float v) = rectifier.HrToTemplate(c.SampleHx[nIdx], c.SampleHy[nIdx]);
                        float r2 = (u * invRx) * (u * invRx) + (v * invRy) * (v * invRy);
                        if (r2 < 0.65f || r2 > 1.34f) continue;

                        float residual = sim[rIdx] - c.ObsNormY[rIdx];
                        float absR = MathF.Abs(residual);
                        double huber = absR <= 0.045f ? 1.0 : 0.045 / absR;

                        float gx = 0.5f * (sim[rIdx + 1] - sim[rIdx - 1]);
                        float gy = 0.5f * (sim[rIdx + c.RoiW] - sim[rIdx - c.RoiW]);

                        a00 += huber * gx * gx;
                        a01 += huber * gx * gy;
                        a11 += huber * gy * gy;
                        b0 += huber * gx * residual;
                        b1 += huber * gy * residual;
                        sq += residual * residual;
                        count++;
                    }
                }

                if (count < 25) break;
                finalRmse = MathF.Sqrt((float)(sq / count));

                double det = a00 * a11 - a01 * a01;
                if (det < 1e-10) break;
                double dx = (a11 * b0 - a01 * b1) / det;
                double dy = (-a01 * b0 + a00 * b1) / det;
                dx = Math.Clamp(dx, -1.2, 1.2);
                dy = Math.Clamp(dy, -1.2, 1.2);

                curH[2] += dx;
                curH[5] += dy;

                if (Math.Abs(dx) < 0.01 && Math.Abs(dy) < 0.01) break;
            }

            (float gain, float gradU, float gradV, float bias) = PhotometricNormalizer.FitSpotlightRamp(af.Frame, template, curH);
            ringRmses[i] = finalRmse;
            refined[i] = af with
            {
                Homography = curH,
                Gain = gain,
                GradU = gradU,
                GradV = gradV,
                Bias = bias,
            };
        });

        // Lock common-mode translation gauge so hrCrispRing never drifts off template center across cycles,
        // and apply crispness-based reweighting preserving mean scale while suppressing smeared frames.
        double meanShiftX = 0, meanShiftY = 0;
        for (int i = 0; i < refined.Length; i++)
        {
            meanShiftX += refined[i].Homography[2] - frames[i].Homography[2];
            meanShiftY += refined[i].Homography[5] - frames[i].Homography[5];
        }
        meanShiftX /= Math.Max(refined.Length, 1);
        meanShiftY /= Math.Max(refined.Length, 1);

        float[] sortedRmse = ringRmses.OrderBy(r => r).ToArray();
        float medianRmse = Math.Max(sortedRmse[sortedRmse.Length / 2], 0.015f);
        for (int i = 0; i < refined.Length; i++)
        {
            double[] hAdj = (double[])refined[i].Homography.Clone();
            hAdj[2] -= meanShiftX;
            hAdj[5] -= meanShiftY;

            float ratio = ringRmses[i] / medianRmse;
            float sharpMult = ratio <= 1.15f ? 1.0f : 1.0f / (ratio * ratio);
            refined[i] = refined[i] with
            {
                Homography = hAdj,
                Weight = refined[i].Weight * Math.Clamp(sharpMult, 0.05f, 1.5f),
            };
        }

        return [.. refined];
    }

    public static OvalSharpnessMetrics MeasureOvalSharpness(
        float[] hrY,
        StickerTemplate template,
        AspectRectifier rectifier,
        IReadOnlyList<AlignedFrame> frames,
        MapSuperResolver solver)
    {
        int w = rectifier.HrWidth;
        int h = rectifier.HrHeight;
        int cy = h / 2;
        float invRx = 1.0f / template.OvalRadiusX;
        float invRy = 1.0f / template.OvalRadiusY;

        var inner = new List<float>();
        var ring = new List<float>();
        for (int hy = 0; hy < h; hy++)
        {
            for (int hx = 0; hx < w; hx++)
            {
                (float u, float v) = rectifier.HrToTemplate(hx, hy);
                float r2 = (u * invRx) * (u * invRx) + (v * invRy) * (v * invRy);
                if (r2 >= 0.45f && r2 <= 0.60f) inner.Add(hrY[hy * w + hx]);
                else if (r2 >= 0.80f && r2 <= 1.12f) ring.Add(hrY[hy * w + hx]);
            }
        }
        inner.Sort();
        ring.Sort();
        float white = inner.Count > 0 ? inner[inner.Count / 2] : 0.25f;
        float minRing = ring.Count > 0 ? ring[Math.Min(10, ring.Count / 20)] : 0.0f;
        float contrast = white - minRing;

        // Horizontal profile along middle row cy (left border u in [-58..-26]), step 4 HR px = 1 video px
        int stride = Math.Max(1, (int)MathF.Round(rectifier.Supersample));
        float maxSlope = 0.0f;
        var profile = new List<float>();
        for (int hx = Math.Max(stride, w / 2 - 58 * stride); hx <= Math.Min(w - stride - 1, w / 2 - 26 * stride); hx += stride)
        {
            float val = hrY[cy * w + hx];
            profile.Add(val);
            if (profile.Count >= 2)
            {
                maxSlope = MathF.Max(maxSlope, MathF.Abs(profile[^1] - profile[^2]));
            }
        }

        // Measure 10% -> 90% inner rising edge transition width in video px on left ring
        float lowT = minRing + 0.10f * contrast;
        float highT = minRing + 0.90f * contrast;
        int minIdx = profile.Count > 0 ? profile.IndexOf(profile.Min()) : 0;
        int i10 = minIdx, i90 = profile.Count - 1;
        for (int k = minIdx; k < profile.Count; k++)
        {
            if (profile[k] >= lowT) { i10 = k; break; }
        }
        for (int k = i10; k < profile.Count; k++)
        {
            if (profile[k] >= highT) { i90 = k; break; }
        }
        float transW = Math.Max(1, i90 - i10);

        float ringRmse = EvaluateRingRmseMean(hrY, frames.Take(Math.Min(40, frames.Count)).ToList(), template, rectifier, solver);
        return new OvalSharpnessMetrics(minRing, contrast, maxSlope, transW, ringRmse);
    }

    private static float EvaluateRingRmseMean(
        float[] hrY,
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier,
        MapSuperResolver solver)
    {
        float invRx = 1.0f / template.OvalRadiusX;
        float invRy = 1.0f / template.OvalRadiusY;
        double sq = 0;
        long count = 0;

        foreach (var af in frames)
        {
            var c = solver.BuildCacheForFrame(af, template, rectifier);
            if (c is null) continue;
            float[] sim = solver.ForwardSimulateRoi(hrY, rectifier.HrWidth, rectifier.HrHeight, c);

            for (int py = 0; py < c.RoiH; py++)
            {
                int ny = py / CalibratedConstants.ScaleFactor;
                for (int px = 0; px < c.RoiW; px++)
                {
                    int rIdx = py * c.RoiW + px;
                    if (!c.ValidMask[rIdx]) continue;
                    int nIdx = ny * c.RoiW + px;
                    if (!c.SampleInBounds[nIdx]) continue;

                    (float u, float v) = rectifier.HrToTemplate(c.SampleHx[nIdx], c.SampleHy[nIdx]);
                    float r2 = (u * invRx) * (u * invRx) + (v * invRy) * (v * invRy);
                    if (r2 < 0.65f || r2 > 1.34f) continue;

                    double d = sim[rIdx] - c.ObsNormY[rIdx];
                    sq += d * d;
                    count++;
                }
            }
        }

        return count > 0 ? (float)Math.Sqrt(sq / count) : 1.0f;
    }
}
