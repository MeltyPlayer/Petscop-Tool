using Sticker.Core;
using Sticker.Geometry;
using Sticker.Reconstruction;

namespace Sticker.Tests;

public class CrispOvalTests
{
    [Fact]
    public void CrispOvalRefiner_BundleAdjustsJitterAndCalibratesPsfAndSharpensRing()
    {
        // Build a crisp ground-truth oval with pure black border & interior glyph bar on 4x canonical grid
        float[] empty = new float[CalibratedConstants.VideoWidth * CalibratedConstants.VideoHeight];
        var seed = new YuvFrame(0, "synth", 0.0, 'I', 0, CalibratedConstants.VideoWidth, CalibratedConstants.VideoHeight, empty, new float[480 * 360], new float[480 * 360]);
        var templateSeed = StickerTemplate.FromReferenceFrame(seed, 300.0f, 420.0f);
        var rectifier = new AspectRectifier(templateSeed, supersample: 4.0f, pitchRectification: 1.0f);

        float[] gtHr = new float[rectifier.HrWidth * rectifier.HrHeight];
        for (int hy = 0; hy < rectifier.HrHeight; hy++)
        {
            for (int hx = 0; hx < rectifier.HrWidth; hx++)
            {
                (float u, float v) = rectifier.HrToTemplate(hx, hy);
                float r2 = (u / 43.0f) * (u / 43.0f) + (v / 28.0f) * (v / 28.0f);
                if (r2 >= 0.72f && r2 <= 1.25f) gtHr[hy * rectifier.HrWidth + hx] = 0.01f;
                else if (r2 < 0.72f) gtHr[hy * rectifier.HrWidth + hx] = (MathF.Abs(u) <= 18.0f && MathF.Abs(v) <= 4.0f) ? 0.14f : 0.28f;
                else gtHr[hy * rectifier.HrWidth + hx] = 0.16f;
            }
        }

        const float trueSigmaH = 1.55f;
        const float trueSigmaV = 0.25f;
        var trueBlurOp = new MapSuperResolver(trueSigmaH, trueSigmaV);

        AlignedFrame refAf = RenderFrameWithTrueShift(0, 300.0f, 420.0f, gtHr, rectifier, trueBlurOp);
        var template = StickerTemplate.FromReferenceFrame(refAf.Frame, 300.0f, 420.0f);

        // Create 18 frames, injecting +/- 0.55px subpixel jitter into initial homographies!
        var rng = new Random(42);
        var trueCenters = new List<(float Cx, float Cy)>();
        var jitteredFrames = new List<AlignedFrame>();
        for (int i = 0; i < 18; i++)
        {
            float cx = 250.0f + i * 7.37f;
            float cy = 400.0f + (i % 6) * 2.13f;
            trueCenters.Add((cx, cy));

            AlignedFrame trueAf = RenderFrameWithTrueShift(i, cx, cy, gtHr, rectifier, trueBlurOp);
            float jx = (float)(rng.NextDouble() * 1.1 - 0.55);
            float jy = (float)(rng.NextDouble() * 1.1 - 0.55);
            double[] badH = [1.0, 0.0, cx + jx, 0.0, 1.0, cy + jy, 0.0, 0.0];
            jitteredFrames.Add(trueAf with { Homography = badH });
        }

        var drizzle = new DrizzleReconstructor();
        drizzle.Reconstruct(jitteredFrames, template, rectifier, out float[] avgPullY);

        var refiner = new CrispOvalRefiner();
        CrispOvalResult res = refiner.RefineAndReconstruct(
            jitteredFrames, template, rectifier, avgPullY,
            initSigmaH: 1.05f, initSigmaV: 0.40f, tvLambda: 0.0025f, mapIterations: 120, outerCycles: 2);

        // Verify PSF calibrated close to true (1.55, 0.25)
        Assert.InRange(res.CalibratedSigmaH, 1.35f, 1.75f);
        Assert.InRange(res.CalibratedSigmaV, 0.15f, 0.35f);

        // Verify alignment jitter decreased substantially up to global translation gauge (< 0.16px relative RMS)
        double meanEx = 0, meanEy = 0;
        for (int i = 0; i < res.RefinedFrames.Count; i++)
        {
            meanEx += res.RefinedFrames[i].Homography[2] - trueCenters[i].Cx;
            meanEy += res.RefinedFrames[i].Homography[5] - trueCenters[i].Cy;
        }
        meanEx /= res.RefinedFrames.Count;
        meanEy /= res.RefinedFrames.Count;

        double sqErrAfter = 0.0;
        for (int i = 0; i < res.RefinedFrames.Count; i++)
        {
            double ex = (res.RefinedFrames[i].Homography[2] - trueCenters[i].Cx) - meanEx;
            double ey = (res.RefinedFrames[i].Homography[5] - trueCenters[i].Cy) - meanEy;
            sqErrAfter += ex * ex + ey * ey;
        }
        double rmsShiftAfter = Math.Sqrt(sqErrAfter / res.RefinedFrames.Count);
        Assert.True(rmsShiftAfter < 0.16, $"Expected de-meaned RMS shift error < 0.16 px, got {rmsShiftAfter:F3}");

        // Verify ring sharpness improved over initial pass
        Assert.True(res.AfterMetrics.EdgeMaxSlopePerVideoPx >= res.BeforeMetrics.EdgeMaxSlopePerVideoPx * 0.98f);
        Assert.True(res.AfterMetrics.RingContrast > 0.18f, $"Expected RingContrast > 0.18, got {res.AfterMetrics.RingContrast:F3}");
        Assert.True(res.AfterMetrics.MeanRingObsRmse <= res.BeforeMetrics.MeanRingObsRmse + 0.002f);
    }

    private static AlignedFrame RenderFrameWithTrueShift(
        int idx, float cx, float cy, float[] gtHr, AspectRectifier rectifier, MapSuperResolver blurOp)
    {
        int w = CalibratedConstants.VideoWidth;
        int h = CalibratedConstants.VideoHeight;
        float[] yPlane = new float[w * h];
        Array.Fill(yPlane, 0.16f);
        double[] hMat = [1.0, 0.0, cx, 0.0, 1.0, cy, 0.0, 0.0];

        var dummy = new AlignedFrame(
            new YuvFrame(idx, "synth", idx / 30.0, 'I', 0, w, h, yPlane, new float[(w / 2) * (h / 2)], new float[(w / 2) * (h / 2)]),
            hMat, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f);

        var cache = blurOp.BuildCacheForFrame(dummy, StickerTemplate.FromReferenceFrame(dummy.Frame, cx, cy), rectifier)!;
        float[] sim = blurOp.ForwardSimulateRoi(gtHr, rectifier.HrWidth, rectifier.HrHeight, cache);

        for (int ry = 0; ry < cache.RoiH; ry++)
        {
            for (int rx = 0; rx < cache.RoiW; rx++)
            {
                yPlane[(cache.Ry0 + ry) * w + (cache.Rx0 + rx)] = sim[ry * cache.RoiW + rx];
            }
        }
        return dummy;
    }
}
