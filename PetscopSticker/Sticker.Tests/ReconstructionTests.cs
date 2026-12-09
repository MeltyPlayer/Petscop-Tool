using Sticker.Core;
using Sticker.Geometry;
using Sticker.Reconstruction;

namespace Sticker.Tests;

public class ReconstructionTests
{
    [Fact]
    public void MapSuperResolver_AdjointGradient_MatchesFiniteDifferences()
    {
        var refFrame = CreateTestFrame(180.0f, 450.0f, 1.0f);
        var template = StickerTemplate.FromReferenceFrame(refFrame, 180.0f, 450.0f, width: 64, height: 48);
        var rectifier = new AspectRectifier(template, supersample: 2.0f, pitchRectification: 1.0f);
        var af = new AlignedFrame(refFrame, [1, 0, 180.0, 0, 1, 450.0, 0, 0], 1, 0, 0, 0, 1, 0, 1, 1);

        var solver = new MapSuperResolver();
        var cache = solver.BuildCacheForFrame(af, template, rectifier);
        Assert.NotNull(cache);

        int hrLen = rectifier.HrWidth * rectifier.HrHeight;
        var rng = new Random(12345);
        float[] x = new float[hrLen];
        for (int i = 0; i < hrLen; i++) x[i] = (float)(0.2 + 0.3 * rng.NextDouble());

        float[] grad = new float[hrLen];
        const float huberDelta = 0.05f;
        solver.AccumulateFrameDataGradient(x, rectifier.HrWidth, rectifier.HrHeight, cache, huberDelta, grad);

        // Verify central finite difference at 5 interior HR pixels
        const float eps = 1e-3f;
        for (int k = 0; k < 5; k++)
        {
            int px = rectifier.HrWidth / 2 - 4 + k * 2;
            int py = rectifier.HrHeight / 2 - 2 + k;
            int idx = py * rectifier.HrWidth + px;

            float orig = x[idx];
            x[idx] = orig + eps;
            float fPlus = solver.ComputeDataObjective(x, rectifier.HrWidth, rectifier.HrHeight, cache, huberDelta);
            x[idx] = orig - eps;
            float fMinus = solver.ComputeDataObjective(x, rectifier.HrWidth, rectifier.HrHeight, cache, huberDelta);
            x[idx] = orig;

            float fd = (fPlus - fMinus) / (2.0f * eps);
            Assert.InRange(grad[idx], fd - 0.02f, fd + 0.02f);
        }
    }

    [Fact]
    public void DrizzleAndMapSr_RecoversSharperStripesAcrossSubpixelFrames()
    {
        // Generate ground-truth HR texture with alternating vertical/horizontal stripes
        var refFrame = CreateTestFrame(180.0f, 450.0f, 1.0f);
        var template = StickerTemplate.FromReferenceFrame(refFrame, 180.0f, 450.0f, width: 48, height: 36);
        var rectifier = new AspectRectifier(template, supersample: 2.0f, pitchRectification: 1.0f);
        int hrW = rectifier.HrWidth;
        int hrH = rectifier.HrHeight;
        float[] truth = new float[hrW * hrH];
        for (int y = 0; y < hrH; y++)
        {
            for (int x = 0; x < hrW; x++)
            {
                bool stripe = ((x / 3) % 2 == 0) && (Math.Abs(y - hrH / 2) < 8);
                truth[y * hrW + x] = stripe ? 0.1f : 0.7f;
            }
        }

        // Simulate 12 subpixel-shifted low-res frames through calibrated forward operator!
        var solver = new MapSuperResolver();
        var aligned = new List<AlignedFrame>();
        for (int k = 0; k < 12; k++)
        {
            float sx = 180.0f + (k % 4) * 0.75f;
            float sy = 450.0f + (k / 4) * 1.0f;
            var blank = new YuvFrame(k, "synth", k / 30.0, 'I', 1000, 960, 720, new float[960 * 720], new float[480 * 360], new float[480 * 360]);
            var af = new AlignedFrame(blank, [1, 0, sx, 0, 1, sy, 0, 0], 1, 0, 0, 0, 1, 0.01f, 1, 1);
            var cache = solver.BuildCacheForFrame(af, template, rectifier)!;
            float[] simRoi = solver.ForwardSimulateRoi(truth, hrW, hrH, cache);

            for (int y = 0; y < cache.RoiH; y++)
            {
                Array.Copy(simRoi, y * cache.RoiW, blank.Y, (cache.Ry0 + y) * 960 + cache.Rx0, cache.RoiW);
            }
            aligned.Add(af);
        }

        var drizzle = new DrizzleReconstructor();
        ReconstructionResult driz = drizzle.Reconstruct(aligned, template, rectifier, out _);
        float[] mapSr = solver.Solve(aligned, template, rectifier, driz.DrizzleY, iterations: 120, learningRate: 0.025f, tvLambda: 0.001f);

        // Compute interior MSE vs truth: MAP-SR should be significantly closer to truth than initial Drizzle!
        double drizMse = 0, srMse = 0;
        int cnt = 0;
        for (int y = hrH / 4; y < 3 * hrH / 4; y++)
        {
            for (int x = hrW / 4; x < 3 * hrW / 4; x++)
            {
                int i = y * hrW + x;
                drizMse += (driz.DrizzleY[i] - truth[i]) * (driz.DrizzleY[i] - truth[i]);
                srMse += (mapSr[i] - truth[i]) * (mapSr[i] - truth[i]);
                cnt++;
            }
        }
        drizMse /= cnt;
        srMse /= cnt;
        Assert.True(srMse < drizMse * 0.7, $"Expected MAP-SR MSE ({srMse:F5}) < 0.7 * Drizzle MSE ({drizMse:F5})");
    }

    private static YuvFrame CreateTestFrame(float cx, float cy, float scale)
    {
        float[] y = new float[960 * 720];
        float[] cb = new float[480 * 360];
        float[] cr = new float[480 * 360];
        Array.Fill(y, 0.2f);
        for (int py = 0; py < 720; py++)
        {
            float v = (py - cy) / scale;
            for (int px = 0; px < 960; px++)
            {
                float u = (px - cx) / scale;
                float rn = (u / 20.0f) * (u / 20.0f) + (v / 14.0f) * (v / 14.0f);
                if (rn <= 1.2f && rn >= 0.7f) y[py * 960 + px] = 0.02f;
                else if (rn < 0.7f) y[py * 960 + px] = 0.6f;
            }
        }
        return new YuvFrame(0, "t", 0, 'I', 1000, 960, 720, y, cb, cr);
    }
}
