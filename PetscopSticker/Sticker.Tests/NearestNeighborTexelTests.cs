using Sticker.Core;
using Sticker.Geometry;
using Sticker.Reconstruction;

namespace Sticker.Tests;

public class NearestNeighborTexelTests
{
    [Fact]
    public void NearestNeighborTexelSolver_IdentifiesTrueTexelLatticeAndRecoversCrispTexels()
    {
        // Ground-truth discrete 48x36 pixel-art texture (pitch = 10.0 ortho-HR px per texel inside ~480x360).
        const float truePitch = 10.0f;
        const int texW = 58;
        const int texH = 50;
        float[] gtTex = new float[texW * texH];
        Array.Fill(gtTex, 0.25f);

        for (int ty = 0; ty < texH; ty++)
        {
            for (int tx = 0; tx < texW; tx++)
            {
                float u = (tx - texW * 0.5f + 0.5f) * (truePitch / 4.0f);
                float v = (ty - texH * 0.5f + 0.5f) * (truePitch / 4.0f);
                float r2 = (u / 43.0f) * (u / 43.0f) + (v / 28.0f) * (v / 28.0f);
                if (r2 >= 0.72f && r2 <= 1.15f) gtTex[ty * texW + tx] = 0.05f;
                else if (r2 < 0.72f)
                {
                    // Distinct checkerboard / crisp 2-line glyph pattern inside oval
                    bool bar = ((ty == 22 || ty == 26) && (tx % 2 == 0) && Math.Abs(tx - texW / 2) <= 9);
                    gtTex[ty * texW + tx] = bar ? 0.12f : 0.75f;
                }
            }
        }

        var camSolver = new MapSuperResolver();
        float[] nullPlane = new float[CalibratedConstants.VideoWidth * CalibratedConstants.VideoHeight];
        var templateSeed = new YuvFrame(0, "synth", 0.0, 'I', 0, CalibratedConstants.VideoWidth, CalibratedConstants.VideoHeight, nullPlane, new float[480 * 360], new float[480 * 360]);

        // Build clean StickerTemplate from NN-rendered reference frame at (300, 420)
        var baseRect = new AspectRectifier(StickerTemplate.FromReferenceFrame(templateSeed, 300, 420), supersample: 4.0f, pitchRectification: 1.0f);
        var ortho = new OrthoRectifier(baseRect.HrWidth, baseRect.HrHeight, 0.0f, 0.0f);
        var cfgGt = new TexelLatticeConfig(truePitch, truePitch, 0.0f, 0.0f, texW, texH, 34, 24);
        float[] gtHr = NearestNeighborTexelSolver.RenderTexelsToOrthoNearest(gtTex, cfgGt, baseRect.HrWidth, baseRect.HrHeight);

        // Render reference frame
        var refAligned = RenderSyntheticNnFrame(0, 300.0f, 420.0f, 1.0f, gtHr, baseRect, camSolver);
        var template = StickerTemplate.FromReferenceFrame(refAligned.Frame, 300.0f, 420.0f);

        var frames = new List<AlignedFrame>();
        float[] scales = [0.86f, 0.90f, 0.94f, 0.98f, 1.00f];
        int fIdx = 0;
        foreach (float sc in scales)
        {
            for (int sx = 0; sx < 6; sx++)
            {
                float cx = 240.0f + sx * 19.37f;
                float cy = 380.0f + sx * 4.41f;
                frames.Add(RenderSyntheticNnFrame(fIdx++, cx, cy, sc, gtHr, baseRect, camSolver));
            }
        }

        var nnSolver = new NearestNeighborTexelSolver(camSolver);
        TexelReconstructionResult res = nnSolver.SweepAndSolve(frames, template, baseRect, ortho);

        Assert.InRange(res.Config.PitchX, truePitch - 0.6f, truePitch + 0.6f);
        Assert.InRange(res.Config.PitchY, truePitch - 0.6f, truePitch + 0.6f);
        Assert.True(res.HeldOutNcc > 0.985f, $"Expected HeldOutNcc > 0.985, got {res.HeldOutNcc:F4}");
        Assert.True(res.HeldOutRmse < 0.025f, $"Expected HeldOutRmse < 0.025, got {res.HeldOutRmse:F5}");
    }

    private static AlignedFrame RenderSyntheticNnFrame(
        int frameIdx,
        float cx,
        float cy,
        float scale,
        float[] gtHr,
        AspectRectifier rectifier,
        MapSuperResolver blurOp)
    {
        int w = CalibratedConstants.VideoWidth;
        int h = CalibratedConstants.VideoHeight;
        float[] yPlane = new float[w * h];
        Array.Fill(yPlane, 0.25f);
        double[] hMat = [scale, 0.0, cx, 0.0, scale, cy, 0.0, 0.0];

        var dummy = new AlignedFrame(
            new YuvFrame(frameIdx, "synth", frameIdx / 30.0, 'I', 0, w, h, yPlane, new float[(w / 2) * (h / 2)], new float[(w / 2) * (h / 2)]),
            hMat, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f, 1.0f);

        var cache = blurOp.BuildCacheForFrame(dummy, StickerTemplate.FromReferenceFrame(dummy.Frame, cx, cy), rectifier)!;
        // Sample Nearest Neighbor from gtHr!
        float[] nat = new float[cache.RoiW * cache.NatH];
        Array.Fill(nat, 0.25f);
        for (int i = 0; i < nat.Length; i++)
        {
            if (cache.SampleInBounds[i])
            {
                int ix = Math.Clamp((int)MathF.Floor(cache.SampleHx[i]), 0, rectifier.HrWidth - 1);
                int iy = Math.Clamp((int)MathF.Floor(cache.SampleHy[i]), 0, rectifier.HrHeight - 1);
                nat[i] = gtHr[iy * rectifier.HrWidth + ix];
            }
        }

        float[] pred = new float[cache.RoiW * cache.RoiH];
        blurOp.ApplySensorBlur(nat, cache.RoiW, cache.NatH, cache.RoiH, pred);

        for (int ry = 0; ry < cache.RoiH; ry++)
        {
            for (int rx = 0; rx < cache.RoiW; rx++)
            {
                yPlane[(cache.Ry0 + ry) * w + (cache.Rx0 + rx)] = pred[ry * cache.RoiW + rx];
            }
        }

        return dummy;
    }
}

