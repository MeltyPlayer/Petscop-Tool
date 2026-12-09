using Sticker.Core;
using Sticker.ForwardModel;
using Sticker.Geometry;
using Sticker.Reconstruction;

namespace Sticker.Tests;

public class ForwardModelTests
{
    [Fact]
    public void PetscopFontAtlas_HasExactBakedGlyphMetrics()
    {
        Assert.True(PetscopFontAtlas.TryGetGlyph('w', out var gW));
        Assert.True(PetscopFontAtlas.TryGetGlyph('i', out var gI));
        Assert.True(PetscopFontAtlas.TryGetGlyph('y', out var gY));
        Assert.True(gW.Advance > gI.Advance);
        // 'y' must have descender ink below row 12
        Assert.True(gY.RowMasks[13] != 0 || gY.RowMasks[14] != 0);
        Assert.True(PetscopFontAtlas.MeasureWidth("www.petscop") > 50);
    }

    [Fact]
    public void OrthoRectifier_StraightensShearedRibbonAndSlopedText()
    {
        const int w = 200;
        const int h = 200;
        float[] y = new float[w * h];
        float[] cb = new float[w * h];
        float[] cr = new float[w * h];
        Array.Fill(y, 0.7f);

        const float trueSlopeV = 0.10f; // dx/dy
        const float trueSlopeH = 0.05f; // dy/dx
        float cx = w * 0.5f, cy = h * 0.5f;

        for (int py = 0; py < h; py++)
        {
            for (int px = 0; px < w; px++)
            {
                // Draw sheared vertical purple ribbon near x = 45
                float xUnshear = px - trueSlopeV * (py - cy);
                if (MathF.Abs(xUnshear - 45.0f) < 6.0f)
                {
                    y[py * w + px] = 0.25f;
                    cb[py * w + px] = 0.2f;
                    cr[py * w + px] = 0.2f;
                }

                // Draw sloped horizontal text bar near y = 85 inside center x=[65..135]
                float yUnshear = py - trueSlopeH * (px - cx);
                if (px >= 65 && px <= 135 && MathF.Abs(yUnshear - 85.0f) < 3.0f)
                {
                    y[py * w + px] = 0.20f;
                }
            }
        }

        var ortho = OrthoRectifier.Estimate(y, cb, cr, w, h);
        Assert.InRange(ortho.SlopeV, trueSlopeV - 0.02f, trueSlopeV + 0.02f);
        Assert.InRange(ortho.SlopeH, trueSlopeH - 0.02f, trueSlopeH + 0.02f);

        float[] rectY = ortho.RectifyPlane(y);
        (float ox, float oy) = ortho.CanonicalToOrtho(45.0f + trueSlopeV * 40.0f, 100.0f + 40.0f);
        Assert.InRange(ox, 44.0f, 46.0f);
        Assert.Equal(rectY.Length, y.Length);
    }

    [Fact]
    public void LineMatcher_RecoversPlantedPetscopWideText()
    {
        const int w = 560;
        const int h = 488;
        float[] orthoY = new float[w * h];
        Array.Fill(orthoY, 0.2f);

        // Draw sticker oval interior
        const float cx = 280.0f, cy = 244.0f, rx = 160.0f, ry = 105.0f;
        for (int y = 0; y < h; y++)
        {
            float dy = (y - cy) / ry;
            for (int x = 0; x < w; x++)
            {
                float dx = (x - cx) / rx;
                float r2 = dx * dx + dy * dy;
                if (r2 <= 1.0f) orthoY[y * w + x] = 0.85f;
                else if (r2 <= 1.25f) orthoY[y * w + x] = 0.05f;
            }
        }

        var matcher = new LineMatcher();
        const string planted1 = "www.petscop";
        const string planted2 = "care.com";

        float[] ink1 = matcher.RenderCrispLineBitmap(planted1, w, h, scale: 2.5f, centerX: cx, topY: cy - ry * 0.40f);
        float[] ink2 = matcher.RenderCrispLineBitmap(planted2, w, h, scale: 2.5f, centerX: cx, topY: cy + ry * 0.18f);
        for (int i = 0; i < orthoY.Length; i++)
        {
            orthoY[i] -= MathF.Min(1.0f, ink1[i] + ink2[i]) * 0.45f;
        }
        orthoY = LineMatcher.GaussianBlur2D(orthoY, w, h, 3.2f, 3.5f);

        var cands = new List<string>
        {
            planted1, planted2, "www.google", "something", "birthday", "windmill", "marvin.net", "happy gift"
        };

        (LineSearchResult res1, LineSearchResult res2) = matcher.Search(orthoY, w, h, cands, topK: 5);
        Assert.Equal(planted1, res1.TopCandidates[0].Text);
        Assert.Equal(planted2, res2.TopCandidates[0].Text);
        Assert.True(res1.TopZScore > 1.0f);
        Assert.True(res2.TopZScore > 1.0f);
    }
}
