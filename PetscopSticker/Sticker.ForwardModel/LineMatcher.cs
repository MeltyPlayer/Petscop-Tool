using Sticker.Core;

namespace Sticker.ForwardModel;

public sealed record LineMatchCandidate(string Text, float Score);

public sealed record LineSearchResult(
    IReadOnlyList<LineMatchCandidate> TopCandidates,
    float MeanScore,
    float StdScore,
    float TopZScore);

public sealed record StickerOvalRegion(
    float CenterX,
    float CenterY,
    float RadiusX,
    float RadiusY,
    float BackgroundLuma,
    bool[] OvalMask);

/// <summary>
/// Pre-blurs PetscopWide.ttf glyphs once and scores dictionary/URL candidates in parallel
/// against strict oval-masked Line 1 and Line 2 ink regions across scale &amp; shift poses.
/// </summary>
public sealed class LineMatcher
{
    private const int CanvasWidth = 128;
    private const int CanvasHeight = 16;
    private const int PadX = 5;
    private const int BlurredGlyphW = PetscopFontAtlas.CellWidth + 2 * PadX; // 26
    private const int BlurredGlyphH = PetscopFontAtlas.CellHeight;          // 18

    private readonly Dictionary<char, float[]> _blurredGlyphs = new();

    public LineMatcher(float blurSigmaX = 1.40f, float blurSigmaY = 1.50f)
    {
        for (int c = 32; c < 127; c++)
        {
            char ch = (char)c;
            if (!PetscopFontAtlas.TryGetGlyph(ch, out PetscopFontAtlas.Glyph g)) continue;

            float[] padded = new float[BlurredGlyphW * BlurredGlyphH];
            for (int y = 0; y < PetscopFontAtlas.CellHeight; y++)
            {
                ushort mask = g.RowMasks[y];
                for (int x = 0; x < PetscopFontAtlas.CellWidth; x++)
                {
                    if ((mask & (1 << x)) != 0)
                    {
                        padded[y * BlurredGlyphW + (x + PadX)] = 1.0f;
                    }
                }
            }
            _blurredGlyphs[ch] = GaussianBlur2D(padded, BlurredGlyphW, BlurredGlyphH, blurSigmaX, blurSigmaY);
        }
    }

    public static StickerOvalRegion DetectOvalRegion(float[] orthoY, int width, int height)
    {
        float interiorThreshold = 0.0f;
        var vals = new List<float>();
        for (int y = height / 4; y < 3 * height / 4; y++)
        {
            for (int x = width / 4; x < 3 * width / 4; x++) vals.Add(orthoY[y * width + x]);
        }
        vals.Sort();
        // Bright interior sits in top 35% of central values
        interiorThreshold = vals[(int)(vals.Count * 0.65)];

        int minX = width, maxX = 0, minY = height, maxY = 0;
        for (int y = (int)(height * 0.25f); y < (int)(height * 0.74f); y++)
        {
            for (int x = (int)(width * 0.20f); x < (int)(width * 0.82f); x++)
            {
                if (orthoY[y * width + x] >= interiorThreshold)
                {
                    if (x < minX) minX = x;
                    if (x > maxX) maxX = x;
                    if (y < minY) minY = y;
                    if (y > maxY) maxY = y;
                }
            }
        }

        float cx = (minX + maxX) * 0.5f;
        float cy = (minY + maxY) * 0.5f;
        float rx = MathF.Max((maxX - minX) * 0.5f - width * 0.021f, 30.0f);
        float ry = MathF.Max((maxY - minY) * 0.5f - height * 0.020f, 20.0f);

        bool[] mask = new bool[width * height];
        var bgSamples = new List<float>();
        for (int y = 0; y < height; y++)
        {
            float dy = (y - cy) / ry;
            for (int x = 0; x < width; x++)
            {
                float dx = (x - cx) / rx;
                bool inside = dx * dx + dy * dy <= 1.0f;
                mask[y * width + x] = inside;
                if (inside && (y < cy - ry * 0.45f || y > cy + ry * 0.55f))
                {
                    bgSamples.Add(orthoY[y * width + x]);
                }
            }
        }

        bgSamples.Sort();
        float bg = bgSamples.Count > 0 ? bgSamples[bgSamples.Count / 2] : vals[(int)(vals.Count * 0.90)];
        return new StickerOvalRegion(cx, cy, rx, ry, bg, mask);
    }

    public (LineSearchResult Line1, LineSearchResult Line2) Search(
        float[] orthoY,
        int width,
        int height,
        IReadOnlyList<string> candidates,
        int topK = 25)
    {
        StickerOvalRegion oval = DetectOvalRegion(orthoY, width, height);

        float[] ink = new float[width * height];
        for (int i = 0; i < ink.Length; i++)
        {
            ink[i] = MathF.Max(oval.BackgroundLuma - orthoY[i], 0.0f);
        }

        // Locate Line 1 & Line 2 vertical bands relative to oval center (empirically y1 ~ cy - 0.16*ry, y2 ~ cy + 0.44*ry)
        int bandH = Math.Max(16, (int)MathF.Round(oval.RadiusY * 0.57f));
        int x0 = Math.Max(0, (int)MathF.Floor(oval.CenterX - oval.RadiusX));
        int x1 = Math.Min(width, (int)MathF.Ceiling(oval.CenterX + oval.RadiusX));
        int roiW = x1 - x0;

        int y1Top = Math.Max(0, (int)MathF.Round(oval.CenterY - oval.RadiusY * 0.45f));
        int y2Top = Math.Max(0, (int)MathF.Round(oval.CenterY + oval.RadiusY * 0.16f));
        if (y2Top + bandH > height) bandH = height - y2Top;

        float[][] targets1 = BuildTargetVectors(ink, oval.OvalMask, width, x0, y1Top, roiW, bandH);
        float[][] targets2 = BuildTargetVectors(ink, oval.OvalMask, width, x0, y2Top, roiW, bandH);

        float[] scores1 = new float[candidates.Count];
        float[] scores2 = new float[candidates.Count];

        Parallel.For(0, candidates.Count, i =>
        {
            float[] rendered = RenderNormalizedLine(candidates[i]);
            scores1[i] = MaxDot(rendered, targets1);
            scores2[i] = MaxDot(rendered, targets2);
        });

        return (Summarize(candidates, scores1, topK), Summarize(candidates, scores2, topK));
    }

    public float[] RenderNormalizedLine(string text)
    {
        float[] buf = new float[CanvasWidth * CanvasHeight];
        int textW = PetscopFontAtlas.MeasureWidth(text);
        int cx = (CanvasWidth - textW) / 2;

        foreach (char ch in text)
        {
            if (_blurredGlyphs.TryGetValue(ch, out float[]? g))
            {
                int xStart = cx - PadX;
                for (int y = 0; y < CanvasHeight; y++)
                {
                    int srcRow = y * BlurredGlyphW;
                    int dstRow = y * CanvasWidth;
                    for (int gx = 0; gx < BlurredGlyphW; gx++)
                    {
                        int tx = xStart + gx;
                        if ((uint)tx < CanvasWidth)
                        {
                            buf[dstRow + tx] += g[srcRow + gx];
                        }
                    }
                }
            }
            cx += PetscopFontAtlas.TryGetGlyph(ch, out PetscopFontAtlas.Glyph gl) ? gl.Advance : 5;
        }

        double mean = 0;
        for (int i = 0; i < buf.Length; i++) mean += buf[i];
        mean /= buf.Length;

        double normSq = 0;
        for (int i = 0; i < buf.Length; i++)
        {
            buf[i] -= (float)mean;
            normSq += buf[i] * buf[i];
        }
        float invNorm = 1.0f / MathF.Sqrt((float)Math.Max(normSq, 1e-10));
        for (int i = 0; i < buf.Length; i++) buf[i] *= invNorm;
        return buf;
    }

    public float[] RenderCrispLineBitmap(string text, int canvasWidth, int canvasHeight, float scale, float centerX, float topY)
    {
        float[] buf = new float[canvasWidth * canvasHeight];
        float textW = PetscopFontAtlas.MeasureWidth(text) * scale;
        float startX = centerX - textW * 0.5f;
        float curX = startX;

        foreach (char ch in text)
        {
            if (PetscopFontAtlas.TryGetGlyph(ch, out PetscopFontAtlas.Glyph g))
            {
                for (int gy = 0; gy < PetscopFontAtlas.CellHeight; gy++)
                {
                    ushort mask = g.RowMasks[gy];
                    if (mask == 0) continue;
                    for (int gx = 0; gx < PetscopFontAtlas.CellWidth; gx++)
                    {
                        if ((mask & (1 << gx)) == 0) continue;
                        int px0 = (int)MathF.Floor(curX + gx * scale);
                        int px1 = (int)MathF.Ceiling(curX + (gx + 1) * scale);
                        int py0 = (int)MathF.Floor(topY + gy * scale);
                        int py1 = (int)MathF.Ceiling(topY + (gy + 1) * scale);
                        for (int py = Math.Max(0, py0); py < Math.Min(canvasHeight, py1); py++)
                        {
                            for (int px = Math.Max(0, px0); px < Math.Min(canvasWidth, px1); px++)
                            {
                                buf[py * canvasWidth + px] = 1.0f;
                            }
                        }
                    }
                }
                curX += g.Advance * scale;
            }
            else
            {
                curX += 5.0f * scale;
            }
        }

        return buf;
    }

    private static float[][] BuildTargetVectors(
        float[] inkFull, bool[] ovalMaskFull, int fullW,
        int x0, int y0, int roiW, int roiH)
    {
        var list = new List<float[]>();
        float cyRoi = roiH * 0.5f;
        float cxRoi = roiW * 0.5f;

        float resScale = MathF.Max(roiW / 344.0f, 0.5f);
        float[] scales = [1.9f * resScale, 2.2f * resScale, 2.5f * resScale, 2.8f * resScale, 3.1f * resScale];
        float[] dys = [-3.0f * resScale, 0.0f, 3.0f * resScale];
        float[] dxs = [-10.0f * resScale, -4.0f * resScale, 2.0f * resScale, 8.0f * resScale];

        foreach (float s in scales)
        {
            foreach (float dy in dys)
            {
                foreach (float dx in dxs)
                {
                    float[] vec = new float[CanvasWidth * CanvasHeight];
                    bool[] pmask = new bool[CanvasWidth * CanvasHeight];
                    double sum = 0;
                    int cnt = 0;

                    for (int py = 0; py < CanvasHeight; py++)
                    {
                        float sy = (py - 7.5f) * s + cyRoi + dy;
                        int iy = y0 + Math.Clamp((int)MathF.Round(sy), 0, roiH - 1);
                        for (int px = 0; px < CanvasWidth; px++)
                        {
                            float sx = (px - CanvasWidth * 0.5f) * s + cxRoi + dx;
                            int ix = x0 + Math.Clamp((int)MathF.Round(sx), 0, roiW - 1);
                            int i = py * CanvasWidth + px;
                            if (ovalMaskFull[iy * fullW + ix])
                            {
                                float val = YuvFrame.BilinearSample(inkFull, fullW, inkFull.Length / fullW, x0 + Math.Clamp(sx, 0, roiW - 1), y0 + Math.Clamp(sy, 0, roiH - 1));
                                vec[i] = val;
                                pmask[i] = true;
                                sum += val;
                                cnt++;
                            }
                        }
                    }

                    if (cnt < 100) continue;
                    float mean = (float)(sum / cnt);
                    double normSq = 0;
                    for (int i = 0; i < vec.Length; i++)
                    {
                        if (pmask[i])
                        {
                            vec[i] -= mean;
                            normSq += vec[i] * vec[i];
                        }
                    }
                    if (normSq < 1e-6) continue;
                    float invNorm = 1.0f / MathF.Sqrt((float)normSq);
                    for (int i = 0; i < vec.Length; i++) vec[i] *= invNorm;
                    list.Add(vec);
                }
            }
        }

        return [.. list];
    }

    private static float MaxDot(float[] a, float[][] targets)
    {
        float best = -1.0f;
        for (int t = 0; t < targets.Length; t++)
        {
            float[] b = targets[t];
            float dot = 0.0f;
            for (int i = 0; i < a.Length; i++) dot += a[i] * b[i];
            if (dot > best) best = dot;
        }
        return best;
    }

    private static LineSearchResult Summarize(IReadOnlyList<string> cands, float[] scores, int topK)
    {
        double sum = 0;
        for (int i = 0; i < scores.Length; i++) sum += scores[i];
        float mean = (float)(sum / Math.Max(scores.Length, 1));

        double var = 0;
        for (int i = 0; i < scores.Length; i++)
        {
            double d = scores[i] - mean;
            var += d * d;
        }
        float std = MathF.Sqrt((float)(var / Math.Max(scores.Length, 1)));

        var top = Enumerable.Range(0, cands.Count)
            .OrderByDescending(i => scores[i])
            .Take(topK)
            .Select(i => new LineMatchCandidate(cands[i], scores[i]))
            .ToList();

        float z = top.Count > 0 && std > 1e-6f ? (top[0].Score - mean) / std : 0.0f;
        return new LineSearchResult(top, mean, std, z);
    }

    public static float[] GaussianBlur2D(float[] src, int w, int h, float sx, float sy)
    {
        float[] tmp = Blur1D(src, w, h, sx, horizontal: true);
        return Blur1D(tmp, w, h, sy, horizontal: false);
    }

    private static float[] Blur1D(float[] src, int w, int h, float sigma, bool horizontal)
    {
        if (sigma <= 0.2f) return (float[])src.Clone();
        int rad = (int)MathF.Ceiling(3.0f * sigma);
        float[] k = new float[2 * rad + 1];
        float sum = 0;
        for (int i = -rad; i <= rad; i++)
        {
            float v = MathF.Exp(-0.5f * (i / sigma) * (i / sigma));
            k[i + rad] = v;
            sum += v;
        }
        for (int i = 0; i < k.Length; i++) k[i] /= sum;

        float[] dst = new float[w * h];
        if (horizontal)
        {
            for (int y = 0; y < h; y++)
            {
                int row = y * w;
                for (int x = 0; x < w; x++)
                {
                    float acc = 0;
                    for (int i = -rad; i <= rad; i++)
                    {
                        int sxIdx = x + i;
                        if ((uint)sxIdx < (uint)w) acc += k[i + rad] * src[row + sxIdx];
                    }
                    dst[row + x] = acc;
                }
            }
        }
        else
        {
            for (int y = 0; y < h; y++)
            {
                for (int x = 0; x < w; x++)
                {
                    float acc = 0;
                    for (int i = -rad; i <= rad; i++)
                    {
                        int syIdx = y + i;
                        if ((uint)syIdx < (uint)h) acc += k[i + rad] * src[syIdx * w + x];
                    }
                    dst[y * w + x] = acc;
                }
            }
        }
        return dst;
    }
}

