using Sticker.Core;

namespace Sticker.Reconstruction;

/// <summary>
/// Measures and removes off-center anchor perspective shear (ribbon vertical lean dx/dy and
/// horizontal text slope dy/dx) so canonical reconstructions are front-parallel for font matching.
/// </summary>
public sealed class OrthoRectifier
{
    public int Width { get; }
    public int Height { get; }
    public float SlopeV { get; } // dx / dy of vertical ribbon
    public float SlopeH { get; } // dy / dx of horizontal text lines

    public OrthoRectifier(int width, int height, float slopeV, float slopeH)
    {
        Width = width;
        Height = height;
        SlopeV = slopeV;
        SlopeH = slopeH;
    }

    public static OrthoRectifier Estimate(float[] yPlane, float[] cbPlane, float[] crPlane, int width, int height)
    {
        // 1. Measure purple ribbon centerline (peak of Cb + Cr - 0.5*Y along left third) in top & bottom bands
        int xMin = (int)(width * 0.10f);
        int xMax = (int)(width * 0.40f);
        var ribY = new List<double>();
        var ribX = new List<double>();

        void SampleRibbonBand(int yStart, int yEnd)
        {
            for (int y = yStart; y < yEnd; y += 5)
            {
                int bestX = xMin;
                float bestScore = float.NegativeInfinity;
                for (int x = xMin; x < xMax; x++)
                {
                    float sumScore = 0;
                    for (int dy = 0; dy < 5 && y + dy < height; dy++)
                    {
                        int idx = (y + dy) * width + x;
                        sumScore += (cbPlane[idx] + crPlane[idx]) - 0.5f * yPlane[idx];
                    }
                    if (sumScore > bestScore)
                    {
                        bestScore = sumScore;
                        bestX = x;
                    }
                }
                ribY.Add(y + 2.0);
                ribX.Add(bestX);
            }
        }

        SampleRibbonBand((int)(height * 0.04f), (int)(height * 0.18f));
        SampleRibbonBand((int)(height * 0.80f), (int)(height * 0.94f));
        float slopeV = FitSlope(ribY, ribX);
        slopeV = Math.Clamp(slopeV, -0.25f, 0.25f);

        // 2. Measure top text band slope dy/dx inside central sticker region
        int txMin = (int)(width * 0.30f);
        int txMax = (int)(width * 0.70f);
        int tyMin = (int)(height * 0.37f);
        int tyMax = (int)(height * 0.51f);
        var txtX = new List<double>();
        var txtY = new List<double>();
        for (int x = txMin; x < txMax; x += 5)
        {
            int bestY = tyMin;
            float minYVal = float.PositiveInfinity;
            for (int y = tyMin; y < tyMax; y++)
            {
                float sum = 0;
                for (int dx = 0; dx < 5 && x + dx < width; dx++) sum += yPlane[y * width + (x + dx)];
                if (sum < minYVal)
                {
                    minYVal = sum;
                    bestY = y;
                }
            }
            if (minYVal / 5.0f < 0.85f * MaxInteriorLuma(yPlane, width, height))
            {
                txtX.Add(x + 2.0);
                txtY.Add(bestY);
            }
        }
        float slopeH = txtX.Count >= 4 ? FitSlope(txtX, txtY) : 0.0f;
        slopeH = Math.Clamp(slopeH, -0.15f, 0.15f);

        return new OrthoRectifier(width, height, slopeV, slopeH);
    }

    public float[] RectifyPlane(float[] src)
    {
        float[] dst = new float[Width * Height];
        float cx = Width * 0.5f;
        float cy = Height * 0.5f;
        for (int y = 0; y < Height; y++)
        {
            float dy = y - cy;
            for (int x = 0; x < Width; x++)
            {
                float dx = x - cx;
                float sx = cx + dx + SlopeV * dy;
                float sy = cy + SlopeH * dx + dy;
                dst[y * Width + x] = YuvFrame.BilinearSample(src, Width, Height, sx, sy);
            }
        }
        return dst;
    }

    /// <summary>
    /// Maps a point in orthogonalized coordinates (ox, oy) back to raw canonical space (hx, hy).
    /// </summary>
    public (float Hx, float Hy) OrthoToCanonical(float ox, float oy)
    {
        float cx = Width * 0.5f;
        float cy = Height * 0.5f;
        float dx = ox - cx;
        float dy = oy - cy;
        return (cx + dx + SlopeV * dy, cy + SlopeH * dx + dy);
    }

    /// <summary>
    /// Maps a point in raw canonical space (hx, hy) to orthogonalized coordinates (ox, oy).
    /// </summary>
    public (float Ox, float Oy) CanonicalToOrtho(float hx, float hy)
    {
        float cx = Width * 0.5f;
        float cy = Height * 0.5f;
        float dx = hx - cx;
        float dy = hy - cy;
        float det = 1.0f - SlopeV * SlopeH;
        if (MathF.Abs(det) < 1e-4f) det = 1.0f;
        float ox = cx + (dx - SlopeV * dy) / det;
        float oy = cy + (-SlopeH * dx + dy) / det;
        return (ox, oy);
    }

    private static float FitSlope(List<double> xs, List<double> ys)
    {
        if (xs.Count < 2) return 0.0f;
        double mx = xs.Average(), my = ys.Average();
        double num = 0, den = 0;
        for (int i = 0; i < xs.Count; i++)
        {
            num += (xs[i] - mx) * (ys[i] - my);
            den += (xs[i] - mx) * (xs[i] - mx);
        }
        return den > 1e-9 ? (float)(num / den) : 0.0f;
    }

    private static float MaxInteriorLuma(float[] yPlane, int width, int height)
    {
        float max = -1.0f;
        for (int y = height / 3; y < 2 * height / 3; y++)
        {
            for (int x = width / 3; x < 2 * width / 3; x++)
            {
                if (yPlane[y * width + x] > max) max = yPlane[y * width + x];
            }
        }
        return max;
    }
}

