using Sticker.Core;

namespace Sticker.Geometry;

/// <summary>
/// Canonical reference patch and masks separating alignment support (ring + ribbon),
/// photometric background ring, and interior text region.
/// </summary>
public sealed class StickerTemplate
{
    public int Width { get; }
    public int Height { get; }
    public float HalfWidth { get; }
    public float HalfHeight { get; }

    public float[] RawY { get; }
    public float[] NormalizedY { get; }
    public float TemplateMean { get; }
    public float TemplateStd { get; }

    /// <summary>Weights emphasizing sticker black oval ring + nearby vertical purple ribbon (excluding interior text).</summary>
    public float[] AlignmentSupportMask { get; }

    /// <summary>Weights covering white sticker background margin outside text bands for spotlight-ramp fitting.</summary>
    public float[] PhotometricBackgroundMask { get; }

    /// <summary>Oval interior mask (r^2 &lt; 0.72) covering text region.</summary>
    public float[] InteriorMask { get; }

    /// <summary>Coarse detection oval+border mask (r^2 &lt; 1.15) for FFT NCC.</summary>
    public float[] CoarseMask { get; }

    public float OvalRadiusX { get; }
    public float OvalRadiusY { get; }

    public StickerTemplate(
        int width,
        int height,
        float ovalRadiusX,
        float ovalRadiusY,
        float[] rawY,
        float[] alignmentSupportMask,
        float[] photometricBackgroundMask,
        float[] interiorMask,
        float[] coarseMask)
    {
        Width = width;
        Height = height;
        HalfWidth = width * 0.5f;
        HalfHeight = height * 0.5f;
        OvalRadiusX = ovalRadiusX;
        OvalRadiusY = ovalRadiusY;
        RawY = rawY;
        AlignmentSupportMask = alignmentSupportMask;
        PhotometricBackgroundMask = photometricBackgroundMask;
        InteriorMask = interiorMask;
        CoarseMask = coarseMask;

        double sum = 0, wsum = 0;
        for (int i = 0; i < rawY.Length; i++)
        {
            double w = alignmentSupportMask[i];
            sum += rawY[i] * w;
            wsum += w;
        }
        TemplateMean = (float)(sum / Math.Max(wsum, 1e-6));

        double var = 0;
        for (int i = 0; i < rawY.Length; i++)
        {
            double w = alignmentSupportMask[i];
            double d = rawY[i] - TemplateMean;
            var += d * d * w;
        }
        TemplateStd = MathF.Sqrt((float)(var / Math.Max(wsum, 1e-6)));
        float invStd = 1.0f / MathF.Max(TemplateStd, 1e-4f);

        NormalizedY = new float[rawY.Length];
        for (int i = 0; i < rawY.Length; i++)
        {
            NormalizedY[i] = (rawY[i] - TemplateMean) * invStd;
        }
    }

    public static StickerTemplate FromReferenceFrame(
        YuvFrame frame,
        float centerX,
        float centerY,
        float ovalRadiusX = 43.0f,
        float ovalRadiusY = 28.0f,
        int width = 140,
        int height = 112)
    {
        float[] rawY = new float[width * height];
        float[] alignMask = new float[width * height];
        float[] bgMask = new float[width * height];
        float[] interiorMask = new float[width * height];
        float[] coarseMask = new float[width * height];

        float hw = width * 0.5f;
        float hh = height * 0.5f;

        for (int y = 0; y < height; y++)
        {
            float v = y - hh;
            for (int x = 0; x < width; x++)
            {
                float u = x - hw;
                int idx = y * width + x;
                rawY[idx] = frame.SampleYBilinear(centerX + u, centerY + v);

                float rn = (u / ovalRadiusX) * (u / ovalRadiusX) + (v / ovalRadiusY) * (v / ovalRadiusY);

                // Coarse mask includes sticker border + interior for FFT localization
                coarseMask[idx] = rn <= 1.25f ? 1.0f : 0.0f;
                interiorMask[idx] = rn <= 0.72f ? 1.0f : 0.0f;

                // Alignment support:
                // 1) Sticker black ring & outer border (0.68 <= r^2 <= 1.32), masking out interior text!
                // 2) Vertical purple ribbon passing through left side (u in [-40, -14]) above/below ring
                bool onRing = rn >= 0.66f && rn <= 1.32f;
                bool onRibbon = (u >= -42.0f && u <= -12.0f) && (MathF.Abs(v) > ovalRadiusY * 0.85f && MathF.Abs(v) < hh - 4.0f);
                alignMask[idx] = onRing ? 1.0f : (onRibbon ? 0.6f : 0.0f);

                // Photometric background mask: white sticker margin avoiding text bands (|v| < 12) and black ring
                bool inBgMargin = rn < 0.65f && MathF.Abs(v) >= 11.5f;
                bgMask[idx] = inBgMargin ? 1.0f : 0.0f;
            }
        }

        return new StickerTemplate(width, height, ovalRadiusX, ovalRadiusY, rawY, alignMask, bgMask, interiorMask, coarseMask);
    }

    public static float[] GaussianBlur(float[] src, int width, int height, float sigma)
    {
        if (sigma <= 0.25f)
        {
            return (float[])src.Clone();
        }

        int rad = (int)MathF.Ceiling(3.0f * sigma);
        float[] k = new float[2 * rad + 1];
        float ksum = 0.0f;
        for (int i = -rad; i <= rad; i++)
        {
            float val = MathF.Exp(-0.5f * (i / sigma) * (i / sigma));
            k[i + rad] = val;
            ksum += val;
        }
        for (int i = 0; i < k.Length; i++) k[i] /= ksum;

        float[] tmp = new float[width * height];
        for (int y = 0; y < height; y++)
        {
            int row = y * width;
            for (int x = 0; x < width; x++)
            {
                float acc = 0.0f;
                for (int i = -rad; i <= rad; i++)
                {
                    int sx = Math.Clamp(x + i, 0, width - 1);
                    acc += k[i + rad] * src[row + sx];
                }
                tmp[row + x] = acc;
            }
        }

        float[] dst = new float[width * height];
        for (int y = 0; y < height; y++)
        {
            for (int x = 0; x < width; x++)
            {
                float acc = 0.0f;
                for (int i = -rad; i <= rad; i++)
                {
                    int sy = Math.Clamp(y + i, 0, height - 1);
                    acc += k[i + rad] * tmp[sy * width + x];
                }
                dst[y * width + x] = acc;
            }
        }
        return dst;
    }
}

