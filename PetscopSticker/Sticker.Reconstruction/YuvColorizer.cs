using Sticker.Core;

namespace Sticker.Reconstruction;

/// <summary>
/// Exports contrast-stretched grayscale and BT.601 YUV420p colorized PNGs for inspection.
/// </summary>
public static class YuvColorizer
{
    public static void SaveStretchedGray(string path, int width, int height, float[] yPlane)
    {
        (float lo, float hi) = ComputeInteriorRange(yPlane, width, height);
        PngWriter.SaveGrayscaleNormalized(path, width, height, yPlane, lo, hi);
    }

    public static void SaveStretchedRgb(string path, int width, int height, float[] yPlane, float[] cbPlane, float[] crPlane)
    {
        (float lo, float hi) = ComputeInteriorRange(yPlane, width, height);
        float invRange = 1.0f / MathF.Max(hi - lo, 1e-4f);
        // Scale chroma proportionally so contrast-stretched purple text remains visually balanced
        float chromaGain = invRange * (CalibratedConstants.TvChromaScale / CalibratedConstants.TvLumaScale);

        byte[] rgb = new byte[width * height * 3];
        for (int i = 0; i < width * height; i++)
        {
            float y = Math.Clamp((yPlane[i] - lo) * invRange, 0.0f, 1.0f);
            float cb = cbPlane[i] * chromaGain;
            float cr = crPlane[i] * chromaGain;

            float r = Math.Clamp(y + 1.402f * cr, 0.0f, 1.0f);
            float g = Math.Clamp(y - 0.344136f * cb - 0.714136f * cr, 0.0f, 1.0f);
            float b = Math.Clamp(y + 1.772f * cb, 0.0f, 1.0f);

            rgb[i * 3 + 0] = (byte)MathF.Round(r * 255.0f);
            rgb[i * 3 + 1] = (byte)MathF.Round(g * 255.0f);
            rgb[i * 3 + 2] = (byte)MathF.Round(b * 255.0f);
        }

        PngWriter.SaveRgb(path, width, height, rgb);
    }

    private static (float Min, float Max) ComputeInteriorRange(float[] data, int width, int height)
    {
        var samples = new List<float>((width / 2) * (height / 2));
        for (int y = height / 5; y < 4 * height / 5; y++)
        {
            for (int x = width / 5; x < 4 * width / 5; x++)
            {
                samples.Add(data[y * width + x]);
            }
        }
        samples.Sort();
        float lo = samples[(int)(samples.Count * 0.01)];
        float hi = samples[(int)(samples.Count * 0.99)];
        return (lo, hi);
    }
}

