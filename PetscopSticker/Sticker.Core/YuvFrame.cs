namespace Sticker.Core;

/// <summary>
/// Progressive YUV420p frame decoded to normalized float32 planes without an RGB round-trip.
/// </summary>
public sealed class YuvFrame
{
    public int FrameIndex { get; }
    public string SegmentName { get; }
    public double PtsSeconds { get; }
    public char PictType { get; }
    public int PacketSizeBytes { get; }

    public int Width { get; }
    public int Height { get; }
    public int ChromaWidth { get; }
    public int ChromaHeight { get; }

    /// <summary>Full-resolution luma plane normalized from TV range [16..235] to nominal [0..1].</summary>
    public float[] Y { get; }

    /// <summary>Half-resolution Cb plane normalized from [16..240] around 128.</summary>
    public float[] Cb { get; }

    /// <summary>Half-resolution Cr plane normalized from [16..240] around 128.</summary>
    public float[] Cr { get; }

    public YuvFrame(
        int frameIndex,
        string segmentName,
        double ptsSeconds,
        char pictType,
        int packetSizeBytes,
        int width,
        int height,
        float[] y,
        float[] cb,
        float[] cr)
    {
        FrameIndex = frameIndex;
        SegmentName = segmentName;
        PtsSeconds = ptsSeconds;
        PictType = pictType;
        PacketSizeBytes = packetSizeBytes;
        Width = width;
        Height = height;
        ChromaWidth = width / 2;
        ChromaHeight = height / 2;
        Y = y;
        Cb = cb;
        Cr = cr;
    }

    public float SampleYBilinear(float x, float y) =>
        BilinearSample(Y, Width, Height, x, y);

    public float SampleCbBilinear(float x, float y) =>
        BilinearSample(Cb, ChromaWidth, ChromaHeight, x * 0.5f - 0.25f, y * 0.5f - 0.25f);

    public float SampleCrBilinear(float x, float y) =>
        BilinearSample(Cr, ChromaWidth, ChromaHeight, x * 0.5f - 0.25f, y * 0.5f - 0.25f);

    public static float BilinearSample(ReadOnlySpan<float> plane, int w, int h, float x, float y)
    {
        int x0 = Math.Clamp((int)MathF.Floor(x), 0, w - 1);
        int y0 = Math.Clamp((int)MathF.Floor(y), 0, h - 1);
        int x1 = Math.Min(x0 + 1, w - 1);
        int y1 = Math.Min(y0 + 1, h - 1);
        float dx = Math.Clamp(x - x0, 0.0f, 1.0f);
        float dy = Math.Clamp(y - y0, 0.0f, 1.0f);

        float v00 = plane[y0 * w + x0];
        float v10 = plane[y0 * w + x1];
        float v01 = plane[y1 * w + x0];
        float v11 = plane[y1 * w + x1];

        return (v00 * (1.0f - dx) + v10 * dx) * (1.0f - dy)
             + (v01 * (1.0f - dx) + v11 * dx) * dy;
    }
}
