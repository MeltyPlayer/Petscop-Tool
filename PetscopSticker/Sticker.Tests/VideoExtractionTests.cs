using Sticker.Core;
using Sticker.Video;

namespace Sticker.Tests;

public class VideoExtractionTests
{
    [Fact]
    public void UnpackRawYuv420p_NormalizesTvRangeCorrectly()
    {
        const int w = 4;
        const int h = 4;
        byte[] raw = new byte[w * h + 2 * (w / 2) * (h / 2)];
        // Fill Y with 16 (TV black) and 235 (TV white)
        Array.Fill(raw, (byte)16, 0, w * h);
        raw[0] = 235;
        // Fill Cb=128, Cr=128 (neutral chroma)
        Array.Fill(raw, (byte)128, w * h, 8);

        var meta = new FrameMetadata(42, 1.4, 1024, 'I');
        YuvFrame frame = FfmpegYuvFrameExtractor.UnpackRawYuv420p(raw, w, h, "unit", meta);

        Assert.Equal(1.0f, frame.Y[0], precision: 5);
        Assert.Equal(0.0f, frame.Y[1], precision: 5);
        Assert.Equal(0.0f, frame.Cb[0], precision: 5);
        Assert.Equal(0.0f, frame.Cr[0], precision: 5);
        Assert.Equal('I', frame.PictType);
        Assert.Equal(42, frame.FrameIndex);
    }

    [Fact]
    public void ParseCsvLine_ExtractsMetadataFields()
    {
        Assert.True(FfprobeMetadataReader.TryParseCsvLine("500.033333,1452,P", 15001, out FrameMetadata meta));
        Assert.Equal(15001, meta.GlobalIndex);
        Assert.Equal(500.033333, meta.PtsSeconds, precision: 6);
        Assert.Equal(1452, meta.PacketSizeBytes);
        Assert.Equal('P', meta.PictType);
    }

    [Fact]
    public void ExtractSegment_ReadsRealPetscopCensorBoxAtZeroNormalizedLuma()
    {
        string? repoRoot = FindRepoRoot();
        string videoPath = repoRoot is null ? string.Empty : Path.Combine(repoRoot, "Episodes", "Petscop 9.mp4");
        if (!File.Exists(videoPath))
        {
            return;
        }

        var extractor = new FfmpegYuvFrameExtractor();
        IReadOnlyList<YuvFrame> frames = extractor.ExtractSegment(videoPath, new TimeWindow("censor_probe", 500.0, 0.25));

        Assert.InRange(frames.Count, 6, 9);
        YuvFrame f0 = frames[0];
        Assert.Equal(CalibratedConstants.VideoWidth, f0.Width);
        Assert.Equal(CalibratedConstants.VideoHeight, f0.Height);
        // Pure-black censor box at (200, 200) must sit right at TV black (0.0 normalized).
        Assert.InRange(f0.Y[200 * f0.Width + 200], -0.02f, 0.02f);
        Assert.Contains(f0.PictType, new[] { 'I', 'P', 'B' });
    }

    private static string? FindRepoRoot()
    {
        DirectoryInfo? dir = new(AppContext.BaseDirectory);
        while (dir is not null)
        {
            if (File.Exists(Path.Combine(dir.FullName, "Episodes", "Petscop 9.mp4")))
            {
                return dir.FullName;
            }
            dir = dir.Parent;
        }
        return null;
    }
}
