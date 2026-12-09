using System.Diagnostics;
using System.Globalization;
using Sticker.Core;

namespace Sticker.Video;

/// <summary>
/// Extracts lossless raw YUV420p planes from video via ffmpeg stdout pipe,
/// preserving exact TV-range [16..235] luma without an RGB round-trip.
/// </summary>
public sealed class FfmpegYuvFrameExtractor : IVideoExtractor
{
    private readonly string _ffmpegPath;
    private readonly FfprobeMetadataReader _metadataReader;
    private readonly Dictionary<string, IReadOnlyList<FrameMetadata>> _metadataCache = new(StringComparer.OrdinalIgnoreCase);

    public FfmpegYuvFrameExtractor(string? ffmpegPath = null, string? ffprobePath = null)
    {
        _ffmpegPath = ffmpegPath ?? ToolLocator.FindExecutable("ffmpeg");
        _metadataReader = new FfprobeMetadataReader(ffprobePath);
    }

    public IReadOnlyList<YuvFrame> ExtractSegment(string videoPath, TimeWindow window)
    {
        if (!File.Exists(videoPath))
        {
            throw new FileNotFoundException("Video file not found.", videoPath);
        }

        if (!_metadataCache.TryGetValue(videoPath, out IReadOnlyList<FrameMetadata>? allMeta))
        {
            allMeta = _metadataReader.ReadAllFrames(videoPath);
            _metadataCache[videoPath] = allMeta;
        }

        int width = CalibratedConstants.VideoWidth;
        int height = CalibratedConstants.VideoHeight;
        int yCount = width * height;
        int uvCount = (width / 2) * (height / 2);
        int frameBytes = yCount + 2 * uvCount;

        // Place -ss after -i for frame-accurate seeking aligned with ffprobe PTS.
        var psi = new ProcessStartInfo
        {
            FileName = _ffmpegPath,
            UseShellExecute = false,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            CreateNoWindow = true,
        };
        psi.ArgumentList.Add("-v");
        psi.ArgumentList.Add("error");
        psi.ArgumentList.Add("-i");
        psi.ArgumentList.Add(videoPath);
        psi.ArgumentList.Add("-ss");
        psi.ArgumentList.Add(window.StartSeconds.ToString("0.######", CultureInfo.InvariantCulture));
        psi.ArgumentList.Add("-t");
        psi.ArgumentList.Add(window.DurationSeconds.ToString("0.######", CultureInfo.InvariantCulture));
        psi.ArgumentList.Add("-vsync");
        psi.ArgumentList.Add("0");
        psi.ArgumentList.Add("-f");
        psi.ArgumentList.Add("rawvideo");
        psi.ArgumentList.Add("-pix_fmt");
        psi.ArgumentList.Add("yuv420p");
        psi.ArgumentList.Add("-");

        using var proc = Process.Start(psi)
            ?? throw new InvalidOperationException("Failed to start ffmpeg.");

        Task<string> stderrTask = proc.StandardError.ReadToEndAsync();
        Stream stdout = proc.StandardOutput.BaseStream;

        // Match first metadata entry >= window.StartSeconds - half-frame tolerance.
        int metaCursor = FindFirstMetaIndex(allMeta, window.StartSeconds - 0.5 / CalibratedConstants.FramesPerSecond);

        var frames = new List<YuvFrame>((int)Math.Ceiling(window.DurationSeconds * CalibratedConstants.FramesPerSecond) + 4);
        byte[] buffer = new byte[frameBytes];
        int localIdx = 0;

        while (ReadExact(stdout, buffer, frameBytes))
        {
            FrameMetadata meta = metaCursor < allMeta.Count
                ? allMeta[metaCursor++]
                : new FrameMetadata(
                    (int)Math.Round(window.StartSeconds * CalibratedConstants.FramesPerSecond) + localIdx,
                    window.StartSeconds + localIdx / CalibratedConstants.FramesPerSecond,
                    0,
                    '?');

            frames.Add(UnpackRawYuv420p(buffer, width, height, window.Name, meta));
            localIdx++;
        }

        proc.WaitForExit();
        string stderr = stderrTask.GetAwaiter().GetResult();
        if (proc.ExitCode != 0)
        {
            throw new InvalidOperationException($"ffmpeg exited with code {proc.ExitCode}: {stderr}");
        }

        return frames;
    }

    public static YuvFrame UnpackRawYuv420p(
        ReadOnlySpan<byte> rawFrame,
        int width,
        int height,
        string segmentName,
        FrameMetadata metadata)
    {
        int yCount = width * height;
        int uvCount = (width / 2) * (height / 2);
        int expected = yCount + 2 * uvCount;
        if (rawFrame.Length != expected)
        {
            throw new ArgumentException($"Expected {expected} raw YUV420p bytes, got {rawFrame.Length}.", nameof(rawFrame));
        }

        float[] y = new float[yCount];
        float[] cb = new float[uvCount];
        float[] cr = new float[uvCount];

        const float invY = 1.0f / CalibratedConstants.TvLumaScale;
        const float invC = 1.0f / CalibratedConstants.TvChromaScale;

        for (int i = 0; i < yCount; i++)
        {
            y[i] = (rawFrame[i] - CalibratedConstants.TvLumaOffset) * invY;
        }

        ReadOnlySpan<byte> cbSpan = rawFrame.Slice(yCount, uvCount);
        ReadOnlySpan<byte> crSpan = rawFrame.Slice(yCount + uvCount, uvCount);
        for (int i = 0; i < uvCount; i++)
        {
            cb[i] = (cbSpan[i] - CalibratedConstants.TvChromaOffset) * invC;
            cr[i] = (crSpan[i] - CalibratedConstants.TvChromaOffset) * invC;
        }

        return new YuvFrame(
            metadata.GlobalIndex,
            segmentName,
            metadata.PtsSeconds,
            metadata.PictType,
            metadata.PacketSizeBytes,
            width,
            height,
            y,
            cb,
            cr);
    }

    private static int FindFirstMetaIndex(IReadOnlyList<FrameMetadata> allMeta, double minPts)
    {
        int lo = 0;
        int hi = allMeta.Count;
        while (lo < hi)
        {
            int mid = lo + (hi - lo) / 2;
            if (allMeta[mid].PtsSeconds < minPts)
            {
                lo = mid + 1;
            }
            else
            {
                hi = mid;
            }
        }
        return lo;
    }

    private static bool ReadExact(Stream stream, byte[] buffer, int count)
    {
        int offset = 0;
        while (offset < count)
        {
            int read = stream.Read(buffer, offset, count - offset);
            if (read == 0)
            {
                return false;
            }
            offset += read;
        }
        return true;
    }
}
