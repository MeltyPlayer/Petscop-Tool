using System.Diagnostics;
using System.Globalization;

namespace Sticker.Video;

/// <summary>
/// Reads per-frame PTS, packet byte size, and picture type (I/P/B) via ffprobe.
/// </summary>
public sealed class FfprobeMetadataReader
{
    private readonly string _ffprobePath;

    public FfprobeMetadataReader(string? ffprobePath = null)
    {
        _ffprobePath = ffprobePath ?? ToolLocator.FindExecutable("ffprobe");
    }

    public IReadOnlyList<FrameMetadata> ReadAllFrames(string videoPath)
    {
        if (!File.Exists(videoPath))
        {
            throw new FileNotFoundException("Video file not found.", videoPath);
        }

        var psi = new ProcessStartInfo
        {
            FileName = _ffprobePath,
            UseShellExecute = false,
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            CreateNoWindow = true,
        };
        psi.ArgumentList.Add("-v");
        psi.ArgumentList.Add("error");
        psi.ArgumentList.Add("-select_streams");
        psi.ArgumentList.Add("v:0");
        psi.ArgumentList.Add("-show_frames");
        psi.ArgumentList.Add("-show_entries");
        psi.ArgumentList.Add("frame=pkt_pts_time,pkt_size,pict_type");
        psi.ArgumentList.Add("-of");
        psi.ArgumentList.Add("csv=p=0");
        psi.ArgumentList.Add(videoPath);

        using var proc = Process.Start(psi)
            ?? throw new InvalidOperationException("Failed to start ffprobe.");

        var list = new List<FrameMetadata>(30000);
        Task<string> stderrTask = proc.StandardError.ReadToEndAsync();
        string? line;
        int idx = 0;
        while ((line = proc.StandardOutput.ReadLine()) is not null)
        {
            if (TryParseCsvLine(line, idx, out FrameMetadata meta))
            {
                list.Add(meta);
                idx++;
            }
        }

        proc.WaitForExit();
        string stderr = stderrTask.GetAwaiter().GetResult();
        if (proc.ExitCode != 0)
        {
            throw new InvalidOperationException($"ffprobe exited with code {proc.ExitCode}: {stderr}");
        }

        return list;
    }

    public static bool TryParseCsvLine(string line, int globalIndex, out FrameMetadata metadata)
    {
        metadata = default;
        if (string.IsNullOrWhiteSpace(line))
        {
            return false;
        }

        string[] parts = line.Split(',');
        if (parts.Length < 3)
        {
            return false;
        }

        if (!double.TryParse(parts[0], NumberStyles.Float, CultureInfo.InvariantCulture, out double pts))
        {
            return false;
        }

        if (!int.TryParse(parts[1], NumberStyles.Integer, CultureInfo.InvariantCulture, out int pktSize))
        {
            return false;
        }

        string pictStr = parts[2].Trim();
        char pictType = pictStr.Length > 0 ? pictStr[0] : '?';
        metadata = new FrameMetadata(globalIndex, pts, pktSize, pictType);
        return true;
    }
}
