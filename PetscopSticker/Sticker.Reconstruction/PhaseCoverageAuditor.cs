using Sticker.Geometry;

namespace Sticker.Reconstruction;

public sealed record PhaseAuditReport(int[] XMod3Bins, int[] YMod3Bins, int TotalFrames);

/// <summary>
/// Audits sub-native-pixel phase coverage across aligned frames in both X and Y (mod 3 video pixels).
/// </summary>
public static class PhaseCoverageAuditor
{
    public static PhaseAuditReport Audit(IReadOnlyList<AlignedFrame> frames)
    {
        int[] xBins = new int[6];
        int[] yBins = new int[6];

        foreach (AlignedFrame af in frames)
        {
            float xm = ((float)af.Homography[2] % 3.0f + 3.0f) % 3.0f;
            float ym = ((float)af.Homography[5] % 3.0f + 3.0f) % 3.0f;
            xBins[Math.Clamp((int)(xm * 2.0f), 0, 5)]++;
            yBins[Math.Clamp((int)(ym * 2.0f), 0, 5)]++;
        }

        return new PhaseAuditReport(xBins, yBins, frames.Count);
    }
}

