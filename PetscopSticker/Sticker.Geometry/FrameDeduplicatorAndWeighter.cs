using Sticker.Core;

namespace Sticker.Geometry;

/// <summary>
/// Deduplicates static intervals (such as the ~8:19-8:25 censor pause) into single denoised keyframes
/// and weights remaining frames by native pixel area, inlier fraction, codec quality, and inverse phase density.
/// </summary>
public static class FrameDeduplicatorAndWeighter
{
    public static IReadOnlyList<AlignedFrame> DeduplicateAndWeight(IReadOnlyList<AlignedFrame> input)
    {
        if (input.Count == 0) return [];

        // 1. Group contiguous stationary frames within the same segment (motion < 0.15 px, scale delta < 0.005).
        var ordered = input.OrderBy(a => a.Frame.FrameIndex).ToList();
        var merged = new List<AlignedFrame>(ordered.Count);

        int i = 0;
        while (i < ordered.Count)
        {
            int j = i + 1;
            while (j < ordered.Count && AreStaticCluster(ordered[i], ordered[j]))
            {
                j++;
            }

            if (j - i == 1)
            {
                merged.Add(ordered[i]);
            }
            else
            {
                merged.Add(AverageCluster(ordered, i, j));
            }
            i = j;
        }

        // 2. Phase-density inverse weighting across (x mod 3, y mod 3, scale_bin)
        //    so dense pauses never drown out sparse sub-pixel phases.
        var binCounts = new Dictionary<(int Bx, int By, int Bs), int>();
        foreach (AlignedFrame af in merged)
        {
            var bin = GetPhaseBin(af);
            binCounts[bin] = binCounts.GetValueOrDefault(bin) + 1;
        }

        var weighted = new List<AlignedFrame>(merged.Count);
        foreach (AlignedFrame af in merged)
        {
            var bin = GetPhaseBin(af);
            int density = Math.Max(binCounts[bin], 1);

            (float sx, float sy) = HomographyTracker.GetLocalScale(af.Homography);
            float nativeArea = MathF.Max(sx * sy, 0.2f);
            float codecBoost = af.Frame.PictType == 'I' ? 1.25f : (af.Frame.PictType == 'P' ? 1.0f : 0.85f);
            float rmse = MathF.Max(af.ResidualRmse, 0.02f);

            float weight = (nativeArea * af.InlierFraction * codecBoost) / (density * (rmse * rmse + 0.01f));
            weighted.Add(af with { Weight = weight });
        }

        return weighted;
    }

    private static bool AreStaticCluster(AlignedFrame a, AlignedFrame b)
    {
        if (b.Frame.FrameIndex - a.Frame.FrameIndex > 15) return false;
        if (!string.Equals(a.Frame.SegmentName, b.Frame.SegmentName, StringComparison.Ordinal)) return false;
        double dx = Math.Abs(a.Homography[2] - b.Homography[2]);
        double dy = Math.Abs(a.Homography[5] - b.Homography[5]);
        (float sxA, float syA) = HomographyTracker.GetLocalScale(a.Homography);
        (float sxB, float syB) = HomographyTracker.GetLocalScale(b.Homography);
        double ds = Math.Abs(sxA - sxB) + Math.Abs(syA - syB);
        return dx < 0.20 && dy < 0.20 && ds < 0.01;
    }

    private static AlignedFrame AverageCluster(List<AlignedFrame> list, int start, int end)
    {
        int count = end - start;
        AlignedFrame rep = list[start];
        int yLen = rep.Frame.Y.Length;
        int uvLen = rep.Frame.Cb.Length;

        float[] avgY = new float[yLen];
        float[] avgCb = new float[uvLen];
        float[] avgCr = new float[uvLen];
        double[] avgH = new double[8];
        float g = 0, gu = 0, gv = 0, b = 0, ncc = 0, rmse = 0, inl = 0;

        for (int k = start; k < end; k++)
        {
            AlignedFrame cur = list[k];
            for (int p = 0; p < yLen; p++) avgY[p] += cur.Frame.Y[p];
            for (int p = 0; p < uvLen; p++)
            {
                avgCb[p] += cur.Frame.Cb[p];
                avgCr[p] += cur.Frame.Cr[p];
            }
            for (int p = 0; p < 8; p++) avgH[p] += cur.Homography[p];
            g += cur.Gain;
            gu += cur.GradU;
            gv += cur.GradV;
            b += cur.Bias;
            ncc += cur.NccScore;
            rmse += cur.ResidualRmse;
            inl += cur.InlierFraction;
        }

        float inv = 1.0f / count;
        for (int p = 0; p < yLen; p++) avgY[p] *= inv;
        for (int p = 0; p < uvLen; p++) { avgCb[p] *= inv; avgCr[p] *= inv; }
        for (int p = 0; p < 8; p++) avgH[p] *= inv;

        var avgFrame = new YuvFrame(
            rep.Frame.FrameIndex,
            rep.Frame.SegmentName + "_staticAvg",
            rep.Frame.PtsSeconds,
            'I',
            rep.Frame.PacketSizeBytes,
            rep.Frame.Width,
            rep.Frame.Height,
            avgY,
            avgCb,
            avgCr);

        return new AlignedFrame(
            avgFrame, avgH,
            g * inv, gu * inv, gv * inv, b * inv,
            ncc * inv, rmse * inv, inl * inv, 1.0f);
    }

    private static (int Bx, int By, int Bs) GetPhaseBin(AlignedFrame af)
    {
        float xMod = ((float)af.Homography[2] % 3.0f + 3.0f) % 3.0f;
        float yMod = ((float)af.Homography[5] % 3.0f + 3.0f) % 3.0f;
        int bx = Math.Clamp((int)(xMod * 2.0f), 0, 5);
        int by = Math.Clamp((int)(yMod * 2.0f), 0, 5);
        (float sx, _) = HomographyTracker.GetLocalScale(af.Homography);
        int bs = Math.Clamp((int)((sx - 0.5f) * 4.0f), 0, 4);
        return (bx, by, bs);
    }
}

