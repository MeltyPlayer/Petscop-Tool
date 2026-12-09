using Sticker.Core;
using Sticker.Geometry;
using Sticker.Reconstruction;

namespace Sticker.ForwardModel;

public sealed record FrameVerifiedMatch(string Line1, string Line2, float FrameSpaceNcc, float FrameSpaceRmse, bool IsDecoy);

/// <summary>
/// Stage 2 verification: composites two-line PetscopWide candidates onto the sticker background,
/// maps back into raw canonical space via OrthoRectifier, simulates all sharp aligned frames via
/// MapSuperResolver.ForwardSimulateRoi, and scores directly in observation space.
/// </summary>
public sealed class FrameSpaceVerifier
{
    public IReadOnlyList<FrameVerifiedMatch> VerifyPairs(
        IReadOnlyList<(string Line1, string Line2, bool IsDecoy)> pairs,
        float[] orthoY,
        OrthoRectifier ortho,
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier,
        MapSuperResolver solver,
        int maxFrames = 45)
    {
        StickerOvalRegion oval = LineMatcher.DetectOvalRegion(orthoY, ortho.Width, ortho.Height);

        // Select sharpest, largest-scale frames
        var topFrames = frames
            .Where(f => HomographyTracker.GetLocalScale(f.Homography).ScaleX >= 0.80f)
            .OrderByDescending(f => f.Weight)
            .Take(maxFrames)
            .ToList();
        if (topFrames.Count == 0)
        {
            topFrames = frames.OrderByDescending(f => f.Weight).Take(Math.Min(maxFrames, frames.Count)).ToList();
        }

        List<MapSuperResolver.FrameOperatorCache> caches = solver.BuildFrameCaches(topFrames, template, rectifier);
        if (caches.Count == 0) return [];

        // Build canonical interior mask inside HR space
        bool[] hrInteriorMask = new bool[ortho.Width * ortho.Height];
        for (int hy = 0; hy < ortho.Height; hy++)
        {
            for (int hx = 0; hx < ortho.Width; hx++)
            {
                (float ox, float oy) = ortho.CanonicalToOrtho(hx, hy);
                int iox = Math.Clamp((int)MathF.Round(ox), 0, ortho.Width - 1);
                int ioy = Math.Clamp((int)MathF.Round(oy), 0, ortho.Height - 1);
                hrInteriorMask[hy * ortho.Width + hx] = oval.OvalMask[ioy * ortho.Width + iox];
            }
        }

        var lineMatcher = new LineMatcher();
        float fontScale = Math.Clamp(oval.RadiusY * 0.026f, 2.0f, 3.0f);
        float y1Top = oval.CenterY - oval.RadiusY * 0.42f;
        float y2Top = oval.CenterY + oval.RadiusY * 0.18f;

        var results = new List<FrameVerifiedMatch>(pairs.Count);
        foreach ((string l1, string l2, bool isDecoy) in pairs)
        {
            float[] ink1 = lineMatcher.RenderCrispLineBitmap(l1, ortho.Width, ortho.Height, fontScale, oval.CenterX, y1Top);
            float[] ink2 = lineMatcher.RenderCrispLineBitmap(l2, ortho.Width, ortho.Height, fontScale, oval.CenterX, y2Top);

            // Composite onto clean sticker paper in ortho space, then un-rectify to canonical HR space
            float[] orthoCand = new float[ortho.Width * ortho.Height];
            for (int i = 0; i < orthoCand.Length; i++)
            {
                float ink = MathF.Min(1.0f, ink1[i] + ink2[i]);
                orthoCand[i] = oval.OvalMask[i] ? (oval.BackgroundLuma - ink * 0.45f * oval.BackgroundLuma) : orthoY[i];
            }

            float[] hrCand = new float[ortho.Width * ortho.Height];
            for (int hy = 0; hy < ortho.Height; hy++)
            {
                for (int hx = 0; hx < ortho.Width; hx++)
                {
                    (float ox, float oy) = ortho.CanonicalToOrtho(hx, hy);
                    hrCand[hy * ortho.Width + hx] = YuvFrame.BilinearSample(orthoCand, ortho.Width, ortho.Height, ox, oy);
                }
            }

            // Simulate & score against aligned video frames strictly inside the sticker oval!
            // Mask ROI to interior oval pixels only by computing observation-space NCC over interior
            double nccSum = 0, sqErrSum = 0, wSum = 0;
            foreach (var c in caches)
            {
                float[] sim = solver.ForwardSimulateRoi(hrCand, ortho.Width, ortho.Height, c);

                // Collect valid interior pixels (avoiding ring & censor box)
                var simVals = new List<float>(c.RoiW * c.RoiH / 2);
                var obsVals = new List<float>(c.RoiW * c.RoiH / 2);
                for (int py = 0; py < c.RoiH; py++)
                {
                    int ny = py / CalibratedConstants.ScaleFactor;
                    for (int px = 0; px < c.RoiW; px++)
                    {
                        int rIdx = py * c.RoiW + px;
                        if (!c.ValidMask[rIdx]) continue;
                        int sIdx = ny * c.RoiW + px;
                        if (!c.SampleInBounds[sIdx]) continue;
                        int hx = Math.Clamp((int)MathF.Round(c.SampleHx[sIdx]), 0, ortho.Width - 1);
                        int hy = Math.Clamp((int)MathF.Round(c.SampleHy[sIdx]), 0, ortho.Height - 1);
                        if (!hrInteriorMask[hy * ortho.Width + hx]) continue;

                        simVals.Add(sim[rIdx]);
                        obsVals.Add(c.ObsNormY[rIdx]);
                    }
                }

                if (simVals.Count < 40) continue;

                double ms = 0, mo = 0;
                for (int k = 0; k < simVals.Count; k++) { ms += simVals[k]; mo += obsVals[k]; }
                ms /= simVals.Count;
                mo /= simVals.Count;

                double vs = 0, vo = 0, cov = 0;
                for (int k = 0; k < simVals.Count; k++)
                {
                    double ds = simVals[k] - ms;
                    double dObs = obsVals[k] - mo;
                    vs += ds * ds;
                    vo += dObs * dObs;
                    cov += ds * dObs;
                }
                double denom = Math.Sqrt(Math.Max(vs * vo, 1e-12));
                double ncc = cov / denom;
                double a = cov / Math.Max(vs, 1e-12);
                double b = mo - a * ms;
                double mse = 0;
                for (int k = 0; k < simVals.Count; k++)
                {
                    double err = obsVals[k] - (a * simVals[k] + b);
                    mse += err * err;
                }
                mse /= simVals.Count;

                nccSum += ncc * c.Weight;
                sqErrSum += mse * c.Weight;
                wSum += c.Weight;
            }

            float avgNcc = wSum > 0 ? (float)(nccSum / wSum) : 0.0f;
            float rmse = wSum > 0 ? MathF.Sqrt((float)(sqErrSum / wSum)) : 1.0f;
            results.Add(new FrameVerifiedMatch(l1, l2, avgNcc, rmse, isDecoy));
        }

        return results.OrderByDescending(r => r.FrameSpaceNcc).ToList();
    }
}

