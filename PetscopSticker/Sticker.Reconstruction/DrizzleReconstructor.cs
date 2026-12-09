using Sticker.Core;
using Sticker.Geometry;

namespace Sticker.Reconstruction;

/// <summary>
/// Computes a bilinear pull-average baseline, sub-pixel Drizzle on native vertical scanline centers
/// (y % 3 == 1), and separate Cb/Cr accumulation for colorization.
/// </summary>
public sealed class DrizzleReconstructor
{
    public ReconstructionResult Reconstruct(
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier,
        out float[] avgPullY)
    {
        int hrW = rectifier.HrWidth;
        int hrH = rectifier.HrHeight;
        int hrLen = hrW * hrH;

        double[] drizSum = new double[hrLen];
        double[] drizWt = new double[hrLen];
        double[] pullSum = new double[hrLen];
        double[] pullWt = new double[hrLen];
        double[] cbSum = new double[hrLen];
        double[] crSum = new double[hrLen];

        float invRx = 1.0f / template.OvalRadiusX;
        float invRy = 1.0f / template.OvalRadiusY;

        foreach (AlignedFrame af in frames)
        {
            if (!HomographyTracker.TryInvertHomography(af.Homography, out double[] invH))
            {
                continue;
            }

            float wt = af.Weight;

            // 1. Pull average + Cb/Cr warp onto rectified canonical grid
            float minX = af.Frame.Width - 1, maxX = 0;
            float minY = af.Frame.Height - 1, maxY = 0;

            for (int hy = 0; hy < hrH; hy++)
            {
                for (int hx = 0; hx < hrW; hx++)
                {
                    (float u, float v) = rectifier.HrToTemplate(hx, hy);
                    (float sx, float sy) = HomographyTracker.WarpPoint(af.Homography, u, v);
                    if (sx < 1.0f || sx > af.Frame.Width - 2.0f || sy < 1.0f || sy > af.Frame.Height - 2.0f) continue;

                    minX = MathF.Min(minX, sx); maxX = MathF.Max(maxX, sx);
                    minY = MathF.Min(minY, sy); maxY = MathF.Max(maxY, sy);

                    float rawY = af.Frame.SampleYBilinear(sx, sy);
                    if (sy < 395.0f && rawY <= 0.012f) continue;

                    float normY = PhotometricNormalizer.NormalizePixel(af, rawY, u * invRx, v * invRy);
                    int idx = hy * hrW + hx;
                    pullSum[idx] += normY * wt;
                    pullWt[idx] += wt;
                    cbSum[idx] += af.Frame.SampleCbBilinear(sx, sy) * wt;
                    crSum[idx] += af.Frame.SampleCrBilinear(sx, sy) * wt;
                }
            }

            // 2. Drizzle drop from native vertical scanline centers (y % 3 == 1)
            int x0 = Math.Max(1, (int)MathF.Floor(minX) - 2);
            int x1 = Math.Min(af.Frame.Width - 2, (int)MathF.Ceiling(maxX) + 2);
            int y0 = Math.Max(1, (int)MathF.Floor(minY) - 3);
            int y1 = Math.Min(af.Frame.Height - 2, (int)MathF.Ceiling(maxY) + 3);
            // Snap y0 to phase y % 3 == 1
            int rem = y0 % CalibratedConstants.ScaleFactor;
            y0 += (CalibratedConstants.VerticalScanlineCenterPhase - rem + CalibratedConstants.ScaleFactor) % CalibratedConstants.ScaleFactor;

            for (int py = y0; py <= y1; py += CalibratedConstants.ScaleFactor)
            {
                for (int px = x0; px <= x1; px++)
                {
                    float rawY = af.Frame.SampleYBilinear(px, py);
                    if (py < 395 && rawY <= 0.012f) continue;

                    (float u, float v) = HomographyTracker.WarpPoint(invH, px, py);
                    (float hx, float hy) = rectifier.TemplateToHr(u, v);
                    int cx = (int)MathF.Round(hx);
                    int cy = (int)MathF.Round(hy);
                    if (cx < 0 || cx >= hrW || cy < 0 || cy >= hrH) continue;

                    float normY = PhotometricNormalizer.NormalizePixel(af, rawY, u * invRx, v * invRy);

                    // Drop footprint ~0.4 of a native scanline (~2 HR px radius) so Drizzle covers gaps cleanly
                    const int rad = 2;
                    const float inv2Sig2 = 1.0f / (2.0f * 1.15f * 1.15f);
                    for (int dy = -rad; dy <= rad; dy++)
                    {
                        int ty = cy + dy;
                        if (ty < 0 || ty >= hrH) continue;
                        float dyF = ty - hy;
                        for (int dx = -rad; dx <= rad; dx++)
                        {
                            int tx = cx + dx;
                            if (tx < 0 || tx >= hrW) continue;
                            float dxF = tx - hx;
                            float kW = MathF.Exp(-(dxF * dxF + dyF * dyF) * inv2Sig2) * wt;
                            int idx = ty * hrW + tx;
                            drizSum[idx] += normY * kW;
                            drizWt[idx] += kW;
                        }
                    }
                }
            }
        }

        avgPullY = new float[hrLen];
        float[] drizY = new float[hrLen];
        float[] drizWOut = new float[hrLen];
        float[] cbOut = new float[hrLen];
        float[] crOut = new float[hrLen];

        for (int i = 0; i < hrLen; i++)
        {
            double pw = Math.Max(pullWt[i], 1e-6);
            avgPullY[i] = (float)(pullSum[i] / pw);
            cbOut[i] = (float)(cbSum[i] / pw);
            crOut[i] = (float)(crSum[i] / pw);

            drizWOut[i] = (float)drizWt[i];
            drizY[i] = drizWt[i] > 1e-4 ? (float)(drizSum[i] / drizWt[i]) : avgPullY[i];
        }

        return new ReconstructionResult(hrW, hrH, drizY, drizWOut, (float[])drizY.Clone(), cbOut, crOut);
    }
}

