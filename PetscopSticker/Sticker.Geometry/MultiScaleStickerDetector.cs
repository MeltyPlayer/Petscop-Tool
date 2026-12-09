using Sticker.Core;

namespace Sticker.Geometry;

public readonly record struct CoarseDetection(float CenterX, float CenterY, float Scale, float NccScore);

/// <summary>
/// Full-frame-width (x in [0..960], y in [305..640]) multi-scale FFT normalized cross-correlation
/// detector so both left-foreground and right-side return views are captured without party-hat false positives.
/// </summary>
public sealed class MultiScaleStickerDetector
{
    private const int RoiTop = 300;
    private const int RoiBottom = 640;
    private const int FftW = 512; // >= 960 / 2 = 480
    private const int FftH = 256; // >= (640 - 300) / 2 = 170

    private sealed record ScaledKernel(
        float Scale,
        int KernelW,
        int KernelH,
        float MaskArea,
        float[] RevTemplateFftR,
        float[] RevTemplateFftI,
        float[] RevMaskFftR,
        float[] RevMaskFftI);

    private readonly List<ScaledKernel> _kernels = new();

    public MultiScaleStickerDetector(StickerTemplate template, float[]? scales = null)
    {
        float[] scaleList = scales ?? [0.60f, 0.75f, 0.90f, 1.05f, 1.20f, 1.35f];
        foreach (float sc in scaleList)
        {
            int kw = Math.Max(8, (int)MathF.Round(template.Width * sc * 0.5f));
            int kh = Math.Max(8, (int)MathF.Round(template.Height * sc * 0.5f));

            float[] tVals = new float[kw * kh];
            float[] mVals = new float[kw * kh];
            double sum = 0.0, area = 0.0;

            for (int y = 0; y < kh; y++)
            {
                float v = (y - kh * 0.5f) / (sc * 0.5f) + template.HalfHeight;
                for (int x = 0; x < kw; x++)
                {
                    float u = (x - kw * 0.5f) / (sc * 0.5f) + template.HalfWidth;
                    float m = SampleGrid(template.CoarseMask, template.Width, template.Height, u, v) > 0.5f ? 1.0f : 0.0f;
                    float t = SampleGrid(template.RawY, template.Width, template.Height, u, v);
                    int idx = y * kw + x;
                    mVals[idx] = m;
                    tVals[idx] = t;
                    sum += t * m;
                    area += m;
                }
            }

            float mean = (float)(sum / Math.Max(area, 1.0));
            double energy = 0.0;
            for (int i = 0; i < tVals.Length; i++)
            {
                tVals[i] = (tVals[i] - mean) * mVals[i];
                energy += tVals[i] * tVals[i];
            }
            float norm = 1.0f / MathF.Sqrt((float)Math.Max(energy, 1e-6));
            for (int i = 0; i < tVals.Length; i++) tVals[i] *= norm;

            float[] tPadR = new float[FftW * FftH];
            float[] tPadI = new float[FftW * FftH];
            float[] mPadR = new float[FftW * FftH];
            float[] mPadI = new float[FftW * FftH];

            for (int y = 0; y < kh; y++)
            {
                for (int x = 0; x < kw; x++)
                {
                    int src = (kh - 1 - y) * kw + (kw - 1 - x);
                    int dst = y * FftW + x;
                    tPadR[dst] = tVals[src];
                    mPadR[dst] = mVals[src];
                }
            }

            Fft2D.Forward2D(tPadR, tPadI, FftW, FftH);
            Fft2D.Forward2D(mPadR, mPadI, FftW, FftH);

            _kernels.Add(new ScaledKernel(sc, kw, kh, (float)area, tPadR, tPadI, mPadR, mPadI));
        }
    }

    public CoarseDetection? Detect(YuvFrame frame, float minNcc = 0.68f)
    {
        int roiW = frame.Width / 2;               // 480
        int roiH = (RoiBottom - RoiTop) / 2;      // 170

        float[] imgR = new float[FftW * FftH];
        float[] imgI = new float[FftW * FftH];
        float[] sqR = new float[FftW * FftH];
        float[] sqI = new float[FftW * FftH];

        for (int y = 0; y < roiH; y++)
        {
            int sy = RoiTop + y * 2;
            for (int x = 0; x < roiW; x++)
            {
                float val = frame.Y[sy * frame.Width + x * 2];
                int dst = y * FftW + x;
                imgR[dst] = val;
                sqR[dst] = val * val;
            }
        }

        Fft2D.Forward2D(imgR, imgI, FftW, FftH);
        Fft2D.Forward2D(sqR, sqI, FftW, FftH);

        float[] numR = new float[FftW * FftH];
        float[] numI = new float[FftW * FftH];
        float[] sumR = new float[FftW * FftH];
        float[] sumI = new float[FftW * FftH];
        float[] sqSumR = new float[FftW * FftH];
        float[] sqSumI = new float[FftW * FftH];

        CoarseDetection? best = null;

        foreach (ScaledKernel k in _kernels)
        {
            MultiplyComplex(imgR, imgI, k.RevTemplateFftR, k.RevTemplateFftI, numR, numI);
            MultiplyComplex(imgR, imgI, k.RevMaskFftR, k.RevMaskFftI, sumR, sumI);
            MultiplyComplex(sqR, sqI, k.RevMaskFftR, k.RevMaskFftI, sqSumR, sqSumI);

            Fft2D.Inverse2D(numR, numI, FftW, FftH);
            Fft2D.Inverse2D(sumR, sumI, FftW, FftH);
            Fft2D.Inverse2D(sqSumR, sqSumI, FftW, FftH);

            int yMin = k.KernelH / 2;
            int yMax = roiH + k.KernelH / 2;
            int xMin = k.KernelW / 2;
            int xMax = roiW + k.KernelW / 2;

            for (int cy = yMin; cy < yMax; cy++)
            {
                if (cy >= FftH) break;
                float fullY = (cy - k.KernelH * 0.5f + 0.5f) * 2.0f + RoiTop;
                if (fullY < CalibratedConstants.CoarseDetectionMinY || fullY > CalibratedConstants.CoarseDetectionMaxY)
                {
                    continue;
                }

                for (int cx = xMin; cx < xMax; cx++)
                {
                    if (cx >= FftW) break;
                    int idx = cy * FftW + cx;
                    float s1 = sumR[idx];
                    float s2 = sqSumR[idx];
                    float var = s2 - (s1 * s1) / k.MaskArea;
                    if (var <= 1e-4f) continue;

                    float ncc = numR[idx] / MathF.Sqrt(var);
                    if (ncc >= minNcc && (best is null || ncc > best.Value.NccScore))
                    {
                        float fullX = (cx - k.KernelW * 0.5f + 0.5f) * 2.0f;
                        best = new CoarseDetection(fullX, fullY, k.Scale, ncc);
                    }
                }
            }
        }

        return best;
    }

    private static void MultiplyComplex(
        float[] ar, float[] ai,
        float[] br, float[] bi,
        float[] cr, float[] ci)
    {
        for (int i = 0; i < ar.Length; i++)
        {
            cr[i] = ar[i] * br[i] - ai[i] * bi[i];
            ci[i] = ar[i] * bi[i] + ai[i] * br[i];
        }
    }

    private static float SampleGrid(float[] data, int w, int h, float x, float y)
    {
        if (x < 0 || x > w - 1 || y < 0 || y > h - 1) return 0.0f;
        return YuvFrame.BilinearSample(data, w, h, x, y);
    }
}

