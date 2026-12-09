using Sticker.Core;
using Sticker.Geometry;

namespace Sticker.Reconstruction;

/// <summary>
/// Physically ordered sensor-space MAP Super-Resolution solver:
/// Forward operator per frame t: B_H264 * U_3xNN * B_h * Sample_240p(H_t * R^-1 * X),
/// optimized with Huber data loss + isotropic Huber-TV prior via Adam.
/// </summary>
public sealed class MapSuperResolver
{
    public sealed class FrameOperatorCache
    {
        public required int Rx0 { get; init; }
        public required int Ry0 { get; init; }
        public required int RoiW { get; init; }
        public required int RoiH { get; init; }
        public required int NatH { get; init; }
        public required float Weight { get; init; }
        public required float[] ObsNormY { get; init; }
        public required bool[] ValidMask { get; init; }
        public required float[] SampleHx { get; init; }
        public required float[] SampleHy { get; init; }
        public required bool[] SampleInBounds { get; init; }
    }

    private readonly float[] _kHoriz;
    private readonly float[] _kVert;
    private readonly int _radH;
    private readonly int _radV;

    public MapSuperResolver(
        float sigmaH = CalibratedConstants.HorizontalPsfSigma,
        float sigmaV = CalibratedConstants.VerticalBleedSigma)
    {
        (_kHoriz, _radH) = BuildGaussianKernel(sigmaH);
        (_kVert, _radV) = BuildGaussianKernel(sigmaV);
    }

    public float[] Solve(
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier,
        float[] initialHrY,
        int iterations = 100,
        float learningRate = 0.015f,
        float tvLambda = 0.012f,
        float huberDataDelta = 0.05f)
    {
        int hrW = rectifier.HrWidth;
        int hrH = rectifier.HrHeight;
        int hrLen = hrW * hrH;

        var caches = BuildFrameCaches(frames, template, rectifier);
        if (caches.Count == 0)
        {
            return (float[])initialHrY.Clone();
        }

        float totalWeight = 0.0f;
        foreach (var c in caches) totalWeight += c.Weight;
        float normFactor = 1.0f / MathF.Max(totalWeight, 1e-6f);

        float[] x = (float[])initialHrY.Clone();
        float[] grad = new float[hrLen];
        float[] m = new float[hrLen];
        float[] v = new float[hrLen];

        const float beta1 = 0.9f;
        const float beta2 = 0.999f;
        const float eps = 1e-8f;
        object mergeLock = new();

        for (int iter = 1; iter <= iterations; iter++)
        {
            Array.Clear(grad);

            Parallel.ForEach(
                caches,
                () => new float[hrLen],
                (cache, _, localGrad) =>
                {
                    AccumulateFrameDataGradient(x, hrW, hrH, cache, huberDataDelta, localGrad);
                    return localGrad;
                },
                localGrad =>
                {
                    lock (mergeLock)
                    {
                        for (int i = 0; i < hrLen; i++) grad[i] += localGrad[i];
                    }
                });

            for (int i = 0; i < hrLen; i++) grad[i] *= normFactor;

            if (tvLambda > 0.0f)
            {
                AddHuberTvGradient(x, hrW, hrH, tvLambda, tvEps: 0.01f, grad);
            }

            float lrT = learningRate * MathF.Sqrt(1.0f - MathF.Pow(beta2, iter)) / (1.0f - MathF.Pow(beta1, iter));
            for (int i = 0; i < hrLen; i++)
            {
                float g = grad[i];
                m[i] = beta1 * m[i] + (1.0f - beta1) * g;
                v[i] = beta2 * v[i] + (1.0f - beta2) * g * g;
                x[i] = Math.Clamp(x[i] - lrT * m[i] / (MathF.Sqrt(v[i]) + eps), -0.15f, 1.25f);
            }
        }

        return x;
    }

    public FrameOperatorCache? BuildCacheForFrame(AlignedFrame af, StickerTemplate template, AspectRectifier rectifier)
    {
        if (!HomographyTracker.TryInvertHomography(af.Homography, out double[] invH))
        {
            return null;
        }

        // Bounding box of warped sticker in video frame
        float minX = af.Frame.Width - 1, maxX = 0;
        float minY = af.Frame.Height - 1, maxY = 0;
        foreach ((float cx, float cy) in new[]
        {
            (-template.HalfWidth, -template.HalfHeight),
            (template.HalfWidth, -template.HalfHeight),
            (-template.HalfWidth, template.HalfHeight),
            (template.HalfWidth, template.HalfHeight),
        })
        {
            (float wx, float wy) = HomographyTracker.WarpPoint(af.Homography, cx, cy);
            minX = MathF.Min(minX, wx); maxX = MathF.Max(maxX, wx);
            minY = MathF.Min(minY, wy); maxY = MathF.Max(maxY, wy);
        }

        int rx0 = Math.Max(0, (int)MathF.Floor(minX) - 2);
        int rx1 = Math.Min(af.Frame.Width, (int)MathF.Ceiling(maxX) + 3);
        int ry0Raw = Math.Max(0, (int)MathF.Floor(minY) - 3);
        // Align ry0 to exact 3-row scanline block start (ry0 % 3 == 0)
        int ry0 = (ry0Raw / CalibratedConstants.ScaleFactor) * CalibratedConstants.ScaleFactor;
        int ry1Raw = Math.Min(af.Frame.Height, (int)MathF.Ceiling(maxY) + 3);
        int natH = (ry1Raw - ry0 + CalibratedConstants.ScaleFactor - 1) / CalibratedConstants.ScaleFactor;
        int roiH = natH * CalibratedConstants.ScaleFactor;
        if (ry0 + roiH > af.Frame.Height)
        {
            natH = (af.Frame.Height - ry0) / CalibratedConstants.ScaleFactor;
            roiH = natH * CalibratedConstants.ScaleFactor;
        }
        int roiW = rx1 - rx0;
        if (roiW < 8 || natH < 4) return null;

        int hrW = rectifier.HrWidth;
        int hrH = rectifier.HrHeight;
        float invRx = 1.0f / template.OvalRadiusX;
        float invRy = 1.0f / template.OvalRadiusY;

        float[] obsNorm = new float[roiW * roiH];
        bool[] valid = new bool[roiW * roiH];

        for (int y = 0; y < roiH; y++)
        {
            int fy = ry0 + y;
            for (int x = 0; x < roiW; x++)
            {
                int fx = rx0 + x;
                float rawY = af.Frame.Y[fy * af.Frame.Width + fx];
                int idx = y * roiW + x;

                if (fy < 395 && rawY <= 0.012f)
                {
                    valid[idx] = false;
                    continue;
                }

                (float u, float v) = HomographyTracker.WarpPoint(invH, fx, fy);
                obsNorm[idx] = PhotometricNormalizer.NormalizePixel(af, rawY, u * invRx, v * invRy);
                valid[idx] = MathF.Abs(u) <= template.HalfWidth && MathF.Abs(v) <= template.HalfHeight;
            }
        }

        float[] sampleHx = new float[roiW * natH];
        float[] sampleHy = new float[roiW * natH];
        bool[] inBounds = new bool[roiW * natH];

        for (int ny = 0; ny < natH; ny++)
        {
            float fy = ry0 + ny * CalibratedConstants.ScaleFactor + CalibratedConstants.VerticalScanlineCenterPhase;
            for (int x = 0; x < roiW; x++)
            {
                float fx = rx0 + x;
                (float u, float v) = HomographyTracker.WarpPoint(invH, fx, fy);
                (float hx, float hy) = rectifier.TemplateToHr(u, v);
                int idx = ny * roiW + x;
                sampleHx[idx] = hx;
                sampleHy[idx] = hy;
                inBounds[idx] = hx >= 0.0f && hx <= hrW - 1.0001f && hy >= 0.0f && hy <= hrH - 1.0001f;
            }
        }

        return new FrameOperatorCache
        {
            Rx0 = rx0,
            Ry0 = ry0,
            RoiW = roiW,
            RoiH = roiH,
            NatH = natH,
            Weight = af.Weight,
            ObsNormY = obsNorm,
            ValidMask = valid,
            SampleHx = sampleHx,
            SampleHy = sampleHy,
            SampleInBounds = inBounds,
        };
    }

    public List<FrameOperatorCache> BuildFrameCaches(
        IReadOnlyList<AlignedFrame> frames,
        StickerTemplate template,
        AspectRectifier rectifier)
    {
        var list = new List<FrameOperatorCache>(frames.Count);
        foreach (AlignedFrame af in frames)
        {
            var c = BuildCacheForFrame(af, template, rectifier);
            if (c is not null) list.Add(c);
        }
        return list;
    }

    /// <summary>
    /// Applies B_H264 * U_3xNN * B_h to a native-resolution 240p ROI buffer.
    /// </summary>
    public void ApplySensorBlur(float[] nat, int roiW, int natH, int roiH, float[] predOut)
    {
        float[] horiz = new float[roiW * natH];
        ConvolveHorizontal(nat, roiW, natH, _kHoriz, _radH, horiz);

        float[] up = new float[roiW * roiH];
        for (int ny = 0; ny < natH; ny++)
        {
            int srcOff = ny * roiW;
            for (int r = 0; r < CalibratedConstants.ScaleFactor; r++)
            {
                Array.Copy(horiz, srcOff, up, (ny * CalibratedConstants.ScaleFactor + r) * roiW, roiW);
            }
        }

        Array.Clear(predOut);
        ConvolveVertical(up, roiW, roiH, _kVert, _radV, predOut);
    }

    /// <summary>
    /// Applies the exact transpose (B_H264 * U_3xNN * B_h)^T to a video-space ROI residual/gradient buffer.
    /// </summary>
    public void ApplySensorBlurAdjoint(float[] dPred, int roiW, int natH, int roiH, float[] dNatOut)
    {
        float[] dUp = new float[roiW * roiH];
        ConvolveVerticalAdjoint(dPred, roiW, roiH, _kVert, _radV, dUp);

        float[] dHoriz = new float[roiW * natH];
        for (int ny = 0; ny < natH; ny++)
        {
            int dstOff = ny * roiW;
            for (int r = 0; r < CalibratedConstants.ScaleFactor; r++)
            {
                int srcOff = (ny * CalibratedConstants.ScaleFactor + r) * roiW;
                for (int x = 0; x < roiW; x++) dHoriz[dstOff + x] += dUp[srcOff + x];
            }
        }

        Array.Clear(dNatOut);
        ConvolveHorizontalAdjoint(dHoriz, roiW, natH, _kHoriz, _radH, dNatOut);
    }

    /// <summary>
    /// Runs the forward operator B_H264 * U_3xNN * B_h * Sample_240p(H_t * R^-1 * X).
    /// </summary>
    public float[] ForwardSimulateRoi(float[] hrX, int hrW, int hrH, FrameOperatorCache c)
    {
        // 1. Sample_240p
        float[] nat = new float[c.RoiW * c.NatH];
        for (int i = 0; i < nat.Length; i++)
        {
            if (c.SampleInBounds[i])
            {
                nat[i] = YuvFrame.BilinearSample(hrX, hrW, hrH, c.SampleHx[i], c.SampleHy[i]);
            }
        }

        float[] pred = new float[c.RoiW * c.RoiH];
        ApplySensorBlur(nat, c.RoiW, c.NatH, c.RoiH, pred);
        return pred;
    }

    /// <summary>
    /// Computes exact analytical gradient of w_t * sum Huber(pred - obs) w.r.t. hrX via reverse-mode adjoint.
    /// </summary>
    public void AccumulateFrameDataGradient(
        float[] hrX, int hrW, int hrH,
        FrameOperatorCache c,
        float huberDelta,
        float[] gradOut)
    {
        float[] pred = ForwardSimulateRoi(hrX, hrW, hrH, c);

        // 1. Data loss derivative w.r.t. pred
        float[] dPred = new float[c.RoiW * c.RoiH];
        for (int i = 0; i < dPred.Length; i++)
        {
            if (!c.ValidMask[i]) continue;
            float r = pred[i] - c.ObsNormY[i];
            float absR = MathF.Abs(r);
            float d = absR <= huberDelta ? r : huberDelta * MathF.Sign(r);
            dPred[i] = c.Weight * d;
        }

        // 2-4. Adjoint of B_H264 * U_3xNN * B_h
        float[] dNat = new float[c.RoiW * c.NatH];
        ApplySensorBlurAdjoint(dPred, c.RoiW, c.NatH, c.RoiH, dNat);

        // 5. Adjoint of Sample_240p (bilinear scatter back to hrX)
        for (int i = 0; i < dNat.Length; i++)
        {
            if (!c.SampleInBounds[i]) continue;
            float val = dNat[i];
            if (val == 0.0f) continue;

            float hx = c.SampleHx[i];
            float hy = c.SampleHy[i];
            int ix = Math.Clamp((int)MathF.Floor(hx), 0, hrW - 2);
            int iy = Math.Clamp((int)MathF.Floor(hy), 0, hrH - 2);
            float fx = hx - ix;
            float fy = hy - iy;

            int i00 = iy * hrW + ix;
            gradOut[i00] += val * (1.0f - fx) * (1.0f - fy);
            gradOut[i00 + 1] += val * fx * (1.0f - fy);
            gradOut[i00 + hrW] += val * (1.0f - fx) * fy;
            gradOut[i00 + hrW + 1] += val * fx * fy;
        }
    }

    public float ComputeDataObjective(float[] hrX, int hrW, int hrH, FrameOperatorCache c, float huberDelta)
    {
        float[] pred = ForwardSimulateRoi(hrX, hrW, hrH, c);
        double loss = 0.0;
        for (int i = 0; i < pred.Length; i++)
        {
            if (!c.ValidMask[i]) continue;
            float r = MathF.Abs(pred[i] - c.ObsNormY[i]);
            loss += r <= huberDelta ? 0.5f * r * r : huberDelta * (r - 0.5f * huberDelta);
        }
        return (float)(c.Weight * loss);
    }

    private static void AddHuberTvGradient(float[] x, int w, int h, float lambda, float tvEps, float[] grad)
    {
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            for (int xIdx = 0; xIdx < w; xIdx++)
            {
                int i = row + xIdx;
                float gx = xIdx + 1 < w ? x[i + 1] - x[i] : 0.0f;
                float gy = y + 1 < h ? x[i + w] - x[i] : 0.0f;
                float norm = MathF.Sqrt(gx * gx + gy * gy + tvEps * tvEps);
                float px = gx / norm;
                float py = gy / norm;

                // d/dx of TV(x): -div(p)
                if (xIdx + 1 < w)
                {
                    grad[i] -= lambda * px;
                    grad[i + 1] += lambda * px;
                }
                if (y + 1 < h)
                {
                    grad[i] -= lambda * py;
                    grad[i + w] += lambda * py;
                }
            }
        }
    }

    private static void ConvolveHorizontal(float[] src, int w, int h, float[] k, int rad, float[] dst)
    {
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            for (int x = 0; x < w; x++)
            {
                float acc = 0.0f;
                for (int i = -rad; i <= rad; i++)
                {
                    int sx = Math.Clamp(x + i, 0, w - 1);
                    acc += k[i + rad] * src[row + sx];
                }
                dst[row + x] = acc;
            }
        }
    }

    private static void ConvolveHorizontalAdjoint(float[] dDst, int w, int h, float[] k, int rad, float[] dSrc)
    {
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            for (int x = 0; x < w; x++)
            {
                float v = dDst[row + x];
                if (v == 0.0f) continue;
                for (int i = -rad; i <= rad; i++)
                {
                    int sx = Math.Clamp(x + i, 0, w - 1);
                    dSrc[row + sx] += k[i + rad] * v;
                }
            }
        }
    }

    private static void ConvolveVertical(float[] src, int w, int h, float[] k, int rad, float[] dst)
    {
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            for (int i = -rad; i <= rad; i++)
            {
                int sy = Math.Clamp(y + i, 0, h - 1);
                float kw = k[i + rad];
                int sRow = sy * w;
                for (int x = 0; x < w; x++)
                {
                    dst[row + x] += kw * src[sRow + x];
                }
            }
        }
    }

    private static void ConvolveVerticalAdjoint(float[] dDst, int w, int h, float[] k, int rad, float[] dSrc)
    {
        for (int y = 0; y < h; y++)
        {
            int row = y * w;
            for (int i = -rad; i <= rad; i++)
            {
                int sy = Math.Clamp(y + i, 0, h - 1);
                float kw = k[i + rad];
                int sRow = sy * w;
                for (int x = 0; x < w; x++)
                {
                    dSrc[sRow + x] += kw * dDst[row + x];
                }
            }
        }
    }

    private static (float[] Kernel, int Radius) BuildGaussianKernel(float sigma)
    {
        if (sigma <= 0.1f) return ([1.0f], 0);
        int rad = (int)MathF.Ceiling(3.0f * sigma);
        float[] k = new float[2 * rad + 1];
        float sum = 0.0f;
        for (int i = -rad; i <= rad; i++)
        {
            float v = MathF.Exp(-0.5f * (i / sigma) * (i / sigma));
            k[i + rad] = v;
            sum += v;
        }
        for (int i = 0; i < k.Length; i++) k[i] /= sum;
        return (k, rad);
    }
}

