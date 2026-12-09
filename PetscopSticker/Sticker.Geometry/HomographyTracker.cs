using Sticker.Core;

namespace Sticker.Geometry;

/// <summary>
/// Coarse-to-fine 8-DOF planar homography tracker using IRLS Huber outlier rejection
/// on alignment support (black oval ring + purple ribbon), masking censor-box and clipped regions.
/// </summary>
public sealed class HomographyTracker
{
    private readonly StickerTemplate _template;
    private readonly float[] _tBlur3;
    private readonly float[] _tBlur1;

    public HomographyTracker(StickerTemplate template)
    {
        _template = template;
        _tBlur3 = StickerTemplate.GaussianBlur(template.NormalizedY, template.Width, template.Height, 3.0f);
        _tBlur1 = StickerTemplate.GaussianBlur(template.NormalizedY, template.Width, template.Height, 1.2f);
    }

    public static (float X, float Y) WarpPoint(double[] h, float u, float v)
    {
        double denom = h[6] * u + h[7] * v + 1.0;
        if (Math.Abs(denom) < 1e-6) denom = 1e-6;
        float x = (float)((h[0] * u + h[1] * v + h[2]) / denom);
        float y = (float)((h[3] * u + h[4] * v + h[5]) / denom);
        return (x, y);
    }

    public static (float ScaleX, float ScaleY) GetLocalScale(double[] h) =>
        ((float)(h[0] - h[2] * h[6]), (float)(h[4] - h[5] * h[7]));

    public static bool TryInvertHomography(double[] h, out double[] inv)
    {
        double a = h[0], b = h[1], c = h[2];
        double d = h[3], e = h[4], f = h[5];
        double g = h[6], k = h[7], l = 1.0;

        double m00 = e * l - f * k;
        double m01 = c * k - b * l;
        double m02 = b * f - c * e;
        double m10 = f * g - d * l;
        double m11 = a * l - c * g;
        double m12 = c * d - a * f;
        double m20 = d * k - e * g;
        double m21 = b * g - a * k;
        double m22 = a * e - b * d;

        double det = a * m00 + b * m10 + c * m20;
        if (Math.Abs(det) < 1e-12 || Math.Abs(m22) < 1e-12)
        {
            inv = [];
            return false;
        }

        double invDet = 1.0 / det;
        inv =
        [
            m00 * invDet, m01 * invDet, m02 * invDet,
            m10 * invDet, m11 * invDet, m12 * invDet,
            m20 * invDet, m21 * invDet, m22 * invDet,
        ];
        return true;
    }

    public AlignedFrame? Align(YuvFrame frame, CoarseDetection init)
    {
        int roiPadX = 140;
        int roiPadY = 120;
        int ox = Math.Max(0, (int)MathF.Floor(init.CenterX) - roiPadX);
        int oy = Math.Max(0, (int)MathF.Floor(init.CenterY) - roiPadY);
        int rx1 = Math.Min(frame.Width, (int)MathF.Ceiling(init.CenterX) + roiPadX);
        int ry1 = Math.Min(frame.Height, (int)MathF.Ceiling(init.CenterY) + roiPadY);
        int rw = rx1 - ox;
        int rh = ry1 - oy;
        if (rw < 40 || rh < 40) return null;

        float[] roiY = new float[rw * rh];
        for (int y = 0; y < rh; y++)
        {
            Array.Copy(frame.Y, (oy + y) * frame.Width + ox, roiY, y * rw, rw);
        }

        // Factor out anchor (anchorX, anchorY) in ROI coordinates so projective terms h6,h7 stay well-conditioned!
        double anchorX = init.CenterX - ox;
        double anchorY = init.CenterY - oy;

        // Centered state p[0..7] = H, p[8..11] = [gain, bias, gradU, gradV]:
        double[] p =
        [
            init.Scale, 0.0, 0.0,
            0.0, init.Scale, 0.0,
            0.0, 0.0,
            Math.Max(_template.TemplateStd, 0.04f),
            _template.TemplateMean,
            0.0,
            0.0,
        ];

        // Precompute solid censor-box mask on unblurred roiY (must be solid dark >= 4px thick, never a thin ring)
        bool[] censorMask = BuildCensorMask(roiY, rw, rh, oy);

        // Coarse stages lock projective terms (6-DOF affine), fine stage unlocks 8-DOF homography.
        RunGaussNewton(roiY, censorMask, rw, rh, ox, oy, anchorX, anchorY, _tBlur3, 3.0f, p, iterations: 12, unlockProjective: false);
        RunGaussNewton(roiY, censorMask, rw, rh, ox, oy, anchorX, anchorY, _tBlur1, 1.2f, p, iterations: 12, unlockProjective: false);
        RunGaussNewton(roiY, censorMask, rw, rh, ox, oy, anchorX, anchorY, _template.NormalizedY, 0.0f, p, iterations: 15, unlockProjective: true);

        // Convert centered ROI parameterization back to full-frame 8-DOF homography:
        // fullX = ((p0 + fullAnchorX*p6)*u + (p1 + fullAnchorX*p7)*v + (p2 + fullAnchorX)) / (p6*u + p7*v + 1)
        double fullAnchorX = anchorX + ox;
        double fullAnchorY = anchorY + oy;
        double[] h =
        [
            p[0] + fullAnchorX * p[6], p[1] + fullAnchorX * p[7], p[2] + fullAnchorX,
            p[3] + fullAnchorY * p[6], p[4] + fullAnchorY * p[7], p[5] + fullAnchorY,
            p[6], p[7],
        ];

        if (p[0] < 0.45 || p[0] > 1.65 || p[4] < 0.45 || p[4] > 1.65 || Math.Abs(p[1]) > 0.25 || Math.Abs(p[3]) > 0.25)
        {
            return null;
        }

        (float ncc, float rmse, float inlierFrac) = EvaluateAlignment(frame, h);
        if (ncc < 0.80f || inlierFrac < 0.62f)
        {
            return null;
        }

        (float gain, float gradU, float gradV, float bias) = PhotometricNormalizer.FitSpotlightRamp(frame, _template, h);
        return new AlignedFrame(frame, h, gain, gradU, gradV, bias, ncc, rmse, inlierFrac, 1.0f);
    }

    private void RunGaussNewton(
        float[] roiY, bool[] censorMask, int rw, int rh, int ox, int oy,
        double anchorX, double anchorY,
        float[] templateNorm, float sigma, double[] p, int iterations, bool unlockProjective)
    {
        float[] smoothed = sigma > 0.0f ? StickerTemplate.GaussianBlur(roiY, rw, rh, sigma) : roiY;
        ComputeGradients(smoothed, rw, rh, out float[] gx, out float[] gy);
        int censorPad = Math.Max(3, (int)MathF.Ceiling(sigma * 2.0f) + 2);

        int tw = _template.Width;
        int th = _template.Height;
        double[,] Hmat = new double[12, 12];
        double[] grad = new double[12];
        double[] dp = new double[12];
        double[] j = new double[12];
        float invRx = 1.0f / _template.OvalRadiusX;
        float invRy = 1.0f / _template.OvalRadiusY;

        const float huberDelta = 0.08f;

        for (int iter = 0; iter < iterations; iter++)
        {
            Array.Clear(Hmat);
            Array.Clear(grad);

            for (int ty = 0; ty < th; ty++)
            {
                float v = ty - _template.HalfHeight;
                for (int tx = 0; tx < tw; tx++)
                {
                    int tidx = ty * tw + tx;
                    float maskW = _template.AlignmentSupportMask[tidx];
                    if (maskW <= 0.0f) continue;

                    float u = tx - _template.HalfWidth;
                    double denom = p[6] * u + p[7] * v + 1.0;
                    if (denom < 0.3) continue;

                    double invD = 1.0 / denom;
                    double dxLocal = (p[0] * u + p[1] * v + p[2]) * invD;
                    double dyLocal = (p[3] * u + p[4] * v + p[5]) * invD;
                    float sx = (float)(anchorX + dxLocal);
                    float sy = (float)(anchorY + dyLocal);

                    if (sx < 1.0f || sx > rw - 2.0f || sy < 1.0f || sy > rh - 2.0f) continue;

                    // Mask out solid upper censor box pixels + blur-halo margin
                    int isx = Math.Clamp((int)MathF.Round(sx), 0, rw - 1);
                    int isy = Math.Clamp((int)MathF.Round(sy), 0, rh - 1);
                    if (censorMask[isy * rw + isx] || censorMask[Math.Max(0, isy - censorPad) * rw + isx]) continue;

                    float iVal = YuvFrame.BilinearSample(smoothed, rw, rh, sx, sy);

                    float ix = YuvFrame.BilinearSample(gx, rw, rh, sx, sy);
                    float iy = YuvFrame.BilinearSample(gy, rw, rh, sx, sy);
                    float tVal = templateNorm[tidx];
                    double un = u * invRx;
                    double vn = v * invRy;

                    double r = iVal - (p[8] * tVal + p[9] + p[10] * un + p[11] * vn);
                    double absR = Math.Abs(r);
                    double irlsW = absR <= huberDelta ? 1.0 : huberDelta / absR;
                    double w = maskW * irlsW;

                    j[0] = ix * u * invD;
                    j[1] = ix * v * invD;
                    j[2] = ix * invD;
                    j[3] = iy * u * invD;
                    j[4] = iy * v * invD;
                    j[5] = iy * invD;
                    if (unlockProjective)
                    {
                        double proj = ix * dxLocal * invD + iy * dyLocal * invD;
                        j[6] = -proj * u;
                        j[7] = -proj * v;
                    }
                    else
                    {
                        j[6] = 0.0;
                        j[7] = 0.0;
                    }
                    j[8] = -tVal;
                    j[9] = -1.0;
                    j[10] = -un;
                    j[11] = -vn;

                    for (int a = 0; a < 12; a++)
                    {
                        grad[a] += w * j[a] * r;
                        for (int b = a; b < 12; b++)
                        {
                            Hmat[a, b] += w * j[a] * j[b];
                        }
                    }
                }
            }

            for (int a = 0; a < 12; a++)
            {
                for (int b = 0; b < a; b++) Hmat[a, b] = Hmat[b, a];
            }

            Hmat[0, 0] += 1e-2; Hmat[1, 1] += 1e-2; Hmat[2, 2] += 1e-4;
            Hmat[3, 3] += 1e-2; Hmat[4, 4] += 1e-2; Hmat[5, 5] += 1e-4;
            Hmat[6, 6] += unlockProjective ? 1e2 : 1e9;
            Hmat[7, 7] += unlockProjective ? 1e2 : 1e9;
            Hmat[8, 8] += 1e-3; Hmat[9, 9] += 1e-3;
            Hmat[10, 10] += 1e-2; Hmat[11, 11] += 1e-2;

            for (int a = 0; a < 12; a++) grad[a] = -grad[a];
            if (!LinearSolver.TrySolve(Hmat, grad, dp)) break;

            if (!unlockProjective) { dp[6] = 0.0; dp[7] = 0.0; }
            dp[6] = Math.Clamp(dp[6], -1e-3, 1e-3);
            dp[7] = Math.Clamp(dp[7], -1e-3, 1e-3);

            for (int a = 0; a < 12; a++) p[a] += dp[a];

            double maxStep = Math.Max(Math.Abs(dp[2]), Math.Abs(dp[5]));
            if (maxStep < 1e-3 && Math.Abs(dp[0]) < 1e-4 && Math.Abs(dp[4]) < 1e-4) break;
        }
    }

    private (float Ncc, float Rmse, float InlierFrac) EvaluateAlignment(YuvFrame frame, double[] h)
    {
        int tw = _template.Width;
        int th = _template.Height;
        var iVals = new List<float>(tw * th / 2);
        var tVals = new List<float>(tw * th / 2);

        for (int ty = 0; ty < th; ty++)
        {
            float v = ty - _template.HalfHeight;
            for (int tx = 0; tx < tw; tx++)
            {
                int tidx = ty * tw + tx;
                if (_template.AlignmentSupportMask[tidx] <= 0.0f) continue;

                float u = tx - _template.HalfWidth;
                (float sx, float sy) = WarpPoint(h, u, v);
                if (sx < 1.0f || sx > frame.Width - 2.0f || sy < 1.0f || sy > frame.Height - 2.0f) continue;

                float iv = frame.SampleYBilinear(sx, sy);
                if (sy < 395.0f && iv <= 0.012f) continue;

                iVals.Add(iv);
                tVals.Add(_template.NormalizedY[tidx]);
            }
        }

        if (iVals.Count < 150) return (0.0f, 1.0f, 0.0f);

        double mI = 0, mT = 0;
        for (int i = 0; i < iVals.Count; i++) { mI += iVals[i]; mT += tVals[i]; }
        mI /= iVals.Count;
        mT /= tVals.Count;

        double vI = 0, vT = 0, cov = 0;
        for (int i = 0; i < iVals.Count; i++)
        {
            double di = iVals[i] - mI;
            double dt = tVals[i] - mT;
            vI += di * di;
            vT += dt * dt;
            cov += di * dt;
        }
        double denom = Math.Sqrt(Math.Max(vI * vT, 1e-12));
        float ncc = (float)(cov / denom);

        double scale = cov / Math.Max(vT, 1e-12);
        double offset = mI - scale * mT;
        double sqErr = 0;
        int inliers = 0;
        for (int i = 0; i < iVals.Count; i++)
        {
            double err = Math.Abs((iVals[i] - (scale * tVals[i] + offset)) / Math.Max(Math.Abs(scale), 0.02));
            sqErr += err * err;
            if (err < 0.85) inliers++;
        }

        float rmse = (float)Math.Sqrt(sqErr / iVals.Count);
        float inlierFrac = (float)inliers / iVals.Count;
        return (ncc, rmse, inlierFrac);
    }

    private static bool[] BuildCensorMask(float[] roiY, int rw, int rh, int oy)
    {
        bool[] mask = new bool[rw * rh];
        for (int y = 4; y < rh; y++)
        {
            if (y + oy >= 395) break;
            for (int x = 4; x < rw - 4; x++)
            {
                if (roiY[y * rw + x] <= 0.012f &&
                    roiY[(y - 4) * rw + x] <= 0.012f &&
                    roiY[y * rw + (x - 4)] <= 0.012f &&
                    roiY[y * rw + (x + 4)] <= 0.012f)
                {
                    mask[y * rw + x] = true;
                }
            }
        }
        return mask;
    }

    private static void ComputeGradients(float[] img, int w, int h, out float[] gx, out float[] gy)
    {
        gx = new float[w * h];
        gy = new float[w * h];
        for (int y = 0; y < h; y++)
        {
            int ym = Math.Max(0, y - 1);
            int yp = Math.Min(h - 1, y + 1);
            for (int x = 0; x < w; x++)
            {
                int xm = Math.Max(0, x - 1);
                int xp = Math.Min(w - 1, x + 1);
                gx[y * w + x] = (img[y * w + xp] - img[y * w + xm]) * 0.5f;
                gy[y * w + x] = (img[yp * w + x] - img[ym * w + x]) * 0.5f;
            }
        }
    }
}
