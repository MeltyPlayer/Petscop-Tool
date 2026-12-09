using Sticker.Core;

namespace Sticker.Geometry;

/// <summary>
/// Fits a spatial spotlight illumination ramp I_t(H(u,v)) ~= gain * T(u,v) + gradU * u + gradV * v + bias
/// over the white sticker background ring + border, eliminating player spotlight shading drift.
/// </summary>
public static class PhotometricNormalizer
{
    public static (float Gain, float GradU, float GradV, float Bias) FitSpotlightRamp(
        YuvFrame frame,
        StickerTemplate template,
        double[] homography)
    {
        double[,] ata = new double[4, 4];
        double[] atb = new double[4];
        double[] param = [1.0, 0.0, 0.0, 0.0];

        int tw = template.Width;
        int th = template.Height;
        float invRx = 1.0f / template.OvalRadiusX;
        float invRy = 1.0f / template.OvalRadiusY;

        for (int irls = 0; irls < 3; irls++)
        {
            Array.Clear(ata);
            Array.Clear(atb);
            int count = 0;

            for (int ty = 0; ty < th; ty++)
            {
                float v = ty - template.HalfHeight;
                float vn = v * invRy;
                for (int tx = 0; tx < tw; tx++)
                {
                    int tidx = ty * tw + tx;
                    float wMask = MathF.Max(template.PhotometricBackgroundMask[tidx], template.AlignmentSupportMask[tidx] * 0.5f);
                    if (wMask <= 0.0f) continue;

                    float u = tx - template.HalfWidth;
                    float un = u * invRx;
                    (float sx, float sy) = HomographyTracker.WarpPoint(homography, u, v);
                    if (sx < 1.0f || sx > frame.Width - 2.0f || sy < 1.0f || sy > frame.Height - 2.0f) continue;

                    float obs = frame.SampleYBilinear(sx, sy);
                    if (sy < 395.0f && obs <= 0.012f) continue;

                    float tVal = template.RawY[tidx];
                    double w = wMask;
                    if (irls > 0)
                    {
                        double pred = param[0] * tVal + param[1] * un + param[2] * vn + param[3];
                        double r = Math.Abs(obs - pred);
                        w *= r <= 0.04 ? 1.0 : 0.04 / r;
                    }

                    double[] row = [tVal, un, vn, 1.0];
                    for (int a = 0; a < 4; a++)
                    {
                        atb[a] += w * row[a] * obs;
                        for (int b = a; b < 4; b++) ata[a, b] += w * row[a] * row[b];
                    }
                    count++;
                }
            }

            if (count < 20) break;
            for (int a = 0; a < 4; a++)
            {
                for (int b = 0; b < a; b++) ata[a, b] = ata[b, a];
                ata[a, a] += 1e-4;
            }
            if (!LinearSolver.TrySolve(ata, atb, param)) break;
        }

        float gain = Math.Clamp((float)param[0], 0.25f, 3.5f);
        return (gain, (float)param[1], (float)param[2], (float)param[3]);
    }

    public static float NormalizePixel(AlignedFrame af, float obsY, float uNorm, float vNorm)
    {
        float ramp = af.GradU * uNorm + af.GradV * vNorm + af.Bias;
        return (obsY - ramp) / MathF.Max(af.Gain, 0.25f);
    }
}

