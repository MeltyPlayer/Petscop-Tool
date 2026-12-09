namespace Sticker.Geometry;

/// <summary>
/// Pure C# radix-2 2D FFT for fast normalized cross-correlation template matching.
/// </summary>
public static class Fft2D
{
    public static int NextPow2(int v)
    {
        int p = 1;
        while (p < v) p <<= 1;
        return p;
    }

    public static void Forward2D(float[] real, float[] imag, int width, int height)
    {
        TransformRows(real, imag, width, height, inverse: false);
        TransformCols(real, imag, width, height, inverse: false);
    }

    public static void Inverse2D(float[] real, float[] imag, int width, int height)
    {
        TransformRows(real, imag, width, height, inverse: true);
        TransformCols(real, imag, width, height, inverse: true);
    }

    private static void TransformRows(float[] real, float[] imag, int width, int height, bool inverse)
    {
        var rowR = new float[width];
        var rowI = new float[width];
        for (int y = 0; y < height; y++)
        {
            int off = y * width;
            Array.Copy(real, off, rowR, 0, width);
            Array.Copy(imag, off, rowI, 0, width);
            Fft1D(rowR, rowI, width, inverse);
            Array.Copy(rowR, 0, real, off, width);
            Array.Copy(rowI, 0, imag, off, width);
        }
    }

    private static void TransformCols(float[] real, float[] imag, int width, int height, bool inverse)
    {
        var colR = new float[height];
        var colI = new float[height];
        for (int x = 0; x < width; x++)
        {
            for (int y = 0; y < height; y++)
            {
                colR[y] = real[y * width + x];
                colI[y] = imag[y * width + x];
            }
            Fft1D(colR, colI, height, inverse);
            for (int y = 0; y < height; y++)
            {
                real[y * width + x] = colR[y];
                imag[y * width + x] = colI[y];
            }
        }
    }

    public static void Fft1D(float[] real, float[] imag, int n, bool inverse)
    {
        int j = 0;
        for (int i = 1; i < n; i++)
        {
            int bit = n >> 1;
            while ((j & bit) != 0)
            {
                j ^= bit;
                bit >>= 1;
            }
            j ^= bit;
            if (i < j)
            {
                (real[i], real[j]) = (real[j], real[i]);
                (imag[i], imag[j]) = (imag[j], imag[i]);
            }
        }

        float sign = inverse ? 1.0f : -1.0f;
        for (int len = 2; len <= n; len <<= 1)
        {
            double ang = sign * 2.0 * Math.PI / len;
            float wLenR = (float)Math.Cos(ang);
            float wLenI = (float)Math.Sin(ang);

            for (int i = 0; i < n; i += len)
            {
                float wR = 1.0f;
                float wI = 0.0f;
                int half = len >> 1;
                for (int k = 0; k < half; k++)
                {
                    int idx1 = i + k;
                    int idx2 = idx1 + half;
                    float uR = real[idx1];
                    float uI = imag[idx1];
                    float vR = real[idx2] * wR - imag[idx2] * wI;
                    float vI = real[idx2] * wI + imag[idx2] * wR;

                    real[idx1] = uR + vR;
                    imag[idx1] = uI + vI;
                    real[idx2] = uR - vR;
                    imag[idx2] = uI - vI;

                    float nextWR = wR * wLenR - wI * wLenI;
                    wI = wR * wLenI + wI * wLenR;
                    wR = nextWR;
                }
            }
        }

        if (inverse)
        {
            float invN = 1.0f / n;
            for (int i = 0; i < n; i++)
            {
                real[i] *= invN;
                imag[i] *= invN;
            }
        }
    }
}

