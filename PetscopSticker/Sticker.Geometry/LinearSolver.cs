namespace Sticker.Geometry;

/// <summary>
/// Small dense linear solver (Gaussian elimination with partial pivoting) for normal equations.
/// </summary>
public static class LinearSolver
{
    public static bool TrySolve(double[,] a, double[] b, double[] x)
    {
        int n = b.Length;
        var m = (double[,])a.Clone();
        var rhs = (double[])b.Clone();

        for (int col = 0; col < n; col++)
        {
            int pivot = col;
            double maxVal = Math.Abs(m[col, col]);
            for (int row = col + 1; row < n; row++)
            {
                double val = Math.Abs(m[row, col]);
                if (val > maxVal)
                {
                    maxVal = val;
                    pivot = row;
                }
            }

            if (maxVal < 1e-12)
            {
                return false;
            }

            if (pivot != col)
            {
                for (int k = col; k < n; k++)
                {
                    (m[col, k], m[pivot, k]) = (m[pivot, k], m[col, k]);
                }
                (rhs[col], rhs[pivot]) = (rhs[pivot], rhs[col]);
            }

            double diag = m[col, col];
            for (int row = col + 1; row < n; row++)
            {
                double factor = m[row, col] / diag;
                if (factor == 0.0) continue;
                for (int k = col; k < n; k++)
                {
                    m[row, k] -= factor * m[col, k];
                }
                rhs[row] -= factor * rhs[col];
            }
        }

        for (int row = n - 1; row >= 0; row--)
        {
            double sum = rhs[row];
            for (int k = row + 1; k < n; k++)
            {
                sum -= m[row, k] * x[k];
            }
            x[row] = sum / m[row, row];
        }
        return true;
    }
}

