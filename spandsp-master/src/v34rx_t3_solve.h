/* Double-precision equaliser normal-equation solver. Keep Gauss-Jordan
 * as the default: forward elimination changes rounding order and needs
 * broader physical interoperability qualification. */
#ifndef V34RX_T3_SOLVE_H
#define V34RX_T3_SOLVE_H
#include <math.h>
#include <stdbool.h>
#ifndef V34_T3_FORWARD_SOLVE
#define V34_T3_FORWARD_SOLVE 0
#endif

/* Solve the small real normal equation used by supervised B1 acquisition. */
static inline bool v34_t3_solve(double *a, double *b, double *x, int n, bool forward)
{
    int i;
    int j;
    int k;

    for (i = 0;  i < n;  i++)
    {
        int pivot = i;
        double best = fabs(a[i*n + i]);

        for (j = i + 1;  j < n;  j++)
        {
            double v = fabs(a[j*n + i]);
            if (v > best)
            {
                best = v;
                pivot = j;
            }
        }
        if (!isfinite(best) || best < 1e-12)
            return false;
        if (pivot != i)
        {
            for (k = i;  k < n;  k++)
            {
                double t = a[i*n + k];
                a[i*n + k] = a[pivot*n + k];
                a[pivot*n + k] = t;
            }
            {
                double t = b[i];
                b[i] = b[pivot];
                b[pivot] = t;
            }
        }
        {
            double d = a[i*n + i];
            for (k = i;  k < n;  k++)
                a[i*n + k] /= d;
            b[i] /= d;
        }
        for (j = forward ? i + 1 : 0;  j < n;  j++)
        {
            const double *restrict from = &a[i*n];
            double *restrict to = &a[j*n];
            double f;
            if (j == i)
                continue;
            f = a[j*n + i];
            if (f == 0.0)
                continue;
            for (k = i;  k < n;  k++)
                to[k] -= f*from[k];
            b[j] -= f*b[i];
        }
    }
    if (forward)
    {
        /* The pivot row is normalized. Solve the upper system in reverse
           order, rather than eliminating every pivot from every prior row.
           This preserves lower-row pivoting but changes rounding order. */
        for (i = n - 1;  i >= 0;  i--)
        {
            double v = b[i];
            for (k = i + 1;  k < n;  k++)
                v -= a[i*n + k]*x[k];
            x[i] = v;
        }
    }
    else
    {
        for (i = 0;  i < n;  i++)
            x[i] = b[i];
    }
    return true;
}
#endif
