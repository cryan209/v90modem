/* B1 template scan: eight neighbouring candidate input-power sums.
 * Keep the desktop/vectorizable correlation loop alone; ARM9 soft-float
 * benefits from sharing the powers of its overlapping windows. */
#ifndef V34RX_COARSE_POWER_H
#define V34RX_COARSE_POWER_H
#include <float.h>
#include <stdint.h>
#include <string.h>

#ifndef V34_COARSE_CACHED_POWER
#if defined(__arm__) && defined(__SOFTFP__)
#define V34_COARSE_CACHED_POWER 1
#else
#define V34_COARSE_CACHED_POWER 0
#endif
#endif

#define V34_COARSE_POWER_BLOCK 8
#define V34_COARSE_POWER_MAX 256

/* Return 1 for the exactly representable sliding sum, 0 for the original
 * ordered summation. In both cases each power is rounded to binary32
 * before widening, just as in the original double += float expression.
 *
 * A nonnegative finite binary32 value has at most 24 significant bits.
 * If the nonzero powers' exponent spread is at most 20 and the window
 * has <=256 terms, each partial (or complete) sum is a multiple of the
 * lowest value's binary32 quantum, fitting within 24+20+8 = 52 bits.
 * Hence every addition and subtraction is exact in binary64. Outside
 * that bound we retain the original order; do NOT use a general sliding
 * sum (subtracting an old large value can erase a small contribution).
 */
static inline int v34_coarse_input_power(const float *xr, const float *xi,
                                        int symbols, double out[V34_COARSE_POWER_BLOCK])
{
    double power[V34_COARSE_POWER_MAX + V34_COARSE_POWER_BLOCK - 1];
    unsigned lo = 255, hi = 0;
    int valid = 1;
    double total = 0.0;
    int i, j;

    for (j = 0; j < V34_COARSE_POWER_BLOCK; j++)
        out[j] = 0.0;
    if (symbols <= 0)
        return 0;
    if (symbols > V34_COARSE_POWER_MAX || FLT_RADIX != 2 || FLT_MANT_DIG != 24
        || FLT_MAX_EXP != 128 || DBL_MANT_DIG < 53 || sizeof(float) != sizeof(uint32_t))
    {
        for (i = 0; i < symbols; i++)
            for (j = 0; j < V34_COARSE_POWER_BLOCK; j++)
            {
                float a = xr[i+j], b = xi[i+j];
                out[j] += a*a + b*b;
            }
        return 0;
    }
    for (i = 0; i < symbols + V34_COARSE_POWER_BLOCK - 1; i++)
    {
        const float a = xr[i], b = xi[i];
        const float p = a*a + b*b;
        uint32_t raw;
        unsigned e;

        power[i] = (double) p;
        if (i < symbols)
            total += power[i];
        memcpy(&raw, &p, sizeof raw);
        e = (raw >> 23) & 255u;
        if (e == 255u)
            valid = 0;
        if (raw & 0x7fffffffu)
        {
            /* Subnormal powers share the smallest normal's quantum. */
            if (!e) e = 1;
            if (e < lo) lo = e;
            if (e > hi) hi = e;
        }
    }
    out[0] = total;
    if (valid && (hi == 0 || hi - lo <= 20))
    {
        for (j = 1; j < V34_COARSE_POWER_BLOCK; j++)
        {
            total -= power[j-1];
            total += power[j+symbols-1];
            out[j] = total;
        }
        return 1;
    }
    for (i = 0; i < symbols; i++)
        for (j = 1; j < V34_COARSE_POWER_BLOCK; j++)
            out[j] += power[i+j];
    return 0;
}
#endif
