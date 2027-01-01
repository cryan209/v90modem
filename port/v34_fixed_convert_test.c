/* Exact finite binary32 conversion tests, and an optional CPU-side microbench.
 * Benchmark timing under QEMU is host execution time, not ARM hardware cycles.
 * Build -DV34_FX_INTEGER_CONVERT=1 to exercise the new path on native hosts;
 * build -DV34_FX_INTEGER_CONVERT=0 as the timing control. */
#include "v34_fixed.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static uint32_t state = 381;
static uint32_t next(void)
{
    state = state*1664525u + 1013904223u;
    return state;
}
static uint32_t bits(float x)
{
    uint32_t b;
    memcpy(&b, &x, sizeof b);
    return b;
}
static float from_bits(uint32_t b)
{
    float x;
    memcpy(&x, &b, sizeof x);
    return x;
}
static int32_t ref_from(float v, int shift)
{
    double s = (double) v*(double) (1u << shift);
    if (s > 2147483647.0) return INT32_MAX;
    if (s < -2147483648.0) return INT32_MIN;
    return (int32_t) (s < 0 ? s - 0.5 : s + 0.5);
}
static float ref_to(int32_t v, int shift)
{
    return (float) v/(float) (1u << shift);
}
static void check_from(uint32_t b, int shift)
{
    float x = from_bits(b);
    int32_t got = v34_fx_from_float(x, shift), expected = ref_from(x, shift);
    if (got != expected)
    {
        fprintf(stderr, "from: %08x Q%d -> %d != %d\n", b, shift, got, expected);
        exit(1);
    }
}
static void check_to(int32_t x, int shift)
{
    uint32_t got = bits(v34_fx_to_float(x, shift)), expected = bits(ref_to(x, shift));
    if (got != expected)
    {
        fprintf(stderr, "to: %d Q%d -> %08x != %08x\n", x, shift, got, expected);
        exit(1);
    }
}
int main(int argc, char **argv)
{
    unsigned total = 0;
    (void) argv;
    if (argc > 1)
    {
        struct timespec start, end;
        uint32_t crc = 0;
        clock_gettime(CLOCK_MONOTONIC, &start);
        for (int i = 0; i < 2000000; i++)
        {
            int shift = 6 + (i % 21);
            /* Typical sample magnitudes, mixed signs and Q point. */
            float x = from_bits((next() & 0x807fffffu) | ((uint32_t) (116 + i % 22) << 23));
            int32_t q = v34_fx_from_float(x, shift);
            crc = crc*33u ^ (uint32_t) q ^ bits(v34_fx_to_float(q, shift));
        }
        clock_gettime(CLOCK_MONOTONIC, &end);
        printf("checksum %08x time %.6f\n", crc,
               end.tv_sec - start.tv_sec + 1e-9*(end.tv_nsec - start.tv_nsec));
        return 0;
    }

    for (int shift = 0; shift <= 30; shift++)
    {
        /* All exponents, both signs, both ends of the fraction field,
           including signed zero, subnormals, exact ties and infinities. */
        const uint32_t mant[] = {0, 1, 2, 0x3ffffe, 0x3fffff, 0x400000,
                                  0x400001, 0x7ffffd, 0x7ffffe, 0x7fffff};
        for (unsigned e = 0; e < 256; e++)
            for (unsigned sign = 0; sign < 2; sign++)
                for (unsigned m = 0; m < sizeof(mant)/sizeof(mant[0]); m++)
                {
                    if (e == 255 && mant[m]) continue;
                    check_from(sign << 31 | e << 23 | mant[m], shift);
                    ++total;
                }
        for (unsigned i = 0; i < 100000; i++)
        {
            uint32_t b = next();
            if ((b & 0x7f800000u) != 0x7f800000u)
            {
                check_from(b, shift);
                ++total;
            }
            check_to((int32_t) next(), shift);
            ++total;
        }
        for (unsigned k = 0; k < 32; k++)
            for (int d = -260; d <= 260; d++)
            {
                uint32_t m = (1u << k) + (uint32_t) d;
                check_to((int32_t) m, shift);
                check_to((int32_t) (0u - m), shift);
                total += 2;
            }
        check_to(0, shift);
        check_to(INT32_MIN, shift);
        check_to(INT32_MAX, shift);
        total += 3;
    }
    printf("%u finite/inf conversion cases bit-exact (integer path=%d)\n",
           total, V34_FX_BINARY32_CONVERT);
    return 0;
}
