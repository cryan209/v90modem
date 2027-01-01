/* Compare all eight candidate energy sums against the original loop.
 * Benchmark optionally the complete coarse correlation using both forms.
 * QEMU wall time is not the target's cycle count. */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include "../spandsp-master/src/v34rx_coarse_power.h"

static uint32_t rng = 381;
static uint32_t next(void) { rng = rng*1664525u + 1013904223u; return rng; }
static void old_power(const float *x, const float *y, int n, double out[8])
{
    for (int j = 0; j < 8; j++) out[j] = 0.0;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < 8; j++)
            out[j] += x[i+j]*x[i+j] + y[i+j]*y[i+j];
}
static inline __attribute__((always_inline)) void score_impl(const float *x, const float *y, const float *yr, const float *yi,
                  int n, float out[8][2], int cache)
{
    double re[2][8] = {{0}}, im[2][8] = {{0}}, p[8] = {0};
    double target = 0;
    if (cache) (void) v34_coarse_input_power(x, y, n, p);
    for (int i = 0; i < n; i++)
    {
        const float a = yr[i], b = yi[i];
        target += a*a+b*b;
        for (int j = 0; j < 8; j++)
        {
            float c = x[i+j], d = y[i+j];
            re[0][j] += a*c+b*d;
            im[0][j] += b*c-a*d;
            re[1][j] += a*c-b*d;
            im[1][j] += b*c+a*d;
            if (!cache) p[j] += c*c+d*d;
        }
    }
    for (int j = 0; j < 8; j++)
        for (int c = 0; c < 2; c++)
            out[j][c] = (p[j] < 1e-12 || target < 1e-12) ? 0.0f :
                (float) ((re[c][j]*re[c][j]+im[c][j]*im[c][j])/(p[j]*target));
}
static void score(const float *x,const float *y,const float *yr,const float *yi,
                  int n,float out[8][2],int cache)
{
    if (cache) score_impl(x,y,yr,yi,n,out,1);
    else score_impl(x,y,yr,yi,n,out,0);
}
static float scaled(int shift)
{
    int32_t v = (int32_t) (next() >> 16) - 32768;
    return ldexpf((float) v, shift);
}
int main(int argc, char **argv)
{
    float x[264], y[264], yr[256], yi[256];
    int exact = 0, fallback = 0;
    if (argc > 1)
    {
        int cache = atoi(argv[1]);
        uint32_t checksum = 0;
        struct timespec a,b;
        for (int i = 0; i < 135; i++)
        {
            x[i] = scaled(-5);
            y[i] = scaled(-5);
            if (i < 128) { yr[i] = (float) ((next() & 63u)*2+1); yi[i] = -yr[i]; }
        }
        clock_gettime(CLOCK_MONOTONIC,&a);
        for (int i = 0; i < 2000; i++)
        {
            float out[8][2];
            uint32_t bits;
            x[i%135] = scaled(-5);
            score(x,y,yr,yi,128,out,cache);
            for (int j = 0; j < 16; j++)
            {
                memcpy(&bits, &out[j/2][j%2], sizeof bits);
                checksum = checksum*33u ^ bits;
            }
        }
        clock_gettime(CLOCK_MONOTONIC,&b);
        printf("cache %d checksum %08x time %.6f\n",cache,checksum,
               b.tv_sec-a.tv_sec+1e-9*(b.tv_nsec-a.tv_nsec));
        return 0;
    }
    for (int n = 1; n <= 256; n++)
        for (int mode = 0; mode < 4; mode++)
            for (int repeat = 0; repeat < 3; repeat++)
            {
                double a[8], b[8];
                for (int i = 0; i < n+7; i++)
                {
                    int sh = mode == 0 ? -5 : mode == 1 ? (int)(next()%50)-40 : -90;
                    x[i] = mode == 3 ? 0 : scaled(sh);
                    y[i] = mode == 3 ? -0.0f : scaled(sh);
                    if (i < n) { yr[i] = scaled(-10); yi[i] = scaled(-10); }
                }
                old_power(x,y,n,a);
                if (v34_coarse_input_power(x,y,n,b)) exact++; else fallback++;
                if (memcmp(a,b,sizeof a) != 0)
                {
                    fprintf(stderr,"power mismatch n=%d mode=%d\n",n,mode);
                    return 1;
                }
                float old[8][2], new[8][2];
                score(x,y,yr,yi,n,old,0);
                score(x,y,yr,yi,n,new,1);
                if (memcmp(old,new,sizeof old) != 0)
                {
                    fprintf(stderr,"score mismatch n=%d mode=%d\n",n,mode);
                    return 1;
                }
            }
    printf("%d blocks bit-exact (16 scores each), %d exact sliding, %d ordered fallback\n",
           exact+fallback,exact,fallback);
    return !exact || !fallback;
}
