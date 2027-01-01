/* Same fixed-point loopback runs natively and as freestanding ARM code. */
#include "v34_arm.h"
#if __STDC_HOSTED__
#include <stdio.h>
#endif

static v34_arm_symbol_t next(uint32_t *seed)
{
    *seed = *seed*1664525u + 1013904223u;
    v34_arm_symbol_t s = {2*(int)((*seed >> 24)&3)-3, 2*(int)((*seed >> 28)&3)-3};
    return s;
}

static int loop(int delay, int track, int echo)
{
    const uint32_t step = 818089009u;
    v34_arm_tx_t tx;
    v34_arm_link_t rx;
    v34_arm_symbol_t ref[V34_ARM_TRAIN], got;
    uint32_t seed = 1, expected = 1;
    for (int i = 0; i < V34_ARM_TRAIN; ++i) ref[i] = next(&expected);
    v34_arm_tx_init(&tx, step);
    v34_arm_link_init(&rx, -step, 96);
    v34_arm_iq_t zero = {0, 0};
    for (int i = 0; i < delay; ++i)
        if (v34_arm_receive(&rx, zero, ref, track, &got)) return 1;
    int count = 0, errors = 0;
    int64_t early = 0, late = 0;
    v34_arm_iq_t last[3] = {{0, 0}, {0, 0}, {0, 0}};
    for (int i = 0; i < 1024; ++i) {
        v34_arm_iq_t samples[3];
        v34_arm_send(&tx, next(&seed), samples);
        for (int k = 0; k < 3; ++k) {
            /* Unknown quarter-turn and 3/4 gain, plus the integer delay. */
            v34_arm_iq_t y = {-samples[k].im*3/4, samples[k].re*3/4};
            if (echo) {
                v34_arm_iq_t clean = y;
                y.re += last[k].re/6;
                y.im += last[k].im/6;
                last[k] = clean;
            }
            int status = v34_arm_receive(&rx, y, ref, track, &got);
            if (status < 0) return 2;
            if (!status) continue;
            v34_arm_symbol_t want = next(&expected);
            if (got.re != want.re || got.im != want.im) ++errors;
            int64_t a = rx.prev.re - want.re*4096, b = rx.prev.im - want.im*4096;
            if (count < 128) early += a*a + b*b;
            if (count >= 828) late += a*a + b*b;
            ++count;
        }
    }
#if __STDC_HOSTED__
    printf("delay=%d track=%d n=%d errors=%d phase=%d freq=%d slips=%d\n",
           delay, track, count, errors, rx.phase, rx.freq, rx.slips);
    if (echo) printf("echo residual Q24 sums: %lld -> %lld\n", (long long)early, (long long)late);
#endif
    if (count != 1024 - V34_ARM_TRAIN - 36 || errors || rx.slips) return 3;
    if (echo && late*2 >= early) return 7;
    if (track && !(rx.tap_re[0] || rx.tap_im[0])) return 4;
    if (!track && (rx.tap_re[0] || rx.tap_im[0] || rx.freq || rx.phase)) return 5;
    v34_arm_link_init(&rx, 0, 0);
    for (int k = 0; k < 97; ++k)
        if (v34_arm_receive(&rx, zero, ref, track, &got) != (k < 95 ? 0 : -1)) return 6;
    return 0;
}

/* Generate a remote clock offset in the test channel only. Linear
 * interpolation at baseband isolates timing from carrier recovery. */
static int drift(int direction)
{
    v34_arm_tx_t tx;
    v34_arm_link_t rx;
    v34_arm_symbol_t ref[V34_ARM_TRAIN], got;
    uint32_t seed = 1, expected = 1;
    for (int i = 0; i < V34_ARM_TRAIN; ++i) ref[i] = next(&expected);
    v34_arm_tx_init(&tx, 0);
    v34_arm_link_init(&rx, 0, 95);
    int t = 0, count = 0, errors = 0;
    v34_arm_iq_t prev = {0, 0};
    for (int i = 0; i < 5000; ++i) {
        v34_arm_iq_t out[3];
        v34_arm_send(&tx, next(&seed), out);
        for (int k = 0; k < 3; ++k) {
            if (i || k) {
                while (t < 16384) {
                    v34_arm_iq_t y = {prev.re + ((out[k].re-prev.re)*t >> 14),
                                      prev.im + ((out[k].im-prev.im)*t >> 14)};
                    int status = v34_arm_receive(&rx, y, ref, 1, &got);
                    if (status < 0) return 31;
                    if (status) {
                        v34_arm_symbol_t want = next(&expected);
                        if (got.re != want.re || got.im != want.im) ++errors;
                        ++count;
                    }
                    t += 16384 + direction;
                }
                t -= 16384;
            }
            prev = out[k];
        }
    }
#if __STDC_HOSTED__
    printf("drift=%d n=%d errors=%d phase=%d freq=%d slips=%d\n",
           direction, count, errors, rx.phase, rx.freq, rx.slips);
#endif
    return errors || count < 4930 || count > 4933 || rx.slips != -direction ? 32 : 0;
}

int v34_arm_selftest(void)
{
    for (int i = 0; i < 3; ++i) {
        int err = loop(i, i != 1, 0);
        if (err) return 10*i + err;
    }
    if (loop(0, 1, 1)) return 30;
    int err = drift(1);
    return err ? err : drift(-1);
}

#if __STDC_HOSTED__
int main(void) { return v34_arm_selftest(); }
#endif
