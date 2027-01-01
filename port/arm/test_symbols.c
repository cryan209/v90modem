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

static int loop(int delay, int track, int echo, int offset, uint32_t initial)
{
    const uint32_t step = 818089009u;
    v34_arm_tx_t tx;
    v34_arm_link_t rx;
    v34_arm_symbol_t ref[V34_ARM_TRAIN], got;
    uint32_t seed = initial, expected = initial;
    for (int i = 0; i < V34_ARM_TRAIN; ++i) ref[i] = next(&expected);
    v34_arm_tx_init(&tx, step + (uint32_t)offset);
    v34_arm_link_init(&rx, -step, 96);
    v34_arm_iq_t zero = {0, 0};
    for (int i = 0; i < delay; ++i)
        if (v34_arm_receive(&rx, zero, ref, track, &got)) return 1;
    int count = 0, errors = 0;
    int64_t early = 0, late = 0;
    v34_arm_iq_t last[3] = {{0, 0}, {0, 0}, {0, 0}};
    int length = offset ? 3072 : 1024;
    for (int i = 0; i < length; ++i) {
        /* After the prefix estimate, step the carrier another 0.4 Hz.
         * At symbol 2048 coast for 32 symbols without decision feedback. */
        if (offset && i == 512) {
            offset += offset > 0 ? 178957 : -178957;
            tx.step = step + (uint32_t)offset;
        }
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
            int coast = i >= 2048 && i < 2080;
            uint32_t phase = rx.carrier_phase;
            int32_t rate = rx.carrier_rate;
            int status = v34_arm_receive(&rx, y, ref, track && !coast, &got);
            if (coast && (rate != rx.carrier_rate ||
                          rx.carrier_phase != phase + (status == 1 ? (uint32_t)rate : 0))) return 8;
            if (status < 0) return 2;
            if (!status) continue;
            v34_arm_symbol_t want = next(&expected);
            if (got.re != want.re || got.im != want.im) ++errors;
            int64_t a = rx.corrected.re - want.re*4096, b = rx.corrected.im - want.im*4096;
            if (count < 128) early += a*a + b*b;
            if (count >= length - V34_ARM_TRAIN - 36 - 128) late += a*a + b*b;
            ++count;
        }
    }
#if __STDC_HOSTED__
    if (initial == 1 || errors) {
        printf("delay=%d track=%d n=%d errors=%d phase=%d freq=%d slips=%d\n",
               delay, track, count, errors, rx.phase, rx.freq, rx.slips);
        if (offset) printf("carrier Q32/symbol: expected %d, measured %d\n", 3*offset, rx.carrier_rate);
        if (echo) printf("echo residual Q24 sums: %lld -> %lld\n", (long long)early, (long long)late);
    }
#endif
    if (count != length - V34_ARM_TRAIN - 36 || errors || rx.slips) return 3;
    if (offset && (rx.carrier_rate - 3*offset > 134218 || 3*offset - rx.carrier_rate > 134218)) return 9;
    if (echo && late*2 >= early) return 7;
    if (track && !(rx.tap_re[0] || rx.tap_im[0])) return 4;
    if (!track && (rx.tap_re[0] || rx.tap_im[0] || rx.freq || rx.phase)) return 5;
    v34_arm_link_init(&rx, 0, 0);
    if (rx.carrier_rate || rx.carrier_phase) return 10;
    for (int k = 0; k < 97; ++k)
        if (v34_arm_receive(&rx, zero, ref, track, &got) != (k < 95 ? 0 : -1)) return 6;
    return 0;
}

/* Generate a remote clock offset in the test channel only. Linear
 * interpolation near baseband keeps the added carrier error controlled. */
static int drift(int direction)
{
    v34_arm_tx_t tx;
    v34_arm_link_t rx;
    v34_arm_symbol_t ref[V34_ARM_TRAIN], got;
    uint32_t seed = 1, expected = 1;
    for (int i = 0; i < V34_ARM_TRAIN; ++i) ref[i] = next(&expected);
    /* A residual ±1 Hz at 9600 samples/s combined with the timing error. */
    v34_arm_tx_init(&tx, (uint32_t)(direction*447392));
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
        int err = loop(i, i != 1, 0, 0, 1);
        if (err) return 10*i + err;
    }
    if (loop(0, 1, 1, 0, 1)) return 30;
    for (int sign = -1; sign <= 1; sign += 2) {
        int rc = loop(1, 1, 1, sign*3579139, 1); /* ±8 Hz at 9600 samples/s */
        if (rc) return 40+rc;
    }
    /* Seed 57 lost 2630/3004 decisions without the supervised lag tap. */
    if (loop(0, 1, 1, 3579139, 57)) return 51;
    int err = drift(1);
    return err ? err : drift(-1);
}

#if __STDC_HOSTED__
int main(void)
{
    int err = v34_arm_selftest();
    if (err) return err;
    unsigned failures = 0;
    for (unsigned i = 2; i <= 65; ++i) {
        int sign = (i & 1) ? 1 : -1;
        err = loop(i%3, 1, 1, sign*3579139, i);
        if (err) {
            printf("seed=%u failed: %d\n", i, err);
            ++failures;
        }
    }
    printf("native carrier/echo sweep: %u/64 passed\n", 64-failures);
    return failures != 0;
}
#endif
