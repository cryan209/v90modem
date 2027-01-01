/* Start at B1 and cross two V.34 §9.6.3 superframe boundaries. Exercise
 * the real pulse filters, not just the mapper/inverse mapper composition. */
#include "v34_payload.h"
#if __STDC_HOSTED__
#include <stdio.h>
#endif

#define FRAMES 256
static unsigned source(unsigned frame, unsigned mask)
{
    if (frame < 16 || frame >= FRAMES) return mask;
    uint32_t x = frame*0x9e3779b9u;
    return (x ^ (x >> 13)) & mask;
}

static unsigned frame_word(unsigned bits, unsigned frame, uint32_t word[3])
{
    unsigned b1 = bits == 79 ? 15 : 16;
    unsigned n = bits == 79 ? 78 + ((frame+1)*6/15 - frame*6/15) : bits;
    uint32_t x = frame*0x9e3779b9u;
    for (unsigned j = 0; j < 3; ++j) {
        unsigned left = n > 32*j ? n-32*j : 0;
        unsigned mask = left >= 32 ? UINT32_MAX : (1u<<left)-1;
        word[j] = frame < b1 || frame >= FRAMES ? mask : (x ^ (x>>13)) & mask;
        x = x*1664525u + 1013904223u;
    }
    return n;
}

static int payload(int bits, int tap, int states)
{
    const uint32_t step = 818089009;
    int damage = (bits == 12 || bits == 24) && states == 16;
    v34_arm_mapper_t mapper, reference;
    v34_arm_decoder_t decoder;
    v34_arm_carrier_fit_t fit;
    fit.count = 0;
    v34_arm_symbol_t b1[8];
    v34_arm_tx_t tx;
    v34_arm_link_t rx;
    v34_arm_symbol_t ref[V34_ARM_TRAIN], symbols[8], hard;
    v34_arm_iq_t pair[2];
    if (!v34_arm_mapper_setup(&mapper, bits, tap, states) ||
        !v34_arm_decoder_setup(&decoder, bits, tap, states)) return 1;
    v34_arm_mapper_setup(&reference, bits, tap, states);
    v34_arm_tx_init(&tx, step+(bits == 79 ? 417566 : 447392)); /* +1 Hz */
    v34_arm_link_init(&rx, -step, 96);
    uint32_t seed = 1;
    for (int i = 0; i < V34_ARM_TRAIN; ++i) {
        seed = seed*1664525u + 1013904223u;
        ref[i].re = 2*(int)((seed >> 24)&3)-3;
        ref[i].im = 2*(int)((seed >> 28)&3)-3;
    }
    unsigned received = 0, count = 0, damaged = 0;
#if __STDC_HOSTED__
    v34_arm_symbol_t history[64];
    int worst = 0, mistakes = 0;
#endif
    for (int i = -V34_ARM_TRAIN; i < 8*(FRAMES+10); ++i) {
        if (i >= 0 && !(i & 7)) {
            uint32_t w[3];
            if (frame_word(bits, i/8, w) != v34_arm_frame_bits(&mapper)) return 6;
            v34_arm_map_frame(&mapper, w, symbols);
        }
#if __STDC_HOSTED__
        if (i >= 0) history[i&63] = symbols[i&7];
#endif
        v34_arm_iq_t samples[3];
        v34_arm_send(&tx, i < 0 ? ref[i+V34_ARM_TRAIN] : symbols[i&7], samples);
        for (int k = 0; k < 3; ++k) {
            int status = v34_arm_receive(&rx, samples[k], ref, 1, &hard);
            if (status < 0) return 2;
            if (!status) continue;
            if (count < 64) {
                const uint32_t ones[3] = {UINT32_MAX, UINT32_MAX, UINT32_MAX};
                if (!(count&7)) v34_arm_map_frame(&reference, ones, b1);
                if (v34_arm_refine(&rx, &fit, b1[count&7]) != (count == 63)) return 7;
            }
            pair[count&1] = rx.corrected;
#if __STDC_HOSTED__
            v34_arm_symbol_t actual = history[count&63];
            int a = rx.corrected.re-actual.re*4096, b = rx.corrected.im-actual.im*4096;
            if (a < 0) a = -a;
            if (b < 0) b = -b;
            if (a > worst) worst = a;
            if (b > worst) worst = b;
            if (actual.re != hard.re || actual.im != hard.im) ++mistakes;
#endif
            /* Force a wrong hard decision at isolated inner points. The
             * low-confidence soft decision must be corrected by the code. */
            if (damage && (count & 63) == 0 && (hard.re == 1 || hard.re == -1)) {
                pair[0].re = -hard.re*256;
                ++damaged;
            }
            if (++count & 1) continue;
            uint32_t word[3], expected[3];
            int n = v34_arm_decode_frame(&decoder, pair, word);
            if (!n) continue;
            int want = frame_word(bits, received, expected);
            if (n != want || word[0] != expected[0] || word[1] != expected[1] || word[2] != expected[2]) {
#if __STDC_HOSTED__
                printf("b=%d states=%d frame=%u n=%d got=%x expected=%x\n",
                       bits, states, received, n, word[0], expected[0]);
                printf("tap=%d worst=%d mistakes=%d timing=%d rate=%d\n", tap, worst, mistakes, rx.phase, rx.carrier_rate);
#endif
                return 3;
            }
            if (++received == FRAMES) {
#if __STDC_HOSTED__
                if (damage) printf("b=%d tap=%d payload=%u bits exact, %u forced hard errors\n",
                                   bits, tap, (FRAMES-16)*bits, damaged);
#endif
                return !damage || damaged >= 8 ? 0 : 4;
            }
        }
    }
    return 5;
}

/* Replace one frame's rings without changing its rotations. Eight ring-3
 * points give rank 65535, outside the 12-bit payload. By the second frame
 * after it all 23 feedback bits must again be correct. */
static int erasure(void)
{
    v34_arm_mapper_t mapper;
    v34_arm_decoder_t decoder;
    v34_arm_mapper_init(&mapper, V34_ARM_9600, V34_ARM_GPC);
    v34_arm_decoder_init(&decoder, V34_ARM_9600, V34_ARM_GPC);
    int n = 0;
    for (int frame = 0; frame < 32; ++frame) {
        v34_arm_symbol_t points[8];
        v34_arm_map(&mapper, source(frame, 0xffffff), points);
        for (int k = 0; k < 8; k += 2) {
            v34_arm_iq_t pair[2];
            for (int j = 0; j < 2; ++j) {
                int x = points[k+j].re, y = points[k+j].im;
                if (frame == 20) {
                    x = (x & 2) ? 3 : -3;
                    y = (y & 2) ? 3 : -3;
                }
                pair[j].re = x*4096;
                pair[j].im = y*4096;
            }
            uint32_t word;
            int status = v34_arm_decode(&decoder, pair, &word);
            if (!status) continue;
            if (status != (n == 20 ? -1 : 24)) return 21;
            if (n != 20 && n != 21 && word != source(n, 0xffffff)) return 22;
            ++n;
        }
    }
    return n == 28 ? 0 : 23;
}

int v34_payload_selftest(void)
{
    int err = erasure();
    if (err) return err;
    err = payload(V34_ARM_4800, V34_ARM_GPC, 16);
    if (err) return err;
    err = payload(V34_ARM_9600, V34_ARM_GPA, 16);
    if (err) return 10+err;
    err = payload(V34_ARM_31200, V34_ARM_GPA, 32);
    if (err) return 30+err;
    err = payload(V34_ARM_33600, V34_ARM_GPC, 64);
    return err ? 40+err : 0;
}

#if __STDC_HOSTED__
int main(void)
{
    int err = v34_payload_selftest();
    if (err) return err;
    int passed = 0;
    for (int states = 16; states <= 64; states *= 2) {
        for (int i = 0; i < 13; ++i) {
            int bits = i == 12 ? 79 : 12+6*i;
            for (int role = 0; role < 2; ++role)
                if (!payload(bits, role ? V34_ARM_GPA : V34_ARM_GPC, states)) ++passed;
        }
    }
    printf("filtered +1 Hz loopbacks: %d/78 passed\n", passed);
    return passed != 78;
}
#endif
