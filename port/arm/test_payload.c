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

static int payload(int bits, int tap)
{
    const uint32_t step = 818089009;
    unsigned mask = (1u << bits)-1;
    v34_arm_mapper_t mapper;
    v34_arm_decoder_t decoder;
    v34_arm_tx_t tx;
    v34_arm_link_t rx;
    v34_arm_symbol_t ref[V34_ARM_TRAIN], symbols[8], hard;
    v34_arm_iq_t pair[2];
    if (!v34_arm_mapper_init(&mapper, bits, tap) || !v34_arm_decoder_init(&decoder, bits, tap)) return 1;
    v34_arm_tx_init(&tx, step+447392); /* +1 Hz residual at 9600 samples/s */
    v34_arm_link_init(&rx, -step, 96);
    uint32_t seed = 1;
    for (int i = 0; i < V34_ARM_TRAIN; ++i) {
        seed = seed*1664525u + 1013904223u;
        ref[i].re = 2*(int)((seed >> 24)&3)-3;
        ref[i].im = 2*(int)((seed >> 28)&3)-3;
    }
    unsigned received = 0, count = 0, damaged = 0;
    for (int i = -V34_ARM_TRAIN; i < 8*(FRAMES+10); ++i) {
        if (i >= 0 && !(i & 7)) v34_arm_map(&mapper, source(i/8, mask), symbols);
        v34_arm_iq_t samples[3];
        v34_arm_send(&tx, i < 0 ? ref[i+V34_ARM_TRAIN] : symbols[i&7], samples);
        for (int k = 0; k < 3; ++k) {
            int status = v34_arm_receive(&rx, samples[k], ref, 1, &hard);
            if (status < 0) return 2;
            if (!status) continue;
            pair[count&1] = rx.corrected;
            /* Force a wrong hard decision at isolated inner points. The
             * low-confidence soft decision must be corrected by the code. */
            if ((count & 63) == 0 && (hard.re == 1 || hard.re == -1)) {
                pair[0].re = -hard.re*256;
                ++damaged;
            }
            if (++count & 1) continue;
            uint32_t word;
            int n = v34_arm_decode(&decoder, pair, &word);
            if (!n) continue;
            if (n != bits || word != source(received, mask)) {
#if __STDC_HOSTED__
                printf("b=%d frame=%u n=%d got=%x expected=%x\n", bits, received, n, word, source(received, mask));
#endif
                return 3;
            }
            if (++received == FRAMES) {
#if __STDC_HOSTED__
                printf("b=%d tap=%d payload=%u bits exact, %u forced hard errors\n",
                       bits, tap, (FRAMES-16)*bits, damaged);
#endif
                return damaged >= 8 ? 0 : 4;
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
    err = payload(V34_ARM_4800, V34_ARM_GPC);
    if (err) return err;
    err = payload(V34_ARM_9600, V34_ARM_GPA);
    return err ? 10+err : 0;
}

#if __STDC_HOSTED__
int main(void)
{
    int err = v34_payload_selftest();
    if (!err) err = payload(V34_ARM_4800, V34_ARM_GPA);
    if (!err) err = payload(V34_ARM_9600, V34_ARM_GPC);
    return err;
}
#endif
