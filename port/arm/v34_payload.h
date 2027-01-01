/* V.34 §§7, 8.2, 9.3-9.6, 10.1.3.1. Expanded shaping, zero precoder,
 * no auxiliary channel or nonlinear projection. One direction per instance. */
#ifndef V34_ARM_PAYLOAD_H
#define V34_ARM_PAYLOAD_H
#include "v34_arm.h"

/* Values are b (maximum bits per eight 2D symbols). 3200 baud except for
 * 33600 bit/s, which requires 24000/7 baud and 78/79-bit switching. */
enum {
    V34_ARM_4800 = 12, V34_ARM_7200 = 18, V34_ARM_9600 = 24,
    V34_ARM_12000 = 30, V34_ARM_14400 = 36, V34_ARM_16800 = 42,
    V34_ARM_19200 = 48, V34_ARM_21600 = 54, V34_ARM_24000 = 60,
    V34_ARM_26400 = 66, V34_ARM_28800 = 72, V34_ARM_31200 = 78,
    V34_ARM_33600 = 79
};
enum { V34_ARM_GPC = 17, V34_ARM_GPA = 4 };
#define V34_ARM_TRACE 16

typedef struct {
    uint32_t reg;
    uint8_t bits, tap, z, state, states, m, q, frame, half, offset;
} v34_arm_mapper_t;

typedef struct {
    v34_arm_mapper_t stream;
    uint32_t metric[64];
    uint16_t path[V34_ARM_TRACE][64];
    uint16_t points[V34_ARM_TRACE][2][8];
    uint16_t index[8], ibits;
    uint8_t pos, fill, count;
} v34_arm_decoder_t;

/* Both ends start at the first B1 mapping frame. Select the same generator
 * (transmitter role) at each end. Init returns zero on invalid configuration.
 * states = 16, 32 or 64. Always initialize again when changing modes. */
int v34_arm_mapper_setup(v34_arm_mapper_t *s, int bits, int tap, int states);
int v34_arm_decoder_setup(v34_arm_decoder_t *s, int bits, int tap, int states);
/* Call before mapping a frame to determine the number of bits to consume. */
unsigned v34_arm_frame_bits(const v34_arm_mapper_t *s);
/* First bit in word[0] bit 0. Supply 16 all-ones frames for B1 (15 for
 * 33600), then payload without reinitializing. Send out[0..7] in order. */
void v34_arm_map_frame(v34_arm_mapper_t *s, const uint32_t word[3], v34_arm_symbol_t out[8]);
/* Pass consecutive pairs of link.corrected (Q12), NOT the hard decisions.
 * Returns 0 until a frame is available, bit count on success or -1 for an
 * out-of-range shell rank (erased frame). The first outputs are B1.
 * Traceback delays the stream 15 pairs; supply idle frames to drain it. */
int v34_arm_decode_frame(v34_arm_decoder_t *s, const v34_arm_iq_t pair[2], uint32_t word[3]);

/* Original single-word API: 16 states and b <= 32 only. */
int v34_arm_mapper_init(v34_arm_mapper_t *s, int bits, int tap);
int v34_arm_decoder_init(v34_arm_decoder_t *s, int bits, int tap);
void v34_arm_map(v34_arm_mapper_t *s, uint32_t word, v34_arm_symbol_t out[8]);
int v34_arm_decode(v34_arm_decoder_t *s, const v34_arm_iq_t pair[2], uint32_t *word);
#endif
