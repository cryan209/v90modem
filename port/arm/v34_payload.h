/* V.34 §§7, 9.3-9.6, 10.1.3.1. 3200 baud, 16 states, zero precoder,
 * no auxiliary channel or nonlinear projection. One direction per instance. */
#ifndef V34_ARM_PAYLOAD_H
#define V34_ARM_PAYLOAD_H
#include "v34_arm.h"

/* Values are b (bits per eight 2D symbols). 9600 uses expanded shaping. */
enum { V34_ARM_4800 = 12, V34_ARM_9600 = 24 };
enum { V34_ARM_GPC = 17, V34_ARM_GPA = 4 };
#define V34_ARM_TRACE 16

typedef struct {
    uint32_t reg;
    uint16_t pair;
    uint8_t bits, tap, z, state;
} v34_arm_mapper_t;

typedef struct {
    v34_arm_mapper_t stream;
    uint32_t metric[16];
    uint8_t path[V34_ARM_TRACE][16];
    uint16_t rings[V34_ARM_TRACE];
    uint8_t pos, fill, count, ring[8];
    uint16_t ibits;
} v34_arm_decoder_t;

/* Both ends start at the first B1 mapping frame. Select the same generator
 * (transmitter role) at each end. Init returns zero on invalid configuration. */
int v34_arm_mapper_init(v34_arm_mapper_t *s, int bits, int tap);
int v34_arm_decoder_init(v34_arm_decoder_t *s, int bits, int tap);
/* Unpacked frame word, first bit in bit 0. Supply 16 all-ones frames for
 * B1, then payload without reinitializing. Send out[0..7] in order. */
void v34_arm_map(v34_arm_mapper_t *s, uint32_t word, v34_arm_symbol_t out[8]);
/* Pass consecutive pairs of link.corrected (Q12), NOT the hard decisions.
 * Returns 0 until a frame is available, 12/24 on success or -1 for an
 * out-of-range shell rank (erased frame). The first 16 outputs are B1.
 * Traceback delays the stream 15 pairs; supply idle frames to drain it. */
int v34_arm_decode(v34_arm_decoder_t *s, const v34_arm_iq_t pair[2], uint32_t *word);
#endif
