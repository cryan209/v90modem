/* Bare-metal V.34 §9 T/3 carrier removal and receive pulse shaping. */
#ifndef V34_ARM_H
#define V34_ARM_H
#include "../v34_iq.h"
#define V34_ARM_TAPS 97
#define V34_ARM_SHIFT 12

typedef v34_fx_complex_t v34_arm_iq_t;
typedef struct {
    uint32_t phase, step;
    unsigned pos;
    v34_arm_iq_t history[V34_ARM_TAPS];
} v34_arm_rx_t;

/* Call once per acquisition. step = round(-fc / (3 * baud) * 2^32) mod 2^32. */
void v34_arm_init(v34_arm_rx_t *rx, uint32_t step);
/* One analytic T/3 input in Q12 (each component in [-32768,32768)).
 * Both outputs are Q12: pre-RRC for the FSE, matched for timing. */
void v34_arm_push(v34_arm_rx_t *rx, v34_arm_iq_t input,
                  v34_arm_iq_t *mixed, v34_arm_iq_t *matched);
#endif
