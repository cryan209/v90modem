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

/* V.34 §9 symbol interface. Symbols (including training) are signed odd
 * lattice coordinates in [-127,127], NOT Q12. Supply a varied known prefix. */
#define V34_ARM_TRAIN 32
#define V34_ARM_EQ 21
typedef struct { int16_t re, im; } v34_arm_symbol_t;
typedef struct {
    uint32_t phase, step, pos;
    v34_arm_iq_t ring[33]; /* Q12, including fractional precoded points */
} v34_arm_tx_t;

/* Positive carrier step, opposite to the receive increment. One symbol
 * produces exactly three analytic samples in Q12. */
void v34_arm_tx_init(v34_arm_tx_t *tx, uint32_t step);
void v34_arm_send(v34_arm_tx_t *tx, v34_arm_symbol_t symbol, v34_arm_iq_t out[3]);
/* Same pulse shaper for §9.6.2/9.7 output (Q12, axes within ±256). */
void v34_arm_send_q12(v34_arm_tx_t *tx, v34_arm_iq_t symbol, v34_arm_iq_t out[3]);

typedef struct {
    v34_arm_rx_t front;
    v34_arm_iq_t ring[128], taps[V34_ARM_EQ], prev;
    int64_t tap_re[V34_ARM_EQ], tap_im[V34_ARM_EQ];
    int64_t corr_re[3], corr_im[3], power[3], ref_power;
    uint32_t pos, wait, training;
    int32_t phase, freq, hold, slips;
    v34_arm_iq_t first_half[3]; /* prefix correlations, Q8 */
    uint32_t carrier_phase;     /* one turn = 2^32 */
    int32_t carrier_rate;       /* residual turns/symbol in the same units */
    v34_arm_iq_t corrected;     /* current derotated symbol, Q12 */
    v34_arm_symbol_t last_decision;
    int locked, have_prev, last_trusted;
} v34_arm_link_t;

/* first = earliest possible matched-filter peak of the first training symbol
 * (96 for back-to-back send/receive). Searches first..first+2. */
void v34_arm_link_init(v34_arm_link_t *rx, uint32_t step, uint32_t first);
/* Pass one gain-normalized analytic Q12 sample; training must remain valid
 * through acquisition. Returns -1 on failed acquisition (restart required),
 * 0 for no decision, 1 for a new symbol starting after the known prefix.
 * Clear track to freeze adaptation and timing and coast at the last carrier
 * rate. If clear at acquisition, the nominal carrier is assumed exact. */
int v34_arm_receive(v34_arm_link_t *rx, v34_arm_iq_t sample,
                    const v34_arm_symbol_t training[V34_ARM_TRAIN],
                    int track, v34_arm_symbol_t *decision);

/* Optional V.34 §10.1.3.1 carrier refinement. Set count=0 per acquisition.
 * Feed the first 64 known B1 symbols, one per successful receive decision.
 * Returns 1 when the fit is applied, 0 while accumulating, -1 on rejection. */
typedef struct {
    int64_t re[2], im[2];
    int32_t energy[2], moment[2], rate;
    uint32_t phase, count;
} v34_arm_carrier_fit_t;
int v34_arm_refine(v34_arm_link_t *r, v34_arm_carrier_fit_t *fit, v34_arm_symbol_t known);
#endif
