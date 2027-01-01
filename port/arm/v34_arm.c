/* Freestanding ARMv4T/ARMv5TE front end. Keep the shared tables in ROM. */
#define V34_FX_NO_LIBM 1
#include "../v34_fixed.h"
#include "v34_arm.h"
#include "tables.inc"

void v34_arm_init(v34_arm_rx_t *rx, uint32_t step)
{
    rx->step = step;
    rx->phase = rx->pos = 0;
    for (unsigned i = 0; i < V34_ARM_TAPS; ++i)
        rx->history[i].re = rx->history[i].im = 0;
}

void v34_arm_push(v34_arm_rx_t *rx, v34_arm_iq_t input,
                  v34_arm_iq_t *mixed, v34_arm_iq_t *matched)
{
    int32_t c = v34_fx_sin_q30(&v34_arm_wave, rx->phase + 0x40000000u);
    int32_t s = v34_fx_sin_q30(&v34_arm_wave, rx->phase);
    rx->phase += rx->step;
    *mixed = v34_fx_mix(input, c, s);
    rx->history[rx->pos] = *mixed;
    if (++rx->pos == V34_ARM_TAPS)
        rx->pos = 0;
    *matched = v34_fx_fir(v34_arm_rrc, rx->history, rx->pos, V34_ARM_TAPS);
}
