/* Host only: quantize the production V.34 §9 filter and oscillator once. */
#include <stdio.h>
#include "../v34_fixed.h"
#include "../../spandsp-master/src/v34_t3_rrc.h"
#include "v34_arm.h"

int main(void)
{
    v34_fx_nco_t nco;
    float h[V34_ARM_TAPS];
    double norm = 0;
    v34_fx_nco_init(&nco, 0, 1);
    puts("const v34_fx_nco_t v34_arm_wave = { .sine = {");
    for (int i = 0; i <= V34_FX_SIN_SIZE; ++i)
        printf("%d,\n", (int)nco.sine[i]);
    puts("}};\nconst int32_t v34_arm_rrc[V34_ARM_TAPS] = {");
    v34_t3_rrc_coefficients(h, V34_ARM_TAPS);
    for (int i = 0; i < V34_ARM_TAPS; ++i) {
        int32_t q = v34_fx_from_float(h[i], V34_FX_TAP_SHIFT);
        norm += fabs((double)q) / 1073741824.0;
        printf("%d,\n", (int)q);
    }
    puts("};");
    /* Allow 1.42x for rotating full-scale I and Q into one component. */
    return norm * 1.42 * 32768 * (1u << V34_ARM_SHIFT) >= INT32_MAX || ferror(stdout);
}
