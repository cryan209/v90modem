/* V.34 §9 analytic symbol path, independent of the bearer and frame mapper.
 * The TX polyphase filter uses the same unit-energy pulse as the RX RRC. */
#define V34_FX_NO_LIBM 1
#include "../v34_fixed.h"
#include "v34_arm.h"
extern const v34_fx_nco_t v34_arm_wave;
extern const int32_t v34_arm_rrc[V34_ARM_TAPS];

void v34_arm_tx_init(v34_arm_tx_t *tx, uint32_t step)
{
    tx->step = step;
    tx->phase = tx->pos = 0;
    for (unsigned i = 0; i < 33; ++i)
        tx->ring[i].re = tx->ring[i].im = 0;
}

void v34_arm_send(v34_arm_tx_t *tx, v34_arm_symbol_t symbol, v34_arm_iq_t out[3])
{
    tx->ring[tx->pos] = symbol;
    for (unsigned p = 0; p < 3; ++p) {
        unsigned j = tx->pos;
        int64_t re = 0, im = 0;
        for (unsigned k = p; k < V34_ARM_TAPS; k += 3) {
            re += (int64_t)v34_arm_rrc[k]*tx->ring[j].re;
            im += (int64_t)v34_arm_rrc[k]*tx->ring[j].im;
            j = j ? j-1 : 32;
        }
        v34_arm_iq_t x = {(int32_t)((re + 131072) >> 18), (int32_t)((im + 131072) >> 18)};
        int32_t c = v34_fx_sin_q30(&v34_arm_wave, tx->phase + 0x40000000u);
        int32_t s = v34_fx_sin_q30(&v34_arm_wave, tx->phase);
        out[p] = v34_fx_mix(x, c, s);
        tx->phase += tx->step;
    }
    if (++tx->pos == 33) tx->pos = 0;
}

void v34_arm_link_init(v34_arm_link_t *r, uint32_t step, uint32_t first)
{
    v34_arm_init(&r->front, step);
    r->pos = r->training = 0;
    r->wait = first;
    r->locked = r->have_prev = 0;
    r->phase = r->freq = r->hold = r->slips = 0;
    r->ref_power = 0;
    for (int i = 0; i < 3; ++i)
        r->corr_re[i] = r->corr_im[i] = r->power[i] = 0;
    for (int i = 0; i < V34_ARM_EQ; ++i) {
        r->taps[i].re = r->taps[i].im = 0;
        r->tap_re[i] = r->tap_im[i] = 0;
    }
    /* Acquisition always fills the entire interpolation ring before use. */
}

/* Fractional division without a runtime divide helper. Denominators here
 * are positive and below 2^60. Clamp the normalized result to [-1,1]. */
static int32_t fraction(int64_t n, int64_t d, unsigned bits)
{
    int neg = n < 0;
    if (neg) n = -n;
    int32_t q = 0;
    if (n >= d) q = 1 << bits;
    else while (bits--) {
        n *= 2;
        q *= 2;
        if (n >= d) { n -= d; ++q; }
    }
    return neg ? -q : q;
}

/* Three matched-filter phases. Fit a single complex gain by least squares;
 * reject silence or a weak normalized correlation rather than slicing noise.
 * Q8 received components, integer reference coordinates bounded by 127. */
static int acquire(v34_arm_link_t *r, v34_arm_iq_t x, const v34_arm_symbol_t *ref)
{
    unsigned i = r->training / 3, p = r->training - 3*i;
    int a = ref[i].re, b = ref[i].im;
    if (a < -127 || a > 127 || b < -127 || b > 127) return -1;
    int64_t u = x.re >> 4, v = x.im >> 4;
    r->corr_re[p] += a*u + b*v;
    r->corr_im[p] += b*u - a*v;
    r->power[p] += u*u + v*v;
    if (!p) r->ref_power += a*a + b*b;
    if (++r->training < 3*V34_ARM_TRAIN) return 0;
    int best = -1, score = 0;
    for (int j = 0; j < 3; ++j) {
        int64_t re = r->corr_re[j], im = r->corr_im[j];
        if (!r->power[j] || !r->ref_power) continue;
        int q = fraction(re*re + im*im, r->power[j]*r->ref_power, 16);
        if (q > score) { best = j; score = q; }
    }
    if (score < 3*16384) return -1;
    int64_t d = r->power[best];
    int64_t re = r->corr_re[best]*128, im = r->corr_im[best]*128;
    if (re >= d || re <= -d || im >= d || im <= -d) return -1;
    /* 256 converts Q8 to unity; double the half-ratio after division. */
    int k = V34_ARM_EQ/2;
    r->taps[k].re = fraction(re, d, 30)*2;
    r->taps[k].im = fraction(im, d, 30)*2;
    r->tap_re[k] = (int64_t)r->taps[k].re*65536;
    r->tap_im[k] = (int64_t)r->taps[k].im*65536;
    r->wait = 12 + best;
    return 1;
}

static int32_t limit(int32_t x, int32_t bound)
{
    return x < -bound ? -bound : x > bound ? bound : x;
}

/* Sample a 21-tap window with two samples of lookahead. phase is Q28;
 * tap 10 sees the symbol instant, 12 samples behind the newest input. */
static v34_arm_iq_t equalize(v34_arm_link_t *r, int32_t phase, v34_arm_iq_t *x)
{
    unsigned start = r->pos - 2 + (phase >> 28);
    int32_t f = (phase >> 12) & 65535;
    for (int i = 0; i < V34_ARM_EQ; ++i) {
        v34_arm_iq_t a = r->ring[(start-i)&31], b = r->ring[(start-i+1)&31];
        x[i].re = a.re + (int32_t)(((int64_t)(b.re-a.re)*f) >> 16);
        x[i].im = a.im + (int32_t)(((int64_t)(b.im-a.im)*f) >> 16);
    }
    return v34_fx_fse(r->taps, x, V34_ARM_EQ);
}

/* Gardner on the equalizer output, not the acquisition eye. Q28 gains and
 * hold follow spandsp-master/src/v34_gardner.h (V.90 §9.4.2.5 actuator). */
static int timing(v34_arm_link_t *r, v34_arm_iq_t y, v34_arm_iq_t mid)
{
    v34_arm_iq_t z = r->prev;
    int64_t power = (int64_t)y.re*y.re + (int64_t)y.im*y.im
                  + (int64_t)z.re*z.re + (int64_t)z.im*z.im + 17;
    int64_t e = (int64_t)(z.re-y.re)*mid.re + (int64_t)(z.im-y.im)*mid.im;
    int32_t err = fraction(e, power, 20);
    r->freq = limit(r->freq + (int32_t)(((int64_t)err*1342 + 524288) >> 20), 536871);
    r->phase = limit(r->phase + r->freq + (int32_t)(((int64_t)err*1342177) >> 20), 3 << 27);
    int dir = (r->phase >= (1<<27)) - (r->phase <= -(1<<27));
    if (!dir || dir*r->hold < 0) r->hold = 0;
    r->hold += dir;
    if (dir*r->hold < 200) return 0;
    r->phase -= dir*(1<<28);
    r->hold = 0;
    r->slips += dir;
    return dir;
}

/* NLMS with energy rounded up to a power of two: one normalization per
 * symbol, no per-tap divisions. Q46 state retains sub-Q30 corrections. */
static int32_t update(int64_t *acc, int64_t gradient, int shift)
{
    const int64_t bound = (INT64_C(1)<<47)-1;
    *acc += shift >= 0 ? gradient*(INT64_C(1)<<shift) : gradient >> -shift;
    if (*acc > bound) *acc = bound;
    if (*acc < -bound) *acc = -bound;
    return (int32_t)(*acc >> 16);
}

static void adapt(v34_arm_link_t *r, const v34_arm_iq_t *x, int32_t a, int32_t b)
{
    int64_t energy = 0;
    for (int i = 0; i < V34_ARM_EQ; ++i)
        energy += (int64_t)x[i].re*x[i].re + (int64_t)x[i].im*x[i].im;
    if (energy < (1<<24)) return;
    int shift = 46-6-24; /* step 1/64, minimum energy one Q12 unit squared */
    while (energy > (1<<24)) { energy = (energy+1)>>1; --shift; }
    for (int i = 0; i < V34_ARM_EQ; ++i) {
        int64_t u = x[i].re, v = x[i].im;
        r->taps[i].re = update(&r->tap_re[i], a*u+b*v, shift);
        r->taps[i].im = update(&r->tap_im[i], b*u-a*v, shift);
    }
}

int v34_arm_receive(v34_arm_link_t *r, v34_arm_iq_t sample,
                    const v34_arm_symbol_t training[V34_ARM_TRAIN],
                    int track, v34_arm_symbol_t *decision)
{
    v34_arm_iq_t mixed, x[V34_ARM_EQ], y;
    if (r->locked < 0) return -1;
    v34_arm_push(&r->front, sample, &mixed, &y);
    r->pos = (r->pos+1)&31;
    /* Bound every ring component to 256 lattice units for wide products. */
    y.re = limit(y.re, 1<<20);
    y.im = limit(y.im, 1<<20);
    r->ring[r->pos] = y;
    if (r->wait) { --r->wait; return 0; }
    if (!r->locked) {
        r->locked = acquire(r, y, training);
        return r->locked < 0 ? -1 : 0;
    }
    r->wait = 2;
    if (track && r->have_prev) {
        v34_arm_iq_t mid = equalize(r, r->phase - (3<<27), x);
        y = equalize(r, r->phase, x);
        r->wait += timing(r, y, mid);
    } else y = equalize(r, r->phase, x);
    r->prev = y;
    r->have_prev = 1;
    decision->re = limit((y.re >> 13)*2 + 1, 127);
    decision->im = limit((y.im >> 13)*2 + 1, 127);
    int a = decision->re*4096-y.re, b = decision->im*4096-y.im;
    if (track && (int64_t)a*a + (int64_t)b*b < 3355443) /* 0.20 in Q24 */
        adapt(r, x, a, b);
    return 1;
}
