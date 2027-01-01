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
    v34_arm_iq_t x = {symbol.re*4096, symbol.im*4096};
    v34_arm_send_q12(tx, x, out);
}

void v34_arm_send_q12(v34_arm_tx_t *tx, v34_arm_iq_t symbol, v34_arm_iq_t out[3])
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
        v34_arm_iq_t x = {(int32_t)((re + (1<<29)) >> 30), (int32_t)((im + (1<<29)) >> 30)};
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
    r->locked = r->have_prev = r->last_trusted = 0;
    r->phase = r->freq = r->hold = r->slips = 0;
    r->carrier_phase = r->carrier_rate = 0;
    r->corrected.re = r->corrected.im = 0;
    r->ref_power = 0;
    for (int i = 0; i < 3; ++i)
        r->corr_re[i] = r->corr_im[i] = r->power[i] = 0;
    for (int i = 0; i < V34_ARM_EQ; ++i) {
        r->taps[i].re = r->taps[i].im = 0;
        r->tap_re[i] = r->tap_im[i] = 0;
    }
    /* Acquisition fills all 96 samples needed by the fit before use. */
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

/* Q32 turns corresponding to v34_carrier.h's 0.1 rad/symbol safety limit. */
#define RATE_LIMIT 68356528

/* Signed Q32 turns in the right half plane (x > 0). */
static int32_t angle_q32(int64_t x, int64_t y)
{
    /* CORDIC vectoring angles: round(atan(2^-k) * 2^32 / (2*pi)). */
    static const int32_t angle[] = {
        536870912, 316933406, 167458907, 85004756, 42667331, 21354465,
        10679838, 5340245, 2670163, 1335087, 667544, 333772, 166886,
        83443, 41722, 20861, 10430, 5215, 2608, 1304
    };
    int32_t turn = 0;
    for (unsigned k = 0; k < sizeof angle/sizeof angle[0]; ++k) {
        int64_t old = x;
        if (y > 0) {
            x += y >> k;
            y -= old >> k;
            turn += angle[k];
        } else {
            x -= y >> k;
            y += old >> k;
            turn -= angle[k];
        }
    }
    return turn;
}

/* V.34 §10.1.3.1. Measure phase against the known B1 lattice using a
 * free-running copy of the initial carrier. Using corrected instead would
 * include the decision loop's adjustments in the observed frequency. */
int v34_arm_refine(v34_arm_link_t *r, v34_arm_carrier_fit_t *f, v34_arm_symbol_t known)
{
    if (r->locked != 1 || !r->have_prev || f->count >= 64 ||
        known.re < -127 || known.re > 127 || known.im < -127 || known.im > 127) return -1;
    unsigned i = f->count++, j = i >> 5;
    if (!i) {
        f->re[0] = f->re[1] = f->im[0] = f->im[1] = 0;
        f->energy[0] = f->energy[1] = f->moment[0] = f->moment[1] = 0;
        f->rate = r->carrier_rate;
        f->phase = r->carrier_phase - (uint32_t)f->rate;
    }
    v34_arm_iq_t z = v34_fx_mix(r->prev, v34_fx_sin_q30(&v34_arm_wave, f->phase+0x40000000u),
                               -v34_fx_sin_q30(&v34_arm_wave, f->phase));
    f->phase += (uint32_t)f->rate;
    int a = known.re, b = known.im, power = a*a+b*b;
    f->energy[j] += power;
    f->moment[j] += power*(int)i;
    f->re[j] += (int64_t)z.re*a + (int64_t)z.im*b;
    f->im[j] += (int64_t)z.im*a - (int64_t)z.re*b;
    if (f->count < 64) return 0;
    int32_t phase[2], time[2];
    for (int k = 0; k < 2; ++k) {
        /* Reject a missing signal or a rotation outside the locked quadrant. */
        if (!f->energy[k] || f->re[k] < (int64_t)f->energy[k]*2048 ||
            f->im[k] > f->re[k] || f->im[k] < -f->re[k]) return -1;
        phase[k] = angle_q32(f->re[k], f->im[k]);
        time[k] = fraction(f->moment[k], (int64_t)f->energy[k]*64, 22);
    }
    int32_t slope = fraction((int64_t)phase[1]-phase[0], (int64_t)(time[1]-time[0])*16384, 30);
    int32_t rate = f->rate+slope;
    if (rate < -RATE_LIMIT || rate > RATE_LIMIT) return -1;
    r->carrier_rate = rate;
    r->carrier_phase = f->phase + (uint32_t)phase[1]
                     + (uint32_t)(((int64_t)slope*((64<<16)-time[1])) >> 16);
    return 1;
}

/* Each prefix correlation is reference * conj(received), so the phase
 * advance is arg(first * conj(second)). */
static void seed_carrier(v34_arm_link_t *r, int p, const v34_arm_symbol_t *ref)
{
    int64_t a = r->first_half[p].re, b = r->first_half[p].im;
    int64_t c = r->corr_re[p]-a, d = r->corr_im[p]-b;
    int64_t x = a*c+b*d, y = b*c-a*d;
    if (x <= 0) return;
    int32_t turn = angle_q32(x, y);
    /* The centroids of unequal-energy QAM halves need not be 16T apart.
     * Use Q16 symbol times, including the time from the overall centroid
     * (where the fitted gain cancels phase) to the first payload symbol. */
    int64_t energy[2] = {0, 0}, moment[2] = {0, 0};
    for (int i = 0; i < V34_ARM_TRAIN; ++i) {
        int w = ref[i].re*ref[i].re + ref[i].im*ref[i].im;
        energy[i/16] += w;
        moment[i/16] += i*w;
    }
    if (!energy[0] || !energy[1]) return;
    int dt = fraction(moment[1], energy[1]*32, 21) - fraction(moment[0], energy[0]*32, 21);
    int32_t rate = fraction(turn, (int64_t)dt*16384, 30);
    if (rate < -RATE_LIMIT || rate > RATE_LIMIT) return;
    int lead = (32<<16) - fraction(moment[0]+moment[1], r->ref_power*32, 21);
    r->carrier_rate = rate;
    r->carrier_phase = (uint32_t)(((int64_t)lead*rate) >> 16);
}

/* Accumulate reference * conj(sample) and power with Q8 samples. */
static void correlate(v34_arm_link_t *r, int p, unsigned i, v34_arm_symbol_t symbol,
                      v34_arm_iq_t z)
{
    int a = symbol.re, b = symbol.im;
    int64_t u = z.re >> 4, v = z.im >> 4;
    r->corr_re[p] += a*u + b*v;
    r->corr_im[p] += b*u - a*v;
    r->power[p] += u*u + v*v;
    if (i == V34_ARM_TRAIN/2-1) {
        r->first_half[p].re = (int32_t)r->corr_re[p];
        r->first_half[p].im = (int32_t)r->corr_im[p];
    }
}

static int fit_gain(v34_arm_link_t *r, int p, v34_arm_iq_t *gain)
{
    int64_t d = r->power[p];
    /* 256 converts Q8 to unity; double the half-ratio after division. */
    int64_t re = r->corr_re[p]*128, im = r->corr_im[p]*128;
    if (re >= d || re <= -d || im >= d || im <= -d) return 0;
    gain->re = fraction(re, d, 30)*2;
    gain->im = fraction(im, d, 30)*2;
    return 1;
}

/* A delayed symbol biases the two half-prefix phases differently. Fit a
 * one-symbol cancellation tap on the known sequence, then remeasure the
 * carrier on the cleaned prefix. History is local; never replay bearer I/O. */
static v34_arm_iq_t fit_lag(v34_arm_link_t *r, int p, const v34_arm_symbol_t *ref,
                            v34_arm_iq_t gain)
{
    unsigned start = r->pos - (3*V34_ARM_TRAIN-1) + p;
    int64_t re = 0, im = 0, power = 0;
    v34_arm_iq_t prev = {0, 0};
    for (unsigned i = 0; i < V34_ARM_TRAIN; ++i) {
        uint32_t phase = r->carrier_phase + (i-V34_ARM_TRAIN)*(uint32_t)r->carrier_rate;
        v34_arm_iq_t want = {ref[i].re*4096, ref[i].im*4096};
        want = v34_fx_mix(want, v34_fx_sin_q30(&v34_arm_wave, phase+0x40000000u),
                          v34_fx_sin_q30(&v34_arm_wave, phase));
        v34_arm_iq_t z = v34_fx_mix(r->ring[(start+3*i)&127], gain.re, gain.im);
        int64_t a = want.re-z.re, b = want.im-z.im;
        re += a*prev.re + b*prev.im;
        im += b*prev.re - a*prev.im;
        power += (int64_t)prev.re*prev.re + (int64_t)prev.im*prev.im;
        prev = z;
    }
    v34_arm_iq_t lag = {0, 0};
    if (!power || re*2 > power || re*2 < -power || im*2 > power || im*2 < -power)
        return lag;
    lag.re = fraction(re, power, 30);
    lag.im = fraction(im, power, 30);
    prev.re = prev.im = 0;
    r->corr_re[p] = r->corr_im[p] = r->power[p] = 0;
    for (unsigned i = 0; i < V34_ARM_TRAIN; ++i) {
        v34_arm_iq_t z = r->ring[(start+3*i)&127];
        v34_arm_iq_t add = v34_fx_mix(prev, lag.re, lag.im);
        v34_arm_iq_t cleaned = {z.re+add.re, z.im+add.im};
        correlate(r, p, i, ref[i], cleaned);
        prev = z;
    }
    seed_carrier(r, p, ref);
    return lag;
}

/* Three matched-filter phases. Fit a single complex gain by least squares;
 * reject silence or a weak normalized correlation rather than slicing noise.
 * Q8 received components, integer reference coordinates bounded by 127. */
static int acquire(v34_arm_link_t *r, v34_arm_iq_t x, const v34_arm_symbol_t *ref, int track)
{
    unsigned i = r->training / 3, p = r->training - 3*i;
    int a = ref[i].re, b = ref[i].im;
    if (a < -127 || a > 127 || b < -127 || b > 127) return -1;
    correlate(r, p, i, ref[i], x);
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
    int k = V34_ARM_EQ/2;
    if (!fit_gain(r, best, &r->taps[k])) return -1;
    if (track) {
        seed_carrier(r, best, ref);
        v34_arm_iq_t lag = fit_lag(r, best, ref, r->taps[k]);
        if (!fit_gain(r, best, &r->taps[k])) return -1;
        r->taps[k+3] = v34_fx_mix(lag, r->taps[k].re, r->taps[k].im);
    }
    for (int j = 0; j < V34_ARM_EQ; ++j) {
        r->tap_re[j] = (int64_t)r->taps[j].re*65536;
        r->tap_im[j] = (int64_t)r->taps[j].im*65536;
    }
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
        v34_arm_iq_t a = r->ring[(start-i)&127], b = r->ring[(start-i+1)&127];
        x[i].re = a.re + (int32_t)(((int64_t)(b.re-a.re)*f) >> 16);
        x[i].im = a.im + (int32_t)(((int64_t)(b.im-a.im)*f) >> 16);
    }
    return v34_fx_fse(r->taps, x, V34_ARM_EQ);
}

/* Shared Q28 timing loop and hold from spandsp-master/src/v34_gardner.h
 * (V.90 §9.4.2.5 actuator). e is the signed correction in Q24. */
static int timing(v34_arm_link_t *r, v34_arm_iq_t y, int64_t e)
{
    v34_arm_iq_t z = r->prev;
    int64_t power = (int64_t)y.re*y.re + (int64_t)y.im*y.im
                  + (int64_t)z.re*z.re + (int64_t)z.im*z.im + 17;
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
    r->pos = (r->pos+1)&127;
    /* Bound every ring component to 256 lattice units for wide products. */
    y.re = limit(y.re, 1<<20);
    y.im = limit(y.im, 1<<20);
    r->ring[r->pos] = y;
    if (r->wait) { --r->wait; return 0; }
    if (!r->locked) {
        r->locked = acquire(r, y, training, track);
        return r->locked < 0 ? -1 : 0;
    }
    r->wait = 2;
    v34_arm_iq_t raw = equalize(r, r->phase, x);
    /* V.90 §§8.5.2, 9.4.2.5: equalization precedes derotation. Leave
     * Gardner in the input frame, then slice in the recovered frame. */
    int32_t c = v34_fx_sin_q30(&v34_arm_wave, r->carrier_phase + 0x40000000u);
    int32_t s = v34_fx_sin_q30(&v34_arm_wave, r->carrier_phase);
    y = v34_fx_mix(raw, c, -s);
    decision->re = limit((y.re >> 13)*2 + 1, 127);
    decision->im = limit((y.im >> 13)*2 + 1, 127);
    int a = decision->re*4096-y.re, b = decision->im*4096-y.im;
    int trusted = (int64_t)a*a + (int64_t)b*b < 3355443; /* 0.20 in Q24 */
    if (track && r->have_prev) {
        int64_t correction;
        if (trusted && r->last_trusted) {
            /* Mueller & Muller: use derotated decisions while the eye is
             * open. This avoids dense-QAM Gardner self-noise and a second FSE. */
            correction = ((int64_t)r->last_decision.re*y.re + (int64_t)r->last_decision.im*y.im
                         - (int64_t)decision->re*r->corrected.re - (int64_t)decision->im*r->corrected.im)*4096;
        } else {
            v34_arm_iq_t window[V34_ARM_EQ];
            v34_arm_iq_t mid = equalize(r, r->phase - (3<<27), window);
            correction = (int64_t)(r->prev.re-raw.re)*mid.re + (int64_t)(r->prev.im-raw.im)*mid.im;
        }
        r->wait += timing(r, raw, correction);
    }
    r->corrected = y;
    r->last_decision = *decision;
    r->last_trusted = trusted;
    r->prev = raw;
    r->have_prev = 1;
    if (track) {
        /* Normalized DD detector and PI gains from v34_carrier.h. Keep
         * error in Q20, phase in turns and wrap by unsigned addition. */
        int u = decision->re, v = decision->im;
        int32_t err = fraction((int64_t)y.im*u - (int64_t)y.re*v,
                               (int64_t)(u*u + v*v)*4096, 20);
        err = limit(err, 1<<19);
        r->carrier_rate = limit(r->carrier_rate + (int32_t)(((int64_t)err*13671 + 524288) >> 20), RATE_LIMIT);
        r->carrier_phase += (uint32_t)(((int64_t)err*6835653) >> 20);
        if (trusted) {
            /* Return the gradient to the FSE frame using THIS symbol's phase. */
            v34_arm_iq_t error = {a, b};
            error = v34_fx_mix(error, c, s);
            adapt(r, x, error.re, error.im);
        }
    }
    r->carrier_phase += (uint32_t)r->carrier_rate;
    return 1;
}
