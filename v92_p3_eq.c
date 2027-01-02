/*
 * v92_p3_eq.c -- equaliser and symbol timing for the V.92 Phase 3 upstream;
 * see v92_p3_eq.h and docs/v92_p3_rx_line_plan.md step 4.
 */
#include "v92_p3_eq.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define HMASK (V92_P3_EQ_HISTORY - 1)

void v92_p3_eq_default_config(v92_p3_eq_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->ntaps = 31;
    cfg->nfb = 8;
    cfg->seed_symbols = 256;
    cfg->trn_symbols = 2040;
    cfg->mu = 0.01;
    cfg->mu_dd = 0.002;
    cfg->detector = V92_P3_EQ_DET_GRADIENT;
    cfg->timing_kp = 0.01;
    cfg->timing_ki = 0.00001;
    cfg->timing_avg = 1.0/16;
    cfg->max_ppm = 500.0;
    cfg->timing = true;
}

bool v92_p3_eq_init(v92_p3_eq_t *eq, const v92_p3_eq_config_t *cfg)
{
    const int h = V92_P3_EQ_INTERP_HALF;
    v92_p3_eq_config_t c;

    if (!eq)
        return false;
    if (cfg)
        c = *cfg;
    else
        v92_p3_eq_default_config(&c);
    if (c.ntaps < 1 || c.ntaps > V92_P3_EQ_MAX_TAPS || !(c.ntaps & 1)
        || c.nfb < 0 || c.nfb > V92_P3_EQ_MAX_FB
        || c.seed_symbols < c.ntaps + c.nfb || c.seed_symbols > V92_P3_EQ_MAX_SEED
        || c.trn_symbols < c.seed_symbols || c.max_ppm < 0.0)
        return false;
    memset(eq, 0, sizeof(*eq));
    eq->cfg = c;
    for (int k = 0; k < 2*h; k++)
        eq->window[k] = 0.42 - 0.5*cos(2.0*M_PI*(k + 0.5)/(2*h))
                      + 0.08*cos(4.0*M_PI*(k + 0.5)/(2*h));
    return true;
}

void v92_p3_eq_push(v92_p3_eq_t *eq, double sample)
{
    eq->x[eq->written & HMASK] = sample;
    eq->written++;
}

bool v92_p3_eq_start(v92_p3_eq_t *eq, int64_t start)
{
    int64_t earliest = start - eq->cfg.ntaps/2 - V92_P3_EQ_INTERP_HALF;

    if (earliest < 0 || earliest < eq->written - V92_P3_EQ_HISTORY + 1024)
        return false;
    eq->started = true;
    eq->start = start;
    eq->ref_from = 0;
    eq->ref_until = eq->cfg.trn_symbols;
    return true;
}

/* The input at absolute time t (samples).  Exact at integer t. */
static double interpolate(const v92_p3_eq_t *eq, double t)
{
    const int h = V92_P3_EQ_INTERP_HALF;
    int64_t base = (int64_t)floor(t);
    double frac = t - (double)base;
    double y = 0.0;

    if (frac == 0.0)
        return eq->x[base & HMASK];
    for (int k = -h + 1; k <= h; k++) {
        double u = k - frac;
        y += eq->x[(base + k) & HMASK]*sin(M_PI*u)/(M_PI*u)
           * eq->window[k + h - 1];
    }
    return y;
}

/* The input's slope at time t, per sample: a central difference on the
 * interpolator, whose half-step costs 2.5% of the slope at Nyquist. */
#define SLOPE_STEP 0.125
static double slope(const v92_p3_eq_t *eq, double t)
{
    return (interpolate(eq, t + SLOPE_STEP) - interpolate(eq, t - SLOPE_STEP))
         / (2*SLOPE_STEP);
}

/* Whether input around time t has arrived. */
static bool available(const v92_p3_eq_t *eq, double t)
{
    return (int64_t)floor(t + SLOPE_STEP) + V92_P3_EQ_INTERP_HALF < eq->written;
}

/* 8.5.7's reference: GPA (6.3, delay taps 5 and 23) zero-initialised and
 * fed ones, output 0 -> +L_U. */
static int reference_next(uint32_t *reg)
{
    int b = 1 ^ (int)((*reg >> 4) & 1) ^ (int)((*reg >> 22) & 1);

    *reg = (*reg << 1) | (uint32_t)b;
    return b ? -1 : 1;
}

#define LS_MAX (V92_P3_EQ_MAX_TAPS + V92_P3_EQ_MAX_FB)
#if defined(EMBEDDED_ADAPTIVE_WORKSPACE)
/* V.92 §9.6: a solve is temporary, unlike the trained taps and the
 * accumulated normal equations. Scope the matrix to the solve. */
static void ls_free(double (**m)[LS_MAX+1])
{
    free(*m);
    *m = NULL;
}
#define LS_WORK(name, failure) \
    double (*name)[LS_MAX+1] __attribute__((cleanup(ls_free))) = malloc(LS_MATRIX_BYTES); \
    if (!name) { failure; }
#define LS_DONE(name) ls_free(&name)
#elif defined(EMBEDDED_SHARED_LS_SCRATCH)
#include "embedded/scratch.h"
_Static_assert(LS_MAX*(LS_MAX+1) <= EMBEDDED_LS_DOUBLES, "LS scratch too small");
#define LS_WORK(name, failure) double (*name)[LS_MAX+1] = (double (*)[LS_MAX+1])embedded_ls_scratch
#else
#define LS_WORK(name, failure) static double name[LS_MAX][LS_MAX+1]
#endif
#ifndef LS_DONE
#define LS_DONE(name) ((void)0)
#endif
#define LS_MATRIX_BYTES (LS_MAX*(LS_MAX+1)*sizeof(double))

/* Solve (A'A + lambda I) w = A'r by Gaussian elimination.  Row k of A is
 * the ntaps-long window of z starting at k followed by the nfb reference
 * symbols before k (zero before TRN1u: not known, and not TRN1u). */
/* Solve the accumulated upper-triangular normal equations m (right-hand
 * side in column dim) in place, with a whisker of ridge. */
static bool solve_normal(double m[LS_MAX][LS_MAX + 1], int dim, double *w)
{
    double trace = 0.0;

    for (int i = 0; i < dim; i++) {
        for (int j = 0; j < i; j++)
            m[i][j] = m[j][i];
        trace += m[i][i];
    }
    /* A whisker of ridge: the loop's band edge leaves near-null
     * directions the solve would otherwise fill with noise gain. */
    for (int i = 0; i < dim; i++)
        m[i][i] += 1e-6*trace/dim;
    for (int c = 0; c < dim; c++) {
        int p = c;

        for (int r = c + 1; r < dim; r++)
            if (fabs(m[r][c]) > fabs(m[p][c]))
                p = r;
        if (fabs(m[p][c]) < 1e-12)
            return false;
        if (p != c)
            for (int j = 0; j <= dim; j++) {
                double t = m[c][j];

                m[c][j] = m[p][j];
                m[p][j] = t;
            }
        for (int r = 0; r < dim; r++) {
            double f;

            if (r == c)
                continue;
            f = m[r][c]/m[c][c];
            for (int j = c; j <= dim; j++)
                m[r][j] -= f*m[c][j];
        }
    }
    for (int i = 0; i < dim; i++)
        w[i] = m[i][dim]/m[i][i];
    return true;
}

static void accumulate(double m[LS_MAX][LS_MAX + 1], int dim,
                       const double *a, double target)
{
    for (int i = 0; i < dim; i++) {
        m[i][dim] += a[i]*target;
        for (int j = i; j < dim; j++)
            m[i][j] += a[i]*a[j];
    }
}

static bool least_squares(const double *z, const int8_t *ref, int rows,
                          int n, int nfb, double fb_scale, double *w)
{
    LS_WORK(m, return false);
    const int dim = n + nfb;
    double a[LS_MAX];

    memset(m, 0, LS_MATRIX_BYTES);
    for (int k = 0; k < rows; k++) {
        for (int i = 0; i < n; i++)
            a[i] = z[k + i];
        for (int j = 0; j < nfb; j++)
            a[n + j] = k - 1 - j >= 0 ? ref[k - 1 - j]*fb_scale : 0.0;
        accumulate(m, dim, a, ref[k]);
    }
    return solve_normal(m, dim, w);
}

/* Peak over frequency of |sum_k fb[k] z^-(k+1)|, fb in output units. */
static double fb_peak_gain(const double *fb, int nfb, double fb_scale)
{
    double peak = 0.0;

    for (int t = 0; t <= 128; t++) {
        double w = M_PI*t/128.0;
        double re = 0.0;
        double im = 0.0;

        for (int k = 0; k < nfb; k++) {
            re += fb[k]*fb_scale*cos(w*(k + 1));
            im -= fb[k]*fb_scale*sin(w*(k + 1));
        }
        peak = fmax(peak, sqrt(re*re + im*im));
    }
    return peak;
}

/* rms |Aw - d| over the window of eq->joint_m: d'd - 2w'A'd + w'A'Aw (a
 * ridge solve is not the least-squares w, for which it is d'd - w'A'd). */
static double joint_residual(const v92_p3_eq_t *eq, const double *w)
{
    const int dim = eq->cfg.ntaps + eq->cfg.nfb;
    double fit = 0.0;

    for (int i = 0; i < dim; i++) {
        double aw = 0.0;

        for (int j = 0; j < dim; j++)
            aw += (i <= j ? eq->joint_m[i][j] : eq->joint_m[j][i])*w[j];
        fit += 2.0*w[i]*eq->joint_m[i][dim] - w[i]*aw;
    }
    return eq->refit_n > 0 ? sqrt(fmax(eq->refit_dd - fit, 0.0)/eq->refit_n) : 0.0;
}

/* The joint solve of eq->joint_m with ridge on the feedback columns, raised
 * until the feedback's peak gain is at most eq->fb_gain_max.  w gets the
 * solution (the last one tried if none qualifies). */
static bool solve_fb_limited(v92_p3_eq_t *eq, double *w)
{
    LS_WORK(m, return false);
    const int n = eq->cfg.ntaps;
    const int nfb = eq->cfg.nfb;
    const int dim = n + nfb;
    double diag = 0.0;
    bool ok = false;

    for (int j = 0; j < nfb; j++)
        diag += eq->joint_m[n + j][n + j];
    diag /= nfb > 0 ? nfb : 1;
    for (int step = 0; step <= 16; step++) {
        double ridge = step ? diag*ldexp(1.0, step - 9) : 0.0;

        memcpy(m, eq->joint_m, LS_MATRIX_BYTES);
        for (int j = 0; j < nfb; j++)
            m[n + j][n + j] += ridge;
        if (!solve_normal(m, dim, w))
            return ok;
        ok = true;
        if (fb_peak_gain(w + n, nfb, eq->fb_scale) <= eq->fb_gain_max)
            break;
    }
    return ok;
}

/* Energy centroid of the taps, in tap positions. */
static double centroid(const v92_p3_eq_t *eq)
{
    double num = 0.0;
    double den = 1e-30;

    for (int j = 0; j < eq->cfg.ntaps; j++) {
        double p = eq->taps[j]*eq->taps[j];

        num += j*p;
        den += p;
    }
    return num/den;
}

static bool seed(v92_p3_eq_t *eq)
{
    const int n = eq->cfg.ntaps;
    const int half = n/2;
    const int rows = eq->cfg.seed_symbols;
    int8_t ref[V92_P3_EQ_MAX_SEED];
    uint32_t reg = 0;

    /* All seed inputs at the nominal instants (tau = 0). */
    if (!available(eq, (double)(eq->start + rows - 1 + half)))
        return false;
    for (int m = 0; m < rows + n - 1; m++) {
        eq->zseed[m] = eq->x[(eq->start - half + m) & HMASK];
        eq->dzseed[m] = slope(eq, (double)(eq->start - half + m));
    }
    for (int k = 0; k < rows; k++)
        ref[k] = (int8_t)reference_next(&reg);
    {
        double w[LS_MAX];

        double power = 0.0;

        for (int m = 0; m < rows + n - 1; m++)
            power += eq->zseed[m]*eq->zseed[m];
        eq->fb_scale = sqrt(power/(rows + n - 1)) + 1e-9;
        if (!least_squares(eq->zseed, ref, rows, n, eq->cfg.nfb, eq->fb_scale, w))
            return false;
        memcpy(eq->taps, w, (size_t)n*sizeof(double));
        memcpy(eq->fb, w + n, (size_t)eq->cfg.nfb*sizeof(double));
    }
    eq->zcount = rows + n - 1;
    eq->centroid_ref = centroid(eq);
    eq->main_tap = 0;
    for (int j = 1; j < n; j++)
        if (fabs(eq->taps[j]) > fabs(eq->taps[eq->main_tap]))
            eq->main_tap = j;
    eq->seeded = true;
    return true;
}

static void record(v92_p3_eq_t *eq, double y, int d, int ref)
{
    eq->y = y;
    eq->decision = y >= 0.0 ? 1 : -1;
    eq->reference = ref;
    if (ref) {
        int agree = eq->decision == ref;

        if (eq->agree_fill == V92_P3_EQ_AGREE_WINDOW)
            eq->agree_sum -= eq->agree_ring[eq->agree_pos];
        else
            eq->agree_fill++;
        eq->agree_ring[eq->agree_pos] = (uint8_t)agree;
        eq->agree_sum += agree;
        eq->agree_pos = (eq->agree_pos + 1) % V92_P3_EQ_AGREE_WINDOW;
        if (eq->k >= eq->cfg.seed_symbols) {
            eq->post_seed_symbols++;
            eq->post_seed_agree += agree;
            eq->post_seed_err2 += (ref - y)*(ref - y);
        }
    }
    (void)d;
}

/* The held loop's timing detector (the GRADIENT one: e dy/dtau over the
 * slope power, an estimate of the offset in samples) against the symbol
 * index, for v92_p3_eq_track_frequency(). */
static void track_held_timing(v92_p3_eq_t *eq, double e, const double *du)
{
    double dy = 0.0, x = (double)eq->tf_n, err;

    for (int j = 0; j < eq->cfg.ntaps; j++)
        dy += eq->taps[j]*du[j];
    if (eq->dy2_avg == 0.0)
        eq->dy2_avg = dy*dy;
    eq->dy2_avg += (dy*dy - eq->dy2_avg)/64.0;
    err = e*dy/(eq->dy2_avg + 1e-9);
    eq->tf_sx += x;
    eq->tf_sxx += x*x;
    eq->tf_se += err;
    eq->tf_sxe += x*err;
    eq->tf_n++;
}

static void track_reset(v92_p3_eq_t *eq)
{
    eq->tf_sx = eq->tf_sxx = eq->tf_se = eq->tf_sxe = 0.0;
    eq->tf_n = 0;
}

/* The slope is measured over the refit window itself: the taps are fixed
 * there (they change only when a solve lands) and its decisions are the
 * ones the solve trusts, TRN2u's four levels in a renegotiation and the
 * data levels after B1u has locked.  Data mode's windows are 4000 symbols,
 * back to back. */
#define TRACK_MIN_SYMBOLS 2048

/* The offset the detector sees grows by the frequency error each symbol, so
 * the slope is the correction.  Live against ESS, a frequency frozen at
 * -1.54 ppm: the detector rose 0.0008 per 512 symbols, the interpolator's
 * 1.54 ppm.  The solve that lands now fits the window's mean instant, which
 * is half a window behind the interpolator, so tau moves by that too. */
static void track_held_frequency(v92_p3_eq_t *eq)
{
    if (eq->track_freq && eq->hold && eq->tf_n >= TRACK_MIN_SYMBOLS) {
        double n = (double)eq->tf_n;
        double den = n*eq->tf_sxx - eq->tf_sx*eq->tf_sx;
        double bound = eq->cfg.max_ppm*1e-6;

        if (den > 0.0) {
            double slope = (n*eq->tf_sxe - eq->tf_sx*eq->tf_se)/den;

            if (slope > bound)
                slope = bound;
            if (slope < -bound)
                slope = -bound;
            /* The whole of the first (it removes the frozen error), half
             * of each later one: a window's slope scatters about 0.35 ppm,
             * and at full gain the loop chased that (alternate windows
             * +0.6, -0.6 ppm). */
            eq->freq += eq->tf_updates++ ? 0.5*slope : slope;
            if (eq->freq > bound)
                eq->freq = bound;
            if (eq->freq < -bound)
                eq->freq = -bound;
            eq->tau += 0.5*n*slope;
        }
    }
    track_reset(eq);
}

/* A refit window is complete: solve its normal equations (with and without
 * the decision feedback) and take the result unless its residual is more than
 * twice the first accepted one's. */
static void refit_finish(v92_p3_eq_t *eq)
{
    const int n = eq->cfg.ntaps;
    const int dim = n + eq->cfg.nfb;
    double w[LS_MAX];
    double atd[LS_MAX];

    eq->retime_hold = false;   /* the taps are solved for the instant */
    const int accepted_before = eq->refits;

    LS_WORK(mff, goto rejected);
    double wff[LS_MAX];
    bool ff_ok;

    for (int i = 0; i < dim; i++)
        atd[i] = eq->refit_m[i][dim];
    /* The feed-forward-only fit is the top-left n x n block of the
     * same normal equations; take it before solve_normal() destroys
     * them in place. */
    for (int i = 0; i < n; i++) {
        for (int j = i; j < n; j++)
            mff[i][j] = eq->refit_m[i][j];
        mff[i][n] = eq->refit_m[i][dim];
    }
    ff_ok = solve_normal(mff, n, wff);
    LS_DONE(mff);
    if (eq->ff_only) {
        /* Feedback is off: the feed-forward solution is the solve. */
        double fitff = 0.0;

        if (!ff_ok)
            goto rejected;
        for (int i = 0; i < n; i++)
            fitff += wff[i]*atd[i];
        eq->refit_resid = sqrt(fmax(eq->refit_dd - fitff, 0.0)/eq->refit_n);
        if (eq->refit_base > 0.0 && eq->refit_resid > 2.0*eq->refit_base) {
            eq->refits_rejected++;
        } else {
            if (eq->refit_base == 0.0)
                eq->refit_base = eq->refit_resid;
            memcpy(eq->taps, wff, (size_t)n*sizeof(double));
            memcpy(eq->taps_ff, wff, (size_t)n*sizeof(double));
            eq->refits++;
        }
    } else {
        memcpy(eq->joint_m, eq->refit_m, sizeof(eq->joint_m));
        if (!solve_normal(eq->refit_m, dim, w))
            goto rejected;
        if (eq->fb_gain_max > 0.0
            && fb_peak_gain(w + n, eq->cfg.nfb, eq->fb_scale) > eq->fb_gain_max
            && !solve_fb_limited(eq, w))
            goto rejected;
        eq->refit_resid = joint_residual(eq, w);
        if (eq->refit_base > 0.0 && eq->refit_resid > 2.0*eq->refit_base) {
            eq->refits_rejected++;
            eq->have_joint = false;
        } else {
            if (eq->refit_base == 0.0)
                eq->refit_base = eq->refit_resid;
            memcpy(eq->taps, w, (size_t)n*sizeof(double));
            memcpy(eq->fb, w + n, (size_t)eq->cfg.nfb*sizeof(double));
            eq->have_joint = true;
            if (ff_ok) {
                memcpy(eq->taps_ff, wff, (size_t)n*sizeof(double));
                eq->have_ff = true;
            }
            eq->refits++;
        }
    }
    /* V.92 9.6/9.8: the slope and new taps describe the same fit
     * window. A burst can contaminate the slope even when its normal
     * equations are rejected; re-timing the old taps then creates errors
     * on a clean line. Commit frequency and sampling instant only with a
     * fit that actually landed. Preserve the last good clock otherwise. */
    if (eq->refits != accepted_before)
        track_held_frequency(eq);
    else
        track_reset(eq);
    return;

rejected:
    eq->refits_rejected++;
    eq->have_joint = false;
    track_reset(eq);
}

/* The newest sample of the capture's window for the symbol just stepped. */
static int64_t capture_index(const v92_p3_eq_t *eq)
{
    return eq->start - eq->cfg.ntaps/2 + eq->zcount - 1 + eq->cap_delay;
}

/* V.92 9.6.1 / 8.7.1: the B1u reference solve captures complete
 * whole-sample windows. Their overlapping input positions are identical,
 * even when fractional timing changes; store the samples just once.
 * Validity belongs to the row, not the index: a sample that has not arrived
 * (or has expired) at capture time is zero in THAT row, even if another
 * row recorded its real value. Preserve that distinction for exact replay. */
static bool capture_active(const v92_p3_eq_t *eq)
{
    return eq->cap || eq->cap_outputs;
}

static void capture_append(v92_p3_eq_t *eq, double y)
{
    const int n = eq->cfg.ntaps;
    int k = eq->cap_count;
    int64_t first = capture_index(eq) - (n - 1);

    if (eq->cap) {
        double *row = eq->cap + (size_t)k*(size_t)(n + 1);
        for (int j = 0; j < n; j++)
            row[j] = v92_p3_eq_sample(eq, first + j);
        row[n] = y;
    } else {
        uint64_t mask = 0;
        eq->cap_outputs[k] = y;
        if (!k)
            eq->cap_first = first;
        int64_t offset = first - eq->cap_first;
        if (offset < 0 || offset >= eq->cap_capacity) {
            eq->cap_discontinuous = true;
            eq->cap_offsets[k] = 0;
        } else {
            eq->cap_offsets[k] = (int)offset;
            for (int j = 0; j < n; j++) {
                int64_t index = first + j;
                if (index >= 0 && index < eq->written &&
                    index > eq->written - V92_P3_EQ_HISTORY) {
                    eq->cap_samples[offset + j] = v92_p3_eq_sample(eq, index);
                    mask |= UINT64_C(1) << j;
                }
            }
        }
        eq->cap_valid[k] = mask;
    }
    eq->cap_count++;
}

static double capture_output(const v92_p3_eq_t *eq, int k)
{
    const int n = eq->cfg.ntaps;
    return eq->cap ? eq->cap[(size_t)k*(size_t)(n + 1) + n]
                   : eq->cap_outputs[k];
}

static const double *capture_window(const v92_p3_eq_t *eq, int k,
                                    double *scratch)
{
    const int n = eq->cfg.ntaps;
    if (eq->cap)
        return eq->cap + (size_t)k*(size_t)(n + 1);
    uint64_t mask = eq->cap_valid[k];
    const double *in = eq->cap_samples + eq->cap_offsets[k];
    for (int j = 0; j < n; j++)
        scratch[j] = (mask & (UINT64_C(1) << j)) ? in[j] : 0.0;
    return scratch;
}

bool v92_p3_eq_step(v92_p3_eq_t *eq)
{
    const int n = eq->cfg.ntaps;
    const int half = n/2;
    const double *u;
    const double *du;
    double y = 0.0;
    int ref;
    double d;

    if (!eq || !eq->started)
        return false;
    if (!eq->seeded && !seed(eq))
        return false;

    if (eq->k < eq->cfg.seed_symbols) {
        /* The seed window itself, through the solved taps. */
        u = eq->zseed + eq->k;
        du = eq->dzseed + eq->k;
        if (eq->k == eq->cfg.seed_symbols - 1) {
            memcpy(eq->z, eq->zseed + eq->k + 1, (size_t)(n - 1)*sizeof(double));
            memcpy(eq->dz, eq->dzseed + eq->k + 1, (size_t)(n - 1)*sizeof(double));
        }
    } else {
        double t = (double)(eq->start - half + eq->zcount) + eq->tau;

        if (!available(eq, t))
            return false;
        eq->z[n - 1] = interpolate(eq, t);
        eq->dz[n - 1] = slope(eq, t);
        eq->zcount++;
        u = eq->z;
        du = eq->dz;
    }

    for (int j = 0; j < n; j++)
        y += eq->taps[j]*u[j];
    if (eq->have_ff && !eq->ff_only) {
        double yff = 0.0;

        for (int j = 0; j < n; j++)
            yff += eq->taps_ff[j]*u[j];
        eq->y_ff = yff;
    }
    for (int j = 0; j < eq->cfg.nfb; j++)
        y += eq->fb[j]*eq->dhist[j];
    if (!eq->have_ff || eq->ff_only)
        eq->y_ff = y;
    ref = eq->k >= eq->ref_from && eq->k < eq->ref_until
        ? reference_next(&eq->gpa) : 0;
    if (ref)
        d = ref;
    else if (eq->nlevels > 0) {
        double best = fabs(y - eq->levels[0]);

        d = eq->levels[0];
        for (int j = 1; j < eq->nlevels; j++) {
            double dist = fabs(y - eq->levels[j]);

            if (dist < best) {
                best = dist;
                d = eq->levels[j];
            }
        }
    } else if (eq->pam4) {
        double a = fabs(y)*sqrt(5.0);

        d = (a >= 2.0 ? 3.0 : 1.0)/sqrt(5.0);
        if (y < 0.0)
            d = -d;
    } else
        d = y >= 0.0 ? 1 : -1;
    record(eq, y, (int)(d >= 0.0 ? 1 : -1), ref);
    if (capture_active(eq) && eq->cap_count < eq->cap_capacity)
        capture_append(eq, y);
    if (eq->refit_left > 0 && !eq->refit_aided) {
        const int dim = n + eq->cfg.nfb;
        double a[LS_MAX];

        for (int j = 0; j < n; j++)
            a[j] = u[j];
        for (int j = 0; j < eq->cfg.nfb; j++)
            a[n + j] = eq->dhist[j];
        accumulate(eq->refit_m, dim, a, d);
        eq->refit_dd += d*d;
        eq->refit_n++;
        if (--eq->refit_left == 0)
            refit_finish(eq);
    }
    if (eq->ring) {
        double *slot = eq->ring + (size_t)(eq->k % eq->ring_capacity)*(size_t)n;

        memcpy(slot, u, (size_t)n*sizeof(double));
    }
    if (eq->k >= eq->cfg.seed_symbols && eq->hold) {
        eq->tau += eq->freq;
        if (eq->track_freq)
            track_held_timing(eq, d - y, du);
    }
    else if (eq->k >= eq->cfg.seed_symbols) {
        double energy = 1e-9;
        double e = d - y;
        double mu = ref ? eq->cfg.mu : eq->cfg.mu_dd;

        for (int j = 0; j < n; j++)
            energy += u[j]*u[j];
        for (int j = 0; j < eq->cfg.nfb; j++)
            energy += eq->dhist[j]*eq->dhist[j];
        for (int j = 0; j < n; j++)
            eq->taps[j] += mu*e*u[j]/energy;
        for (int j = 0; j < eq->cfg.nfb && !eq->ff_only; j++)
            eq->fb[j] += mu*e*eq->dhist[j]/energy;

        /* Second-order timing loop on a slow average of the detector (for
         * M&M only the slow mean is clock error; see v92_trn2u.c). */
        if (eq->retime_hold)
            eq->tau += eq->freq;
        else if (eq->cfg.timing && eq->have_prev) {
            /* Positive when the input has moved later than the taps were
             * seeded for: the taps index later samples as j grows. */
            double err;

            if (eq->cfg.detector == V92_P3_EQ_DET_GRADIENT) {
                /* d(e^2)/d(tau) = -2 e dy/dtau: positive err means a later
                 * instant lowers the error. */
                double dy = 0.0;

                for (int j = 0; j < n; j++)
                    dy += eq->taps[j]*du[j];
                /* Normalised by the slope power, so err estimates the
                 * timing offset in samples whatever the channel: a loop
                 * with little ISI leaves far more slope at Nyquist than
                 * one that low-passes it, and an unnormalised gain that
                 * suits one oscillates on the other. */
                if (eq->dy2_avg == 0.0)
                    eq->dy2_avg = dy*dy;
                eq->dy2_avg += (dy*dy - eq->dy2_avg)/64.0;
                err = e*dy/(eq->dy2_avg + 1e-9);
            } else if (eq->cfg.detector == V92_P3_EQ_DET_MM)
                err = eq->d_prev*y - d*eq->y_prev;
            else
                err = centroid(eq) - eq->centroid_ref;
            double bound = eq->cfg.max_ppm*1e-6;

            eq->mm_avg += eq->cfg.timing_avg*(err - eq->mm_avg);
            eq->freq += eq->cfg.timing_ki*eq->mm_avg;
            if (eq->freq > bound)
                eq->freq = bound;
            if (eq->freq < -bound)
                eq->freq = -bound;
            eq->tau += eq->freq + eq->cfg.timing_kp*eq->mm_avg;
        }
        else
            eq->tau += eq->freq;   /* an open loop holds the set frequency */
    }
    if (eq->k >= eq->cfg.seed_symbols) {
        memmove(eq->z, eq->z + 1, (size_t)(n - 1)*sizeof(double));
        memmove(eq->dz, eq->dz + 1, (size_t)(n - 1)*sizeof(double));
    }
    /* The symbol just decided becomes the newest feedback input. */
    if (eq->cfg.nfb > 0) {
        memmove(eq->dhist + 1, eq->dhist, (size_t)(eq->cfg.nfb - 1)*sizeof(double));
        eq->dhist[0] = d*eq->fb_scale;
    }
    eq->y_prev = y;
    eq->d_prev = d;
    eq->have_prev = true;
    eq->k++;
    return true;
}

void v92_p3_eq_refit(v92_p3_eq_t *eq, int n)
{
    track_reset(eq);   /* track_held_frequency() measures this window */
    memset(eq->refit_m, 0, sizeof(eq->refit_m));
    eq->refit_left = n > 0 ? n : 0;
    eq->refit_dd = 0.0;
    eq->refit_n = 0;
}

int v92_p3_eq_refits(const v92_p3_eq_t *eq)
{
    return eq->refits;
}

int v92_p3_eq_refits_rejected(const v92_p3_eq_t *eq)
{
    return eq->refits_rejected;
}

double v92_p3_eq_refit_residual(const v92_p3_eq_t *eq)
{
    return eq->refit_resid;
}

void v92_p3_eq_hold(v92_p3_eq_t *eq, bool hold)
{
    eq->hold = hold;
}

void v92_p3_eq_track_frequency(v92_p3_eq_t *eq, bool on)
{
    if (!eq)
        return;
    eq->track_freq = on;
    eq->tf_updates = 0;
    track_reset(eq);
}

void v92_p3_eq_set_capture(v92_p3_eq_t *eq, double *buf, int capacity)
{
    if (!eq)
        return;
    eq->cap = (buf && capacity > 0) ? buf : NULL;
    eq->cap_samples = eq->cap_outputs = NULL;
    eq->cap_valid = NULL;
    eq->cap_offsets = NULL;
    eq->cap_first = 0;
    eq->cap_discontinuous = false;
    eq->cap_capacity = eq->cap ? capacity : 0;
    eq->cap_count = 0;
    eq->cap_delay = (int64_t)floor(eq->tau + 0.5);
}

void v92_p3_eq_set_compact_capture(v92_p3_eq_t *eq, double *samples,
                                  double *outputs, uint64_t *valid,
                                  int *offsets, int capacity)
{
    if (!eq)
        return;
    v92_p3_eq_set_capture(eq, NULL, 0);
    if (!samples || !outputs || !valid || !offsets || capacity <= 0)
        return;
    eq->cap_samples = samples;
    eq->cap_outputs = outputs;
    eq->cap_valid = valid;
    eq->cap_offsets = offsets;
    eq->cap_capacity = capacity;
}

void v92_p3_eq_retime(v92_p3_eq_t *eq, double tau, int n)
{
    if (!eq)
        return;
    eq->tau = tau;
    eq->mm_avg = 0.0;
    v92_p3_eq_refit(eq, n);
    eq->retime_hold = n > 0;
}

void v92_p3_eq_use_capture_timing(v92_p3_eq_t *eq)
{
    if (!eq)
        return;
    const int n = eq->cfg.ntaps;

    eq->tau = (double)eq->cap_delay;
    eq->freq = 0.0;
    /* The window the next symbol shifts into was sampled at the old timing. */
    for (int j = 0; j < n - 1; j++) {
        double t = (double)(capture_index(eq) - (n - 2) + j);

        eq->z[j] = interpolate(eq, t);
        eq->dz[j] = slope(eq, t);
    }
}

int v92_p3_eq_captured_outputs(const v92_p3_eq_t *eq, double *out, int max)
{
    int w = 0;

    if (!eq || !capture_active(eq) || !out)
        return 0;
    for (; w < eq->cap_count && w < max; w++)
        out[w] = capture_output(eq, w);
    return w;
}

void v92_p3_eq_set_ring(v92_p3_eq_t *eq, double *buf, int capacity)
{
    if (!eq)
        return;
    eq->ring = (buf && capacity > 0) ? buf : NULL;
    eq->ring_capacity = eq->ring ? capacity : 0;
}

void v92_p3_eq_set_refit_aided(v92_p3_eq_t *eq, bool aided)
{
    if (eq)
        eq->refit_aided = aided;
}

bool v92_p3_eq_aided_row(v92_p3_eq_t *eq, int back, double target)
{
    const int n = eq ? eq->cfg.ntaps : 0;
    double a[LS_MAX] = {0};
    int64_t k;

    if (!eq || !eq->ring || !eq->refit_aided || back < 0 || back >= eq->ring_capacity)
        return false;
    k = eq->k - 1 - back;              /* eq->k is the next symbol */
    if (k < 0 || eq->k - k > eq->ring_capacity)
        return false;
    if (eq->refit_left <= 0)
        return true;
    memcpy(a, eq->ring + (size_t)(k % eq->ring_capacity)*(size_t)n,
           (size_t)n*sizeof(double));
    accumulate(eq->refit_m, n + eq->cfg.nfb, a, target);
    eq->refit_dd += target*target;
    eq->refit_n++;
    if (--eq->refit_left == 0)
        refit_finish(eq);
    return true;
}

int v92_p3_eq_captured(const v92_p3_eq_t *eq)
{
    return eq ? eq->cap_count : 0;
}

double v92_p3_eq_train_on_reference(v92_p3_eq_t *eq, const double *ref, int nref,
                                    int skip, double min_corr,
                                    int *at, double *corr)
{
    LS_WORK(m, return -1.0);
    double w[LS_MAX];
    const int n = eq ? eq->cfg.ntaps : 0;
    double row[V92_P3_EQ_MAX_TAPS];
    double rr = 0.0, best = -2.0, fit = 0.0, dd = 0.0;
    int best_at = -1;

    if (at) *at = -1;
    if (corr) *corr = 0.0;
    if (eq) eq->ref_outliers = 0;
    if (!eq || !capture_active(eq) || eq->cap_discontinuous || !ref || nref <= skip + n || eq->cap_count < nref)
        return -1.0;
    for (int j = 0; j < nref; j++)
        rr += ref[j]*ref[j];
    for (int lag = 0; lag + nref <= eq->cap_count; lag++) {
        double xy = 0.0, yy = 0.0;

        for (int j = 0; j < nref; j++) {
            double y = capture_output(eq, lag + j);

            xy += y*ref[j];
            yy += y*y;
        }
        if (yy > 0.0 && xy/sqrt(yy*rr) > best) {
            best = xy/sqrt(yy*rr);
            best_at = lag;
        }
    }
    if (at) *at = best_at;
    if (corr) *corr = best;
    if (best_at < 0 || best < min_corr)
        return -1.0;
    /* The reference is our model of the analogue modem's precoder (V.92
     * 6.4.2): where two members of an equivalence class sit almost equally
     * close to zero, the peer's arithmetic can pick the other one, and that
     * symbol's target is then a whole class spacing off (slmodemd after a
     * retrain, 2026-11-23: symbols 41 and 47 of B1u 3.1 LU off, the rest
     * within noise, and those two alone left the solve at 0.289 LU instead
     * of 0.015 and B1u unlockable).  The decoder works modulo Mi and does not
     * care which member was sent, so leave such targets out: solve, drop any
     * symbol more than OUTLIER_SIGMAS rms residuals off, solve again. */
    {
        enum { OUTLIER_PASSES = 3 };
        static const double OUTLIER_SIGMAS = 6.0;
        static bool keep[V92_P3_EQ_MAX_REF];
        int kept = 0;

        if (nref > V92_P3_EQ_MAX_REF)
            return -1.0;
        for (int j = 0; j < nref; j++)
            keep[j] = j >= skip;
        for (int pass = 0; pass < OUTLIER_PASSES; pass++) {
            double atd[LS_MAX];
            int dropped = 0;

            memset(m, 0, LS_MATRIX_BYTES);
            dd = 0.0;
            fit = 0.0;
            kept = 0;
            for (int j = skip; j < nref; j++) {
                if (!keep[j])
                    continue;
                accumulate(m, n, capture_window(eq, best_at + j, row), ref[j]);
                dd += ref[j]*ref[j];
                kept++;
            }
            if (kept <= n)
                return -1.0;
            for (int i = 0; i < n; i++)
                atd[i] = m[i][n];
            if (!solve_normal(m, n, w))
                return -1.0;
            for (int i = 0; i < n; i++)
                fit += w[i]*atd[i];
            double limit = OUTLIER_SIGMAS*sqrt(fmax(dd - fit, 0.0)/kept);
            for (int j = skip; j < nref; j++) {
                const double *u = capture_window(eq, best_at + j, row);
                double y = 0.0;

                if (!keep[j])
                    continue;
                for (int i = 0; i < n; i++)
                    y += w[i]*u[i];
                if (fabs(y - ref[j]) > limit)
                    dropped++;
            }
            /* Nothing off, or so much that it is the solve and not a few
             * targets that is wrong (at most 1 in 16 rows go): these taps
             * stand. */
            if (!dropped || (nref - skip) - (kept - dropped) > (nref - skip)/16)
                break;
            for (int j = skip; j < nref; j++) {
                const double *u = capture_window(eq, best_at + j, row);
                double y = 0.0;

                if (!keep[j])
                    continue;
                for (int i = 0; i < n; i++)
                    y += w[i]*u[i];
                if (fabs(y - ref[j]) > limit)
                    keep[j] = false;
            }
        }
        eq->ref_outliers = (nref - skip) - kept;
    }
    /* §9.6.1 B1u: correlation locates a candidate, not a valid
     * channel fit. Reject a grossly inconsistent reference (less
     * than 6 dB target-to-residual energy) before replacing trained
     * TRN2u taps. A live SmartLink fit at correlation 0.730 left
     * 0.825 LU residual, more than 30 times the prior fit's error.
     * The outlier pass handles isolated alternate precoder members;
     * this gate only protects against a globally wrong solve. */
    if (!isfinite(dd) || !isfinite(fit) || dd <= 0.0
        || dd - fit > 0.25*dd)
        return -2.0;
    memcpy(eq->taps, w, (size_t)n*sizeof(double));
    memcpy(eq->taps_ff, w, (size_t)n*sizeof(double));
    memset(eq->fb, 0, sizeof(eq->fb));
    eq->have_ff = true;
    eq->ff_only = true;
    eq->refit_base = 0.0;
    return sqrt(fmax(dd - fit, 0.0)/(nref - skip - eq->ref_outliers));
}

int v92_p3_eq_ref_outliers(const v92_p3_eq_t *eq)
{
    return eq ? eq->ref_outliers : 0;
}

int v92_p3_eq_replay_capture(const v92_p3_eq_t *eq, int from, double *out, int max)
{
    const int n = eq ? eq->cfg.ntaps : 0;
    int w = 0;

    if (!eq || !capture_active(eq) || eq->cap_discontinuous || !out || from < 0)
        return 0;
    double row[V92_P3_EQ_MAX_TAPS];
    for (int i = from; i < eq->cap_count && w < max; i++) {
        const double *u = capture_window(eq, i, row);
        double y = 0.0;

        for (int j = 0; j < n; j++)
            y += eq->taps[j]*u[j];
        out[w++] = y;
    }
    return w;
}

bool v92_p3_eq_use_ff(v92_p3_eq_t *eq)
{
    if (!eq || !eq->have_ff)
        return false;
    memcpy(eq->taps, eq->taps_ff, (size_t)eq->cfg.ntaps*sizeof(double));
    memset(eq->fb, 0, sizeof(eq->fb));
    eq->have_dropped = false;
    eq->ff_only = true;
    eq->refit_base = 0.0;         /* data-mode residuals are a new scale */
    return true;
}

bool v92_p3_eq_solve_for_feedback(v92_p3_eq_t *eq, const double *feedback, int nfb)
{
    LS_WORK(m, return false);
    double w[LS_MAX];
    const int n = eq ? eq->cfg.ntaps : 0;

    if (!eq || !feedback || !eq->have_joint || eq->ff_only
        || nfb < 0 || nfb > eq->cfg.nfb || eq->fb_scale == 0.0)
        return false;
    for (int j = 0; j < eq->cfg.nfb; j++)
        w[n + j] = j < nfb ? feedback[j]/eq->fb_scale : 0.0;
    /* The feed-forward rows, with the feedback's share moved to the right. */
    for (int i = 0; i < n; i++) {
        for (int j = i; j < n; j++)
            m[i][j] = eq->joint_m[i][j];
        m[i][n] = eq->joint_m[i][n + eq->cfg.nfb];
        for (int j = 0; j < eq->cfg.nfb; j++)
            m[i][n] -= eq->joint_m[i][n + j]*w[n + j];
    }
    if (!solve_normal(m, n, w))
        return false;
    memcpy(eq->taps, w, (size_t)n*sizeof(double));
    memcpy(eq->fb, w + n, (size_t)eq->cfg.nfb*sizeof(double));
    eq->refit_resid = joint_residual(eq, w);
    return true;
}

bool v92_p3_eq_drop_feedback(v92_p3_eq_t *eq)
{
    if (!eq || !eq->seeded)
        return false;
    memcpy(eq->fb_dropped, eq->fb, sizeof(eq->fb));
    eq->have_dropped = true;
    memset(eq->fb, 0, sizeof(eq->fb));
    eq->have_ff = false;
    eq->ff_only = true;
    eq->refit_base = 0.0;
    return true;
}

/* V.92 9.8: a rate renegotiation's TRN2u is not precoded, so its refit
 * solves the decision feedback again (the solve that v92_p3_eq_use_ff() or
 * v92_p3_eq_drop_feedback() left off for data mode).  The decisions that solve
 * runs on need an equaliser that already works.  Taps that were dropped are the
 * analogue modem's precoder, which the data mode's feed-forward taps still
 * assume, so they go back in: without them a Courier 3453's TRN2u solved to
 * 450 DS0 from its levels, where its startup had 41, and no CPd could be
 * built. */
void v92_p3_eq_restore_feedback(v92_p3_eq_t *eq)
{
    if (!eq)
        return;
    eq->fb_gain_max = 0.0;
    if (eq->have_dropped)
        memcpy(eq->fb, eq->fb_dropped, sizeof(eq->fb));
    else
        memset(eq->fb, 0, sizeof(eq->fb));
    eq->have_dropped = false;
    eq->have_ff = false;
    eq->ff_only = false;
    eq->refit_base = 0.0;
    eq->refit_left = 0;
    eq->retime_hold = false;
    track_reset(eq);   /* the output changed under the detector */
}

void v92_p3_eq_reopen_feedback(v92_p3_eq_t *eq)
{
    if (!eq)
        return;
    eq->fb_gain_max = 0.0;
    eq->ff_only = false;
    eq->refit_base = 0.0;
    eq->refit_left = 0;
    eq->retime_hold = false;
    track_reset(eq);   /* the output changed under the detector */
}

int64_t v92_p3_eq_last_index(const v92_p3_eq_t *eq)
{
    return eq->start - eq->cfg.ntaps/2 + eq->zcount - 1 + (int64_t)llround(eq->tau);
}

double v92_p3_eq_sample(const v92_p3_eq_t *eq, int64_t index)
{
    if (index < 0 || index >= eq->written || index <= eq->written - V92_P3_EQ_HISTORY)
        return 0.0;
    return eq->x[index & HMASK];
}

double v92_p3_eq_fb_gain(const v92_p3_eq_t *eq)
{
    return eq ? fb_peak_gain(eq->fb, eq->cfg.nfb, eq->fb_scale) : 0.0;
}

bool v92_p3_eq_limit_feedback(v92_p3_eq_t *eq, double gmax,
                              double *before, double *after)
{
    double w[LS_MAX];
    double g;

    if (!eq)
        return false;
    eq->fb_gain_max = gmax > 0.0 ? gmax : 0.0;
    g = v92_p3_eq_fb_gain(eq);
    if (before)
        *before = g;
    if (after)
        *after = g;
    if (eq->fb_gain_max <= 0.0 || g <= eq->fb_gain_max || eq->ff_only
        || !eq->have_joint || eq->cfg.nfb <= 0 || !solve_fb_limited(eq, w))
        return false;
    memcpy(eq->taps, w, (size_t)eq->cfg.ntaps*sizeof(double));
    memcpy(eq->fb, w + eq->cfg.ntaps, (size_t)eq->cfg.nfb*sizeof(double));
    eq->refit_resid = joint_residual(eq, w);
    if (after)
        *after = v92_p3_eq_fb_gain(eq);
    return true;
}

void v92_p3_eq_set_pam4(v92_p3_eq_t *eq, bool pam4)
{
    eq->pam4 = pam4;
}

void v92_p3_eq_set_levels(v92_p3_eq_t *eq, const double *positive, int n)
{
    if (n < 0 || n > V92_P3_EQ_MAX_LEVELS || (n > 0 && !positive))
        n = 0;
    for (int j = 0; j < n; j++) {
        eq->levels[n - 1 - j] = -positive[j];
        eq->levels[n + j] = positive[j];
    }
    eq->nlevels = 2*n;
}

void v92_p3_eq_train_from(v92_p3_eq_t *eq, int64_t k0, int n)
{
    eq->gpa = 0;
    eq->ref_from = k0;
    eq->ref_until = k0 + n;
    for (int64_t k = k0; k < eq->k && k < k0 + n; k++)
        (void)reference_next(&eq->gpa);
    if (eq->ref_from < eq->k)
        eq->ref_from = eq->k;
    eq->agree_fill = eq->agree_pos = eq->agree_sum = 0;
    eq->hold = false;
}

void v92_p3_eq_reference(int8_t *ref, int n)
{
    uint32_t reg = 0;

    for (int k = 0; k < n; k++)
        ref[k] = (int8_t)reference_next(&reg);
}

int v92_p3_eq_agree_x10(const v92_p3_eq_t *eq)
{
    return eq->agree_fill ? eq->agree_sum*1000/eq->agree_fill : 0;
}

double v92_p3_eq_snr_db(const v92_p3_eq_t *eq)
{
    if (eq->post_seed_symbols == 0 || eq->post_seed_err2 <= 0.0)
        return 0.0;
    return 10.0*log10((double)eq->post_seed_symbols/eq->post_seed_err2);
}

double v92_p3_eq_post_seed_agreement(const v92_p3_eq_t *eq)
{
    return eq->post_seed_symbols
         ? (double)eq->post_seed_agree/(double)eq->post_seed_symbols : 0.0;
}

int v92_p3_eq_main_tap(const v92_p3_eq_t *eq)
{
    return eq->main_tap;
}

double v92_p3_eq_ppm(const v92_p3_eq_t *eq)
{
    return eq->freq*1e6;
}
