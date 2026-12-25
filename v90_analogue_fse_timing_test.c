/*
 * v90a_fse_take_timing() on a synthetic T/2 stream: the equaliser is trained by
 * least squares at one sampling phase and frozen, as V.90 data mode runs it;
 * the phase is then moved by a known amount and must be read back, sign and
 * size, and a steering loop of the caller's kind must hold a clock offset that
 * otherwise loses the constellation (V.34 5.2 loop timing).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "v90_analogue_fse.h"

#define SPAN 24
#define RING 4096
static double sym[RING];
static unsigned rng;
static int failures;

static double pulse(double t)       /* raised cosine, 25% excess, in symbols */
{
    const double a = 0.25;
    double d = 1.0 - 4.0*a*a*t*t;
    double s = (fabs(t) < 1e-9) ? 1.0 : sin(M_PI*t)/(M_PI*t);

    return (fabs(d) < 1e-6) ? M_PI/4.0*s : s*cos(M_PI*a*t)/d;
}

static double symbol(long k) { return k < 0 ? 0.0 : sym[k % RING]; }

static double level(void)
{
    rng = rng*1103515245u + 12345u;
    return (((rng >> 16) & 7) - 3.5)/2.0;      /* eight levels, 0.5 apart */
}

typedef struct { v90a_fse_t *f; long n; double late, slope; long made; } rig_t;

/* One symbol through the equaliser at the rig's present phase; returns whether
 * the nearest level is the symbol sent (`known`: decide with the truth). */
static int step(rig_t *r, int known)
{
    int right = 0;

    for (int h = 0; h < 2; h++) {
        double t = r->n/2.0 + r->late/2.0, x = 0.0, y;
        long c = (long) floor(t);
        int16_t v;

        while (r->made <= c + SPAN)
            sym[r->made++ % RING] = level();
        for (long k = c - SPAN; k <= c + SPAN; k++)
            x += symbol(k)*(pulse(t - k) + 0.2*pulse(t - k - 1.3));
        v = (int16_t) lrint(x*4000.0);
        r->n++;
        r->late += r->slope;
        if (v90a_fse_put(r->f, &v, 1, &y, 1) == 1) {
            /* The taps' centre: 32 taps, so the symbol 8 back. */
            double want = symbol((r->n - 1)/2 - 8);
            double d = floor(y*2.0)/2.0 + 0.25;

            if (d > 1.75) d = 1.75;
            if (d < -1.75) d = -1.75;
            right = fabs(d - want) < 1e-9;
            v90a_fse_decide(r->f, known ? want : d, known ? 0.0 : 0.25);
        }
    }
    return right;
}

static void check(int ok, const char *what)
{
    printf("%s: %s\n", ok ? "ok" : "FAIL", what);
    failures += !ok;
}

static void start(rig_t *r)
{
    static const double zero[32];

    *r = (rig_t) { v90a_fse_init(32, 0.0), 0, 0.0, 0.0, 0 };
    rng = 1;
    v90a_fse_set_feedback(r->f, 16);
    v90a_fse_set_taps(r->f, zero, 32, 0);
    v90a_fse_train_ls(r->f, 3000, 1, V90A_FSE_FROZEN);
    for (int i = 0; i < 3200; i++)
        step(r, 1);
    v90a_fse_clear_timing(r->f);
}

/* Symbols wrong in the last 8000 of `blocks` x 800 at a constant clock offset. */
static int drift(double ppm, int blocks, int steer, double *worst)
{
    rig_t r;
    double freq = 0.0, late, ok;
    int wrong = 0;

    start(&r);
    *worst = 0.0;
    for (int b = 0; b < blocks; b++) {
        for (int i = 0; i < 800; i++)
            wrong += !step(&r, 0) && b >= blocks - 10;
        if (v90a_fse_take_timing(r.f, 800, &late, &ok)  &&  steer) {
            freq -= 0.77*late;
            r.slope = (ppm + freq - 44.0*late)*1e-6;
        } else {
            r.slope = ppm*1e-6;
        }
        if (fabs(r.late) > *worst)
            *worst = fabs(r.late);
    }
    v90a_fse_free(r.f);
    return wrong;
}

int main(void)
{
    static const double shifts[] = { 0.0, 0.02, -0.02, 0.05, -0.05 };
    char msg[120];
    double late = 9.0, ok = 0.0, worst;
    rig_t r;
    int n;

    start(&r);
    check(v90a_fse_ls_solved(r.f) == 1  &&  v90a_fse_mode(r.f) == V90A_FSE_FROZEN,
          "trained once, then frozen");
    check(!v90a_fse_take_timing(r.f, 1, &late, &ok)  &&  late == 9.0,
          "no reading before any decision");
    for (int i = 0; i < 5; i++) {
        r.late = shifts[i];
        for (int k = 0; k < 40; k++)
            step(&r, 0);
        v90a_fse_clear_timing(r.f);
        for (int k = 0; k < 800; k++)
            step(&r, 0);
        n = v90a_fse_take_timing(r.f, 800, &late, &ok);
        snprintf(msg, sizeof(msg), "late %+.3f reads %+.4f, trusted %.3f", shifts[i], late, ok);
        check(n  &&  fabs(late - shifts[i]) < 0.25*fabs(shifts[i]) + 0.002  &&  ok > 0.99, msg);
    }
    v90a_fse_free(r.f);

    n = drift(5.0, 100, 0, &worst);
    snprintf(msg, sizeof(msg), "5 ppm unsteered loses symbols (%d of 8000 wrong)", n);
    check(n > 800, msg);
    n = drift(5.0, 100, 1, &worst);
    snprintf(msg, sizeof(msg), "5 ppm steered: %d wrong, never %.3f T/2 late", n, worst);
    check(n == 0  &&  worst < 0.15, msg);
    n = drift(-5.0, 100, 1, &worst);
    snprintf(msg, sizeof(msg), "-5 ppm steered: %d wrong, never %.3f T/2 late", n, worst);
    check(n == 0  &&  worst < 0.15, msg);
    return failures != 0;
}
