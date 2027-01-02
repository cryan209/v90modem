/*
 * v34_line_ec_test.c - the line echo canceller follows a moved bulk delay.
 *
 * Against the RasFinder's AudioCodes gateway the echo of our transmission
 * moved 45-85 ms later in the middle of a call, when a long media callback
 * held up our packets and the gateway re-centred its playout buffer; the
 * canceller, fitted once in Phase 3, then subtracted at the old delay and
 * shut the V.90 upstream eye (docs/v90_rasfinder_phase4.md, 2026-10-16).
 * This builds that situation from synthetic signals: an echo-only training
 * window, then a far-end signal 25 dB above the echo, and part way through
 * the echo moves by 400 samples.  It checks that
 *
 *   - the canceller moves its delay by exactly that much, within 2 s;
 *   - afterwards it cancels the echo again (residual >= 20 dB below it);
 *   - an echo that never moves is never moved, over 60 s;
 *   - a periodic transmission, whose correlation has an alias at every
 *     period, does not move it to a wrong delay.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "v34_line_ec.h"

#define FS          8000
#define BLOCK       160
#define TRAIN       12000
#define ECHO_TAPS   48
#define PEER_TAPS   63
#define L1          1900
#define L2          2300

static uint64_t rng_state = 0x9e3779b97f4a7c15ULL;

static double gauss(void)
{
    /* Box-Muller on a 64-bit LCG; deterministic across platforms. */
    double u1;
    double u2;

    rng_state = rng_state*6364136223846793005ULL + 1442695040888963407ULL;
    u1 = ((rng_state >> 11) + 1.0)/9007199254740993.0;
    rng_state = rng_state*6364136223846793005ULL + 1442695040888963407ULL;
    u2 = (rng_state >> 11)/9007199254740992.0;
    return sqrt(-2.0*log(u1))*cos(2.0*M_PI*u2);
}

static int16_t clip16(double v)
{
    if (v > 32767.0)
        return 32767;
    if (v < -32768.0)
        return -32768;
    return (int16_t) lrint(v);
}

typedef struct
{
    int total;          /* samples after training */
    int move_at;        /* sample (after training) the echo moves, or -1 */
    int period;         /* > 0: periodic transmission of this period */
    int shifts;
    int lag_change;
    int moved_after;    /* samples after move_at the canceller moved */
    double echo_rms;
    double residual_rms;  /* of (output - far end) after the move settles */
    int l1;             /* bulk delays before/after the move; 0 = L1/L2 */
    bool defer_fit;
    uint64_t pcm_hash;
    int l2;
} run_t;

static void run(run_t *r)
{
    static v34_line_ec_t ec;
    static int16_t tx_hist[1 << 20];
    double g[ECHO_TAPS];
    double peer_h[PEER_TAPS];
    double peer_mem[PEER_TAPS];
    double gnorm = 0.0;
    int16_t period_buf[4096];
    int n_total = TRAIN + r->total;
    int initial_lag = -1;
    double echo_pow = 0.0;
    double res_pow = 0.0;
    int res_n = 0;
    int echo_n = 0;

    rng_state = 0x9e3779b97f4a7c15ULL;
    v34_line_ec_reset(&ec);
    ec.defer_fit = r->defer_fit;
    r->pcm_hash = UINT64_C(14695981039346656037);
    memset(tx_hist, 0, sizeof(tx_hist));
    memset(peer_mem, 0, sizeof(peer_mem));
    /* A decaying echo response at -27 dB against the transmit level. */
    for (int k = 0;  k < ECHO_TAPS;  k++)
    {
        g[k] = gauss()*exp(-k/10.0);
        gnorm += g[k]*g[k];
    }
    for (int k = 0;  k < ECHO_TAPS;  k++)
        g[k] *= 0.045/sqrt(gnorm);
    /* The far end: 200-3400 Hz noise, windowed-sinc band-pass. */
    for (int k = 0;  k < PEER_TAPS;  k++)
    {
        double m = k - (PEER_TAPS - 1)/2.0;
        double hi = (m == 0.0)  ?  2.0*3400.0/FS  :  sin(2.0*M_PI*3400.0/FS*m)/(M_PI*m);
        double lo = (m == 0.0)  ?  2.0*200.0/FS  :  sin(2.0*M_PI*200.0/FS*m)/(M_PI*m);
        double w = 0.54 - 0.46*cos(2.0*M_PI*k/(PEER_TAPS - 1));

        peer_h[k] = (hi - lo)*w;
    }
    for (int i = 0;  i < (int) (sizeof(period_buf)/sizeof(period_buf[0]));  i++)
        period_buf[i] = clip16(4000.0*gauss());
    r->shifts = 0;
    r->moved_after = -1;
    for (int b = 0;  b < n_total;  b += BLOCK)
    {
        int16_t tx[BLOCK];
        int16_t rx[BLOCK];
        double peer[BLOCK];
        bool echo_only = b < TRAIN;

        for (int i = 0;  i < BLOCK;  i++)
        {
            int n = b + i;

            tx[i] = (r->period > 0)  ?  period_buf[n % r->period]  :  clip16(4000.0*gauss());
            tx_hist[n] = tx[i];
        }
        v34_line_ec_tx(&ec, tx, BLOCK);
        for (int i = 0;  i < BLOCK;  i++)
        {
            int n = b + i;
            int lag = (r->move_at >= 0  &&  n >= TRAIN + r->move_at)  ?  (r->l2 ? r->l2 : L2)  :  (r->l1 ? r->l1 : L1);
            double e = 0.0;
            double p = 0.0;

            for (int k = 0;  k < ECHO_TAPS;  k++)
            {
                int m = n - lag - k;

                if (m >= 0)
                    e += g[k]*tx_hist[m];
            }
            memmove(&peer_mem[1], &peer_mem[0], (PEER_TAPS - 1)*sizeof(peer_mem[0]));
            peer_mem[0] = echo_only  ?  0.0  :  4500.0*gauss();
            for (int k = 0;  k < PEER_TAPS;  k++)
                p += peer_h[k]*peer_mem[k];
            peer[i] = p;
            rx[i] = clip16(e + p);
            if (!echo_only)
            {
                echo_pow += e*e;
                echo_n++;
            }
        }
        {
            char log[256];
            int before = ec.shifts;

            ec.track = !echo_only;
            if (v34_line_ec_rx(&ec, rx, BLOCK, echo_only, log, sizeof(log))  &&  log[0])
                printf("    %6.2f s: %s\n", (double) (b - TRAIN)/FS, log);
            if (initial_lag < 0  &&  ec.fitted)
                initial_lag = ec.lag;
            if (ec.shifts != before  &&  r->moved_after < 0  &&  r->move_at >= 0)
                r->moved_after = b - TRAIN - r->move_at;
        }
        for (int i = 0; i < BLOCK; ++i)
        {
            r->pcm_hash ^= (uint16_t)rx[i];
            r->pcm_hash *= UINT64_C(1099511628211);
        }
        /* Residual echo: what is left once the far end is taken away, over
           the last 2 s of the run. */
        if (b >= n_total - 2*FS)
        {
            for (int i = 0;  i < BLOCK;  i++)
            {
                double d = rx[i] - peer[i];

                res_pow += d*d;
                res_n++;
            }
        }
    }
    r->shifts = ec.shifts;
    r->lag_change = ec.lag - initial_lag;
    r->echo_rms = sqrt(echo_pow/(echo_n ? echo_n : 1));
    r->residual_rms = sqrt(res_pow/(res_n ? res_n : 1));
    printf("    PCM hash %016llx\n", (unsigned long long)r->pcm_hash);
    v34_line_ec_reset(&ec);
#ifdef EMBEDDED_ADAPTIVE_WORKSPACE
    if (ec.track_workspace || ec.fit_tx)
        abort();
#endif
}

/* A direct bearer with no echo still attempts the fit. It must leave
   the received stream unchanged and release the deferred snapshot, even
   when the previous window was aborted mid-search. */
static int direct_abort_test(void)
{
    static v34_line_ec_t ec;
    int16_t tx[BLOCK], rx[BLOCK];
    char log[256];

    v34_line_ec_reset(&ec);
    ec.defer_fit = true;
    ec.tail_trim = 1200;
    ec.track = true;
    for (int window = 0; window < 2; ++window)
    {
        for (int b = 0; b < 40; ++b)
        {
            for (int i = 0; i < BLOCK; ++i)
            {
                tx[i] = clip16(4000.0*gauss());
                rx[i] = 0;
            }
            v34_line_ec_tx(&ec, tx, BLOCK);
            v34_line_ec_rx(&ec, rx, BLOCK, true, log, sizeof(log));
        }
        memset(rx, 0, sizeof(rx));
        v34_line_ec_tx(&ec, tx, BLOCK);
        v34_line_ec_rx(&ec, rx, BLOCK, false, log, sizeof(log));
        if (!ec.fit_pending)
            return 1;
#ifdef EMBEDDED_ADAPTIVE_WORKSPACE
        if (!ec.fit_tx || ec.track_workspace)
            return 1;
#endif
        if (!window)
            v34_line_ec_abort_window(&ec);
        else
        {
            for (int b = 0; b < 32; ++b)
            {
                int16_t expected[BLOCK];
                for (int i = 0; i < BLOCK; ++i)
                    expected[i] = rx[i] = clip16(3000.0*gauss());
                v34_line_ec_tx(&ec, tx, BLOCK);
                v34_line_ec_rx(&ec, rx, BLOCK, false, log, sizeof(log));
                if (memcmp(expected, rx, sizeof(rx)) != 0)
                    return 1;
            }
        }
        if (ec.fit_pending || ec.fitted)
            return 1;
#ifdef EMBEDDED_ADAPTIVE_WORKSPACE
        if (ec.fit_tx || ec.track_workspace)
            return 1;
#endif
    }
    v34_line_ec_reset(&ec);
    printf("direct bearer: abort and deferred no-echo fit passed\n");
    return 0;
}

int main(void)
{
    int failures = 0;
    run_t a = {.total = 10*FS, .move_at = 4*FS, .period = 0};
    run_t b = {.total = 60*FS, .move_at = -1, .period = 0};
    run_t c = {.total = 10*FS, .move_at = 4*FS, .period = 640};

    printf("moved echo (+%d samples at 4 s):\n", L2 - L1);
    run(&a);
    printf("  shifts %d, delay change %+d, moved %.2f s after the echo did, "
           "echo rms %.0f, residual %.1f (%.1f dB)\n",
           a.shifts, a.lag_change, a.moved_after/(double) FS, a.echo_rms,
           a.residual_rms, 20.0*log10(a.echo_rms/a.residual_rms));
    if (a.lag_change != L2 - L1  ||  a.moved_after < 0  ||  a.moved_after > 2*FS
        ||  20.0*log10(a.echo_rms/a.residual_rms) < 20.0)
    {
        printf("FAIL: the canceller did not follow the moved echo\n");
        failures++;
    }

    printf("echo that never moves (60 s):\n");
    run(&b);
    printf("  shifts %d, residual %.1f (%.1f dB)\n",
           b.shifts, b.residual_rms, 20.0*log10(b.echo_rms/b.residual_rms));
    if (b.shifts != 0)
    {
        printf("FAIL: a stationary echo was moved\n");
        failures++;
    }

    printf("periodic transmission (period 640), echo moved +%d:\n", L2 - L1);
    run(&c);
    printf("  shifts %d, delay change %+d\n", c.shifts, c.lag_change);
    if (c.lag_change != 0  &&  c.lag_change != L2 - L1)
    {
        printf("FAIL: moved to an alias of a periodic transmission\n");
        failures++;
    }

    /* A bulk delay shorter than the tracker's 1200-sample search range: the
       USR Courier's 1054.  Until 2026-11-18 every echo prediction here was
       made before the transmission it needs existed, read zeros and was
       kept, so the tracker correlated against nothing and moved on noise. */
    {
        run_t d = {.total = 10*FS, .move_at = 4*FS, .period = 0, .l1 = 1054, .l2 = 1454};
        run_t e = {.total = 60*FS, .move_at = -1, .period = 0, .l1 = 1054, .l2 = 1454};

        printf("short bulk delay (1054), echo moved +400 at 4 s:\n");
        run(&d);
        printf("  shifts %d, delay change %+d, moved %.2f s after the echo did\n",
               d.shifts, d.lag_change, d.moved_after/(double) FS);
        if (d.lag_change != 400  ||  d.moved_after < 0  ||  d.moved_after > 2*FS)
        {
            printf("FAIL: a short-delay echo move was not followed\n");
            failures++;
        }
        printf("short bulk delay (1054), never moves (60 s):\n");
        run(&e);
        printf("  shifts %d\n", e.shifts);
        if (e.shifts != 0)
        {
            printf("FAIL: a stationary short-delay echo was moved\n");
            failures++;
        }
    }

    {
        run_t f = {.total = 10*FS, .move_at = 4*FS, .period = 0,
                   .l1 = 1054, .l2 = 1454, .defer_fit = true};
        printf("deferred fit, short bulk delay, echo moved +400:\n");
        run(&f);
        if (f.lag_change != 400 || f.moved_after < 0 || f.moved_after > 2*FS)
            failures++;
    }
    failures += direct_abort_test();
    printf("%s\n", failures  ?  "v34_line_ec_test: FAILED"  :  "v34_line_ec_test: PASSED");
    return failures  ?  1  :  0;
}
