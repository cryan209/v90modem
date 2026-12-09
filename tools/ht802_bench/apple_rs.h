#define RS_TAPS 48
#define RS_HIST (RS_TAPS + 2)

/* Loop timing (V.34 §5.2, INFO0 bits 26:27 "synchronized to receive timing").
 * The codec's clock is free-running and is NOT the network's: measured at
 * -165 ppm against a Grandstream ATA and -163 against the VG224, where V.34
 * allows the transmitted symbol rate +/-0.01%.  So the ratios are L/M only
 * nominally: each resampler can be scaled by the codec's measured offset, and
 * the engine's 8 kHz grid then runs on the far end's clock in both directions.
 * Scaling every ratio by the same factor keeps the transmit ring balanced --
 * one device sample in still owes one device sample out -- so no sample is
 * ever dropped or inserted; only where the filter samples between inputs moves.
 *
 * 240 phases because it is divisible by 3, 5 and 6: the original 9600 ratios
 * land exactly on phases at zero clock offset. Native-9000 TX and non-zero
 * clock correction use linear interpolation between adjacent phases; at 240
 * phases that error is far below the -53 dB stopband. */
#define RS_NPH 240
#define RS_FRAC_BITS 24
#define RS_UNIT ((uint64_t)RS_NPH << RS_FRAC_BITS)   /* position units per input */

struct resamp {
    double h[RS_TAPS * RS_NPH + 1];     /* h[j*RS_NPH + p], p = phase */
    double hist[RS_HIST];
    long hn;                            /* input samples consumed */
    uint64_t pos;                       /* next output's input position, RS_UNIT per sample */
    uint64_t step;                      /* input samples per output, same units */
    uint64_t step_nominal;              /* M/L exactly */
};

static void rs_init(struct resamp *r, int L, int M)
{
    int n = RS_TAPS * RS_NPH;
    /* Cut at the lower of the two Nyquists, as before: 0.5/max(L,M) at the L*fs
     * rate is 0.5*min(1, L/M) cycles per input sample. */
    double fc = 0.5 * (L < M ? (double)L / M : 1.0) / RS_NPH;

    memset(r, 0, sizeof *r);
    /* Retain fractional phase units when L does not divide RS_NPH (9/8
     * native-9000 TX). Dividing before the shift changes the sample rate. */
    r->step_nominal = ((uint64_t)M * RS_UNIT + L/2) / L;
    r->step = r->step_nominal;
    for (int i = 0; i < n; i++) {
        double t = i - (n - 1) / 2.0;
        double x = 2.0 * M_PI * fc * t;
        double sinc = (fabs(x) < 1e-9) ? 1.0 : sin(x) / x;
        /* Hamming, so the stopband is about -53 dB -- ample against the 1126 Hz
         * of Nyquist margin 9600 leaves at the worst V.34 symbol rate. */
        double w = 0.54 - 0.46 * cos(2.0 * M_PI * i / (n - 1));
        r->h[i] = sinc * w;
    }
    /* Normalise EACH PHASE to unit DC gain.  One output touches one phase, so
     * normalising the whole prototype would leave every output a factor of the
     * phase count out -- and a gain error here presents as a level problem in
     * the modem, miles from its cause. */
    for (int p = 0; p < RS_NPH; p++) {
        double ps = 0;
        for (int j = 0; j < RS_TAPS; j++) ps += r->h[j * RS_NPH + p];
        if (fabs(ps) < 1e-12) ps = 1.0;
        for (int j = 0; j < RS_TAPS; j++) r->h[j * RS_NPH + p] /= ps;
    }
    r->h[n] = 0;   /* phase RS_NPH of the last tap: past the window, zero */
}

/* Scale input-samples-per-output by `factor`.  Takes effect at the next output,
 * from wherever the position already is, so the timeline stays continuous. */
static void rs_set_factor(struct resamp *r, double factor)
{
    r->step = (uint64_t)llround((double)r->step_nominal * factor);
}

/* Feed one input sample, emit however many outputs fall due (0, 1 or more). */
static int rs_put(struct resamp *r, double x, double *out, int max_out)
{
    int got = 0;

    for (int i = RS_HIST - 1; i > 0; i--) r->hist[i] = r->hist[i - 1];
    r->hist[0] = x;
    r->hn++;
    /* Emit while the next output's position is at or before the sample just
     * pushed.  One input can owe several outputs when upsampling. */
    for (;;) {
        long m = (long)(r->pos / RS_UNIT);
        uint64_t rem = r->pos % RS_UNIT;
        int p = (int)(rem >> RS_FRAC_BITS);
        double fr = (double)(rem & (((uint64_t)1 << RS_FRAC_BITS) - 1))
                    / (double)((uint64_t)1 << RS_FRAC_BITS);
        double acc = 0;

        if (m > r->hn - 1) break;
        if (got >= max_out) break;
        /* hist[0] is input n = hn-1, so input (m - j) is hist[hn-1-m+j].
         * Phase p+1 == RS_NPH is phase 0 one tap on, which the h[] layout
         * gives for free; it drops only tap 0 of that phase, a window tail. */
        for (int j = 0; j < RS_TAPS; j++) {
            int hi = (int)(r->hn - 1 - m) + j;
            const double *hp = &r->h[j * RS_NPH + p];
            if (hi < 0 || hi >= RS_HIST) continue;
            acc += (fr == 0.0 ? hp[0] : hp[0] + fr * (hp[1] - hp[0])) * r->hist[hi];
        }
        out[got++] = acc;
        r->pos += r->step;
    }
    return got;
}

static int16_t clip16(double v)
{
    if (v >  32767.0) return  32767;
    if (v < -32768.0) return -32768;
    return (int16_t)lrint(v);
}
