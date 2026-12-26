/* V.34 10.1.3.3: the J a duplex modem RECEIVES selects the constellation of
 * its own Phase 4 TRN, MP, MP' and E (10.1.3.2, 10.1.3.8, 10.1.3.9).  Includes
 * the production v34tx.c and calls the real static generators.  Generator
 * level only: our receiver has no 16-point Phase 4 path, so there is no
 * waveform loopback for it. Also checks Phase 2 transmitter wire contracts.
 */
#include "spandsp-master/src/v34tx.c"

#include <assert.h>
#include "spandsp-master/src/v34rx_internal.h"

static int count_primary_bit(void *user_data)
{
    ++*(int *)user_data;
    return 1;
}

static void check_low_rate_mapping_bit_count(void)
{
    const int baud[] = {3200, 3429};
    const int bits_per_data_frame[] = {192, 168}; /* Tables 7/8, 4800. */
    for (int row = 0; row < 2; row++)
    {
        int count = 0;
        int16_t frame[16];
        v34_state_t *s = v34_init(NULL, baud[row], 4800, true, false,
                                  count_primary_bit, &count, NULL, NULL);
        assert(s);
        assert(!v34_seed_tx_data(s, 2, V34_TRELLIS_16, 0, 1, NULL));
        for (int i = 0; i < s->tx.parms.p; i++)
            assert(v34_get_mapping_frame(&s->tx, frame) == 16);
        assert(count == bits_per_data_frame[row]);
        v34_free(s);
    }
}

static void check_hdx_source_mph_unused_fields(void)
{
    /* Table 23 note 2 applies to the primary source in either call role.
       Inspect serialized MPh, not just the intermediate offer structure. */
    for (int caller = 0; caller < 2; caller++)
    {
        v34_state_t *s = v34_init(NULL, 3429, 9600, caller, false,
                                  fake_get_bit, NULL, NULL, NULL);
        assert(s);
        v34_half_duplex_change_mode(s, V34_HALF_DUPLEX_SOURCE);
        s->rx.use_non_linear_encoder = true;
        s->rx.parms.expanded_shaping = true;
        prepare_mph(s);
        mph_sequence_tx(&s->tx, &s->tx.mph);
        for (int bit = 29; bit <= 32; bit++)
            assert(((s->tx.txbuf[bit >> 3] >> (bit & 7)) & 1) == 0);
        v34_half_duplex_change_mode(s, V34_HALF_DUPLEX_RECIPIENT);
        prepare_mph(s);
        mph_sequence_tx(&s->tx, &s->tx.mph);
        assert(((s->tx.txbuf[31 >> 3] >> (31 & 7)) & 1) == 1);
        assert(((s->tx.txbuf[32 >> 3] >> (32 & 7)) & 1) == 1);
        v34_free(s);
    }
}

static void check_hdx_pph_power(void)
{
    v34_state_t *s = v34_init(NULL, 3429, 9600, true, false,
                              fake_get_bit, NULL, NULL, NULL);
    assert(s);
    pph_baud_init(s);
    for (int i = 0; i < PPH_SYMBOLS; i++)
    {
        complex_sig_t x = get_pph_baud(s);
        double power = x.re*x.re + x.im*x.im;
        assert(fabs(power - TRAINING_AMP*TRAINING_AMP) < 0.001);
    }
    assert(s->tx.stage == V34_TX_STAGE_HDX_SECOND_ALT);
    v34_free(s);
}

static void check_hdx_primary_s_sequence(void)
{
    v34_state_t *s = v34_init(NULL, 3200, 9600, true, false,
                             fake_get_bit, NULL, NULL, NULL);
    assert(s);
    s->half_duplex_source = V34_HALF_DUPLEX_SOURCE;
    s->tx.half_duplex_state = V34_HALF_DUPLEX_PRIMARY_CHANNEL;
    hdx_primary_channel_enter(s);
    for (int i = 0; i < 224; i++)
    {
        complex_sig_t p = get_s_not_s_baud(s);
        assert(p.re == 0 && p.im == 0);
    }
    /* 10.1.3.7: Figure 5 point 0 (45 degrees) alternating with its 90
       degree CCW rotation for 128T, then the same pair rotated 180 degrees
       for 16T: 45,135 then 225,315 degrees, checked by angle so the test
       does not share the transmitter's table. */
    for (int i = 0; i < 144; i++)
    {
        complex_sig_t p = get_s_not_s_baud(s);
        double want = 45.0 + ((i & 1) ? 90.0 : 0.0) + (i < 128 ? 0.0 : 180.0);
        double got = atan2(p.im, p.re)*180.0/M_PI;
        double d = fmod(got - want + 720.0, 360.0);
        assert(d < 0.01 || d > 359.99);
        assert(fabs(p.re*p.re + p.im*p.im - TRAINING_AMP*TRAINING_AMP) < 0.01*TRAINING_AMP*TRAINING_AMP);
    }
    assert(s->tx.current_getbaud == get_pp_baud);
    v34_free(s);
}

static void check_hdx_control_burst_after_silence(void)
{
    v34_state_t *clean = v34_init(NULL, 3429, 9600, true, false,
                                 fake_get_bit, NULL, NULL, NULL);
    v34_state_t *dirty = v34_init(NULL, 3429, 9600, true, false,
                                 fake_get_bit, NULL, NULL, NULL);
    assert(clean && dirty);
    for (int i = 0; i < V34_TX_FILTER_STEPS; i++)
    {
        dirty->tx.rrc_filter_re[i] = 200.0f + i;
        dirty->tx.rrc_filter_im[i] = -300.0f - i;
    }
    dirty->tx.baud_phase = 6;
    dirty->tx.rrc_filter_step = V34_TX_FILTER_STEPS - 1;
    int16_t silence[560], a[600], b[600];
    v34_state_t *states[] = {clean, dirty};
    for (int i = 0; i < 2; i++)
    {
        states[i]->tx.tone_duration = 560;
        states[i]->tx.training_stage = 0;
        states[i]->tx.hdx_pph_after_silence = true;
        assert(tx_silence(states[i], silence, 560) == 560);
        assert(states[i]->tx.stage == V34_TX_STAGE_HDX_PPH);
        for (int j = 0; j < 560; j++)
            assert(silence[j] == 0);
    }
    assert(v34_tx(clean, a, 600) == 600);
    assert(v34_tx(dirty, b, 600) == 600);
    assert(memcmp(a, b, sizeof(a)) == 0);
    v34_free(clean);
    v34_free(dirty);
}

static bool on_16point_table(complex_sig_t p)
{
    for (int i = 0; i < 16; i++)
    {
        complex_sig_t expected = training_constellation_16[i];
        expected.re *= 0.316227766f;
        expected.im *= 0.316227766f;
        if (p.re == expected.re && p.im == expected.im)
            return true;
    }
    return false;
}

static int mp_bits_per_symbol(v34_state_t *s, int j, bool reneg)
{
    int before;

    s->rx.phase3_j_trn16 = j;
    s->tx.reneg_active = reneg;
    memset(&s->tx.mp, 0, sizeof(s->tx.mp));
    s->tx.mp.type = 0;
    s->tx.mp.bit_rate_a_to_c = 9600;
    s->tx.mp.bit_rate_c_to_a = 9600;
    s->tx.mp.signalling_rate_mask = 0x1FFF;
    s->tx.txbits = mp_sequence_tx(&s->tx, &s->tx.mp);
    s->tx.txptr = 0;
    before = s->tx.txptr;
    (void) get_mp_or_mph_baud(s);
    return s->tx.txptr - before;
}

/* V.34 §§9.7 and 10.1.3: the ESS's expanded 3200/31200 profile needs
   the constellation's mean power through the native B1 entry. The
   half_open8 transmit projection gives the reference energy and gain
   at the same nominal training RMS (docs/dmodem_interop.md). */
static void check_native_nonlinear_power(void)
{
    v34_state_t *s = v34_init(NULL, 3200, 31200, false, true,
                             fake_get_bit, NULL, NULL, NULL);

    assert(s);
    assert(!v34_seed_tx_data(s, 13, V34_TRELLIS_16, 1, 1, NULL));
    s->tx.negotiated_rates_valid = true;
    s->tx.negotiated_rate_c_to_a = 13;
    s->tx.negotiated_rate_a_to_c = 13;
    s->rx.last_rx_mp_valid = true;
    s->rx.last_rx_mp.expanded_shaping = 1;
    s->rx.last_rx_mp.use_non_linear_encoder = true;
    data_baud_init(s);
    assert(fabs(s->tx.nl_avg_energy - 673.08) < 0.5);
    assert(fabs(s->tx.data_symbol_scale - 0.15945) < 0.0001);
    v34_free(s);
}

/* Exercise the native data_baud_init(), not V.90's separate handover.
 * Clause 9.6.2's feedback uses raw x(n), 9.7 projects the output, and
 * 10.1.3.1 resets all precoding memory before every B1, including 11.6.
 * A second transmitter using the V.90 seam is an ordering/reset control;
 * the nonlinear equation below is evaluated independently as well. */
static void check_native_data_entry(int calling, int rate_n, int nonlinear, int stale_history)
{
    static const int16_t h[6] = {4096, -1024, -2048, 512, 1024, -256};
    v34_state_t *native = v34_init(NULL, 3200, rate_n*2400, calling, true,
                                  fake_get_bit, NULL, NULL, NULL);
    v34_state_t *control = v34_init(NULL, 3200, rate_n*2400, calling, true,
                                   fake_get_bit, NULL, NULL, NULL);
    v34_state_t *raw = v34_init(NULL, 3200, rate_n*2400, calling, true,
                               fake_get_bit, NULL, NULL, NULL);
    assert(native && control && raw);
    assert(!v34_seed_tx_data(native, rate_n, 0, nonlinear, 1, h));
    native->tx.negotiated_rates_valid = true;
    native->tx.negotiated_rate_c_to_a = rate_n;
    native->tx.negotiated_rate_a_to_c = rate_n;
    native->rx.last_rx_mp_valid = true;
    native->rx.last_rx_mp.expanded_shaping = 1;
    native->rx.last_rx_mp.use_non_linear_encoder = nonlinear;
    if (stale_history)
    {
        for (int i = 0; i < V34_XOFF + 8; i++)
        {
            native->tx.x[i].re = 1024 + 128*i;
            native->tx.x[i].im = -512 - 64*i;
        }
    }
    data_baud_init(native);
    assert(!v34_v90_begin_tx_data(control, rate_n, 0, nonlinear, 1, h));
    /* V.90 uses GPA in either role. Native V.34 uses GPC for the caller,
       GPA for the answerer (7-1/7-2); retain that directional distinction. */
    control->tx.scrambler_tap = native->tx.scrambler_tap;
    v34_normalise_data_symbol_scale(control, false);
    assert(!v34_seed_tx_data(raw, rate_n, 0, 0, 1, h));
    raw->tx.scrambler_tap = native->tx.scrambler_tap;
    for (int frame = 0; frame < raw->tx.parms.p; frame++)
    {
        int16_t x[16];
        assert(v34_get_mapping_frame_state(raw, x) == 16);
        for (int k = 0; k < 8; k++)
        {
            complex_sig_t a = get_data_baud(native);
            complex_sig_t b = get_data_baud(control);
            double re = x[2*k]/128.0;
            double im = x[2*k + 1]/128.0;
            double zeta = nonlinear
                        ? 0.3125*(re*re + im*im)/control->tx.nl_avg_energy : 0;
            double phi = 1 + zeta/6 + zeta*zeta/120;
            double expected_re = re*phi*control->tx.data_symbol_scale;
            double expected_im = im*phi*control->tx.data_symbol_scale;
            if (fabs(a.re - expected_re) > 1e-5
                || fabs(a.im - expected_im) > 1e-5)
            {
                fprintf(stderr, "native V.34 B1 FAIL calling=%d N=%d nonlinear=%d stale=%d "
                        "frame=%d symbol=%d got=(%g,%g) expected=(%g,%g)\n",
                        calling, rate_n, nonlinear, stale_history, frame, k,
                        (double)a.re, (double)a.im, expected_re, expected_im);
                abort();
            }
            assert(fabs(b.re - expected_re) < 1e-5);
            assert(fabs(b.im - expected_im) < 1e-5);
        }
    }
    v34_free(native);
    v34_free(control);
    v34_free(raw);
}

/* Spec oracles independent of the matching receiver: Figure 9 subset labels,
 * Figure 10 delay-register wiring, and 9.6.2's ties towards zero. */
static void check_spec_encoder(v34_state_t *s)
{
    static const int labels[4][4] = {
        {0, 7, 4, 3}, {5, 2, 1, 6}, {4, 3, 0, 7}, {1, 6, 5, 2}
    };
    for (int row = 0; row < 4; row++)
        for (int col = 0; col < 4; col++)
        {
            complexi16_t y = {2*col - 3, 2*row - 3};
            assert(get_binary_subset_label(&y) == labels[row][col]);
        }
    for (int state = 0; state < 16; state++)
        for (int input = 0; input < 16; input++)
        {
            int output = state & 1;
            int first = output;
            int second = ((state >> 3) & 1) ^ output ^ ((input >> 1) & 1);
            int third = ((state >> 2) & 1) ^ ((input >> 1) & 1);
            int fourth = ((state >> 1) & 1) ^ (input & 1);
            assert(v34_conv16_encode_table[state][input]
                   == (first << 3 | second << 2 | third << 1 | fourth));
        }
    memset(s->tx.x, 0, sizeof(s->tx.x));
    memset(s->tx.precoder_coeffs, 0, sizeof(s->tx.precoder_coeffs));
    s->tx.precoder_coeffs[0].re = 8192; /* exactly half, exercises round ties */
    s->tx.step_2d = 0;
    for (int value = -32767; value <= 32767; value++)
    {
        s->tx.x[V34_XOFF].re = value;
        complexi16_t p = precoder_tx_filter(&s->tx);
        assert(p.re == value/2); /* odd half-integers choose smaller magnitude */
        for (int wide = 0; wide <= 1; wide++)
        {
            int quantum = wide ? 512 : 256;
            int magnitude = abs(value);
            int index = magnitude/quantum;
            if (2*(magnitude % quantum) > quantum)
                index++;
            int expected = index*(wide ? 4 : 2)*(value < 0 ? -1 : 1);
            complexi16_t x = {value, 0};
            s->tx.parms.b = wide ? 56 : 55;
            assert(quantize_tx(&s->tx, &x).re == expected);
        }
    }
}

/* 10.1.3.9: "Prior to receiving the first MP sequence in Phase 4, the
   precoding coefficients are initialized to 0.  If a Type 0 sequence is
   received, the precoding coefficients are unaffected."  A peer may send MP1
   at startup and MP0 in an 11.6 renegotiation, opened by either end. */
static void check_reneg_keeps_precoder(void)
{
    int bits = 0;

    for (int answering = 0; answering <= 1; answering++)
    {
        v34_state_t *s = v34_init(NULL, 3429, 28800, false, true,
                                  count_primary_bit, &bits, NULL, NULL);
        assert(s);
        s->tx.precoder_coeffs[0].re = 597;
        s->tx.precoder_coeffs[2].im = 718;
        s->rx.last_rx_mp_valid = true;
        s->rx.stage = V34_RX_STAGE_DATA;
        assert((answering ? v34_answer_rate_renegotiation(s)
                          : v34_start_rate_renegotiation(s)) == 0);
        mp_or_mph_baud_init(s);
        assert(s->tx.precoder_coeffs[0].re == 597);
        assert(s->tx.precoder_coeffs[2].im == 718);
        /* Startup and an 11.5 retrain begin from zero. */
        s->tx.reneg_active = false;
        s->rx.last_rx_mp_valid = false;
        mp_or_mph_baud_init(s);
        assert(s->tx.precoder_coeffs[0].re == 0 && s->tx.precoder_coeffs[2].im == 0);
        v34_free(s);
    }
}

static void check_v90_nominal_power_declaration(void)
{
    /* Table 7/V.90: the nominal-power declaration must follow the selected
       transmit level, rather than a stale calibration from an older build. */
    const int power[] = {-6, -10, -14, -21};
    for (int law = 0; law < 2; law++)
    for (unsigned i = 0; i < sizeof(power)/sizeof(power[0]); i++)
    {
        v34_state_t *s = v34_init(NULL, 3200, 31200, false, true,
                                  NULL, NULL, NULL, NULL);
        assert(s);
        v34_set_v90_mode(s, law);
        v34_tx_power(s, (float) power[i]);
        assert(info0_sequence_tx(&s->tx, info0_max_baud_difference(&s->tx)) == 62);
        unsigned code = 0;
        for (int k = 0; k < 4; k++)
            code |= ((s->tx.txbuf[(29+k)/8] >> ((29+k)%8)) & 1) << k;
        assert(-6 - (int) code == power[i]);
        /* Check our own bearer output too: inverting the gain setter alone
           cannot establish Table 7's actual nominal transmit level. Tone B
           and L2 have nominal power (8.2.2/8.2.4 and 10.1.2.4/V.34).
           Exclude filter startup and the L1-to-L2 transition. */
        int16_t waveform[3200];
        initial_ab_not_ab_baud_init(s);
        assert(tx_cc_modulation(s, waveform, 1600) == 1600);
        for (int signal = 0; signal < 2; signal++)
        {
            if (signal)
            {
                l1_l2_signal_init(s);
                assert(tx_l1_l2(s, waveform, 3200) == 3200);
            }
            double energy = 0;
            int start = signal ? 1600 : 800;
            for (int k = start; k < start + 800; k++)
            {
                int sample = law ? alaw_to_linear(linear_to_alaw(waveform[k]))
                                 : ulaw_to_linear(linear_to_ulaw(waveform[k]));
                energy += (double) sample*sample;
            }
            double measured = DBM0_MAX_POWER + 10*log10(energy/800/(32768.0*32768.0));
            assert(fabs(measured - (-6 - (int) code)) < 0.25);
        }
        v34_free(s);
    }
    puts("PASS: Table 7/V.90 nominal power follows selected TX power in both laws");
}

static unsigned info_wire_crc(const int *bits, int count)
{
    unsigned crc = 0xFFFF;
    for (int i = 0; i < count; i++)
        crc = ((crc ^ bits[i]) & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
    return crc;
}

static int differential_bit(complex_sig_t previous, complex_sig_t point)
{
    return (double) previous.re*point.re + (double) previous.im*point.im < 0;
}

static void check_v90_info0_recovery_boundaries(void)
{
    /* 9.2.1.2.1: a repeated INFO0d is still a complete DPSK frame, whether
       it repeats again or completes the acknowledgement transaction. */
    for (int law = 0; law < 2; law++)
    for (int acknowledged = 0; acknowledged < 2; acknowledged++)
    {
        v34_state_t *s = v34_init(NULL, 3200, 31200, false, true,
                                  NULL, NULL, NULL, NULL);
        assert(s);
        v34_set_v90_mode(s, law);
        s->tx.info0_acknowledgement = true;
        s->rx.info0_acknowledgement = acknowledged;
        info0_baud_init(s);
        s->tx.stage = V34_TX_STAGE_INFO0_RETRY;
        complex_sig_t previous = s->tx.lastbit;
        for (int frame = 0; frame < (acknowledged ? 1 : 2); frame++)
        {
            int bits[62];
            for (int i = 0; i < 62; i++)
            {
                complex_sig_t point = get_info0_baud(s);
                bits[i] = differential_bit(previous, point);
                previous = point;
            }
            assert(info_wire_crc(bits + 12, 46) == 0);
            assert(bits[28] == 1);
            for (int i = 58; i < 62; i++) assert(bits[i] == 1);
        }
        assert((s->tx.current_getbaud == get_info0_baud) == !acknowledged);
        v34_free(s);
    }
    puts("PASS: INFO0d recovery preserves fill bits and differential history across repeats");
}

static void check_v90_info_wire_boundaries(void)
{
    for (int law = 0; law < 2; law++)
    for (int v92 = 0; v92 < 2; v92++)
    {
        v34_state_t *s = v34_init(NULL, 3200, 31200, false, true,
                                  NULL, NULL, NULL, NULL);
        assert(s);
        v34_set_v90_mode(s, law);
        /* V.90 8.2.3.1: one point at an arbitrary carrier phase precedes
           INFO0d, not 16 bauds of what the analogue modem hears as Tone B. */
        assert(s->tx.current_getbaud == get_transmission_preamble_baud);
        assert(s->tx.txbits == 1);
        /* V.92 9.3/Table 17 retains INFO1d's 109-bit framing. */
        s->tx.v92_info0_capable = v92 != 0;
        s->rx.info0_raw_26_27 = v92 ? 1 : 0;
        s->tx.v92_pcm_upstream_capable = v92 != 0;
        s->rx.info0_received = true;
        info0_baud_init(s);
        complex_sig_t previous = s->tx.lastbit;
        int bits[4*109];
        for (int i = 0; i < 62; i++)
        {
            complex_sig_t point = get_info0_baud(s);
            bits[i] = differential_bit(previous, point);
            previous = point;
        }
        assert(info_wire_crc(bits + 12, 46) == 0);
        for (int i = 58; i < 62; i++) assert(bits[i] == 1);

        /* V.90 9.2.1.1.8: silence follows INFO1d, so the first attempt is
           one sequence; each INFO1a timeout adds one to the next group
           (8.2.3.1 permits a group), up to four. */
        const int sync[] = {1,1,1,1,0,1,1,1,0,0,1,0};
        for (int retries = 0; retries < 5; retries++)
        {
        int copies = retries < 3 ? retries + 1 : 4;
        s->tx.v90_info1a_total_retries = retries;
        info1_baud_init(s);
        /* V.90 8.2.3.1: one arbitrary point precedes the whole group. */
        previous = get_info1_baud(s);
        int count = 0;
        while (s->tx.current_getbaud == get_info1_baud && count < 4*109)
        {
            complex_sig_t point = get_info1_baud(s);
            bits[count++] = differential_bit(previous, point);
            previous = point;
        }
        assert(count == copies*109 && s->tx.current_getbaud != get_info1_baud);
        for (int frame = 0; frame < copies; frame++)
        {
            const int *f = bits + frame*109;
            assert(memcmp(f, sync, sizeof(sync)) == 0);
            assert(info_wire_crc(f + 12, 93) == 0);
            for (int i = 105; i < 109; i++) assert(f[i] == 1);
            assert(memcmp(f, bits, 109*sizeof(*f)) == 0);
        }
        }
        v34_free(s);
    }
    puts("PASS: V.90/V.92 INFO0d final fill and contiguous 109-bit INFO1d groups in both laws");
}

static void check_k56_probe_window(void)
{
    /* V.34 10.1.2.4/11.2.1.2.6: the K56 common-startup probe must
       keep HSF's final timing-estimation window on L2, within the 550 ms
       bound. Check the real waveform, including the 6 dB L1/L2 transition. */
    v34_state_t *s = v34_init(NULL, 3200, 9600, false, true,
                              NULL, NULL, NULL, NULL);
    assert(s);
    assert(l2_cycles(s) == 20);
    v34_set_k56_phase2(s, true);
    int16_t probe[6400];
    l1_l2_signal_init(s);
    int count = tx_l1_l2(s, probe, 6400);
    /* The legacy generator reports the last written index on a stage
       transition. Allow that one-sample bookkeeping difference here. */
    assert(count >= 160*(8+27)-1 && count <= 160*(8+27));
    for (int i = 0; i < 160; i++)
        assert(abs(2*probe[8*160+i] - probe[i]) <= 1);
    v34_set_v90_mode(s, 0);
    assert(l2_cycles(s) == 15);
    v34_free(s);
    puts("PASS: K56 L2 covers the native timing window; V.34/V.90 durations unchanged");
}

static void check_k56_cc_tail_sample_boundary(void)
{
    /* V.34 11.2.1.2.5: ending the CC tail exactly at a block boundary
       must not create a short transmit block that the engine pads as silence. */
    const int chunks[] = {1, 7, 80, 160};
    int16_t expected[160], actual[160];
    for (unsigned i = 0; i < sizeof(chunks)/sizeof(chunks[0]); i++) {
        v34_state_t *s = v34_init(NULL, 3200, 9600, false, true,
                                  NULL, NULL, NULL, NULL);
        assert(s);
        v34_set_k56_phase2(s, true);
        s->tx.stage = V34_TX_STAGE_SECOND_A;
        l1_l2_signal_init(s);
        s->tx.k56_probe_cc_tail_samples = 1;
        assert(tx_cc_modulation(s, actual, chunks[i]) == chunks[i]);
        assert(s->tx.current_modulator == V34_MODULATION_L1_L2);
        v34_free(s);
        s = v34_init(NULL, 3200, 9600, false, true, NULL, NULL, NULL, NULL);
        assert(s);
        l1_l2_signal_init(s);
        assert(tx_l1_l2(s, expected, chunks[i]) == chunks[i]);
        assert(!memcmp(actual, expected, chunks[i]*sizeof(actual[0])));
        v34_free(s);
    }
    puts("PASS: K56 CC-to-L1 boundary fills every requested line sample");
}

static void check_l2_grade_uses_all_occupied_tones(void)
{
    const int weakened_hz[] = {750, 1050, 1650, 2250};
    v34_state_t *s = v34_init(NULL, 2400, 21600, true, true, NULL, NULL, NULL, NULL);
    int carrier;
    int pre_emphasis;

    assert(s);
    s->rx.l1_l2_gain_count = 1;
    /* V.34 §10.1.2.4/Table 17: the receive analyser reports gain
       only for transmitted probe tones. */
    for (int hz = 150; hz <= 3750; hz += 150)
    {
        if (hz != 900 && hz != 1200 && hz != 1800 && hz != 2400)
            s->rx.l1_l2_gain_sum[hz/150 - 1] = 1000.0f;
    }
    assert(v34_l2_probe_result(s, V34_BAUD_RATE_2400, &carrier, &pre_emphasis, 9) == 9);
    for (unsigned k = 0; k < sizeof(weakened_hz)/sizeof(weakened_hz[0]); k++)
    {
        int bin = weakened_hz[k]/150 - 1;

        s->rx.l1_l2_gain_sum[bin] = 10.0f;
        assert(v34_l2_probe_result(s, V34_BAUD_RATE_2400, &carrier, &pre_emphasis, 9) == 8);
        s->rx.l1_l2_gain_sum[bin] = 1000.0f;
    }
    v34_free(s);
}

static void check_invalid_info1c_rows(void)
{
    v34_state_t *s = v34_init(NULL, 3200, 31200, false, true, NULL, NULL, NULL, NULL);

    assert(s);
    s->rx.info1c_received = true;
    s->rx.l1_l2_gain_count = 1;
    for (int i = 0; i < 25; i++)
        s->rx.l1_l2_gain_sum[i] = 100.0f;

    s->rx.info1c.rate_data[V34_BAUD_RATE_3200].max_bit_rate = 13;
    s->rx.info1c.rate_data[V34_BAUD_RATE_3200].pre_emphasis = 15;
    assert(!prepare_info1a(s));
    s->rx.info1c.rate_data[V34_BAUD_RATE_3200].pre_emphasis = 0;
    s->rx.info1c.rate_data[V34_BAUD_RATE_3200].max_bit_rate = 15;
    assert(!prepare_info1a(s));
    s->rx.info1c.rate_data[V34_BAUD_RATE_3200].max_bit_rate = 13;
    assert(prepare_info1a(s));
    assert(s->tx.info1a.baud_rate_a_to_c == V34_BAUD_RATE_3200);
    v34_free(s);
}

static void check_v34_info1c_resend(void)
{
    v34_state_t *call = v34_init(NULL, 3200, 31200, true, true, NULL, NULL, NULL, NULL);
    v34_state_t *answer = v34_init(NULL, 3200, 31200, false, true, NULL, NULL, NULL, NULL);
    int16_t from_call[80], from_answer[80];
    int offers = 0;
    bool answer_sent_infomarksa = false;

    assert(call && answer);
    /* Send silence for the first INFO1c only, preserving the line clock.
       The answerer's actual waveform must prompt a successful retry. */
    for (int block = 0; block < 1000 && !call->rx.info1a_received; block++)
    {
        bool was_sending_info = call->tx.current_getbaud == get_info1_baud;
        int call_len = v34_tx(call, from_call, 80);
        bool sending_info = call->tx.current_getbaud == get_info1_baud;
        if (!was_sending_info && sending_info)
            offers++;
        if (offers == 1 && (was_sending_info || sending_info))
            memset(from_call, 0, call_len*sizeof(from_call[0]));
        int answer_len = v34_tx(answer, from_answer, 80);
        if (answer->tx.stage == V34_TX_STAGE_INFOMARKSA)
            answer_sent_infomarksa = true;
        v34_rx(answer, from_call, call_len);
        v34_rx(call, from_answer, answer_len);
    }
    assert(answer_sent_infomarksa && offers == 2);
    assert(answer->rx.info1c_received && call->rx.info1a_received);
    puts("PASS: V.34 recovers a lost INFO1c on INFOMARKSa");
    v34_free(answer);
    v34_free(call);
}

static void check_k56_info1a_mode_flags(void)
{
    /* V.34 Table 16 framing/CRC remains common; K56flex Draft 0.23 4.1
       startup uses HSF 1201efa0's mode/law interpretation of bits 40:49.
       Exercise the real INFO1 entry and serialized field with offsets that
       would otherwise disable K56 or advertise the wrong encoding law. */
    const int offsets[] = {-512, -1, 0, 4};
    for (unsigned i = 0; i < sizeof(offsets)/sizeof(offsets[0]); i++)
    {
        v34_state_t *s = v34_init(NULL, 3200, 9600, false, true,
                                  NULL, NULL, NULL, NULL);
        assert(s);
        if (offsets[i] != -512)
        {
            s->rx.l1_l2_1050_phase_step_count = 1;
            s->rx.l1_l2_1050_phase_step_sum =
                offsets[i]*0.02f*(2.0f*3.14159265f*0.020f);
        }
        /* Also disable on the same object: ordinary V.34 must resume
           transmitting the measured offset, with no sticky K56 flags. */
        for (int k56 = 1; k56 >= 0; k56--)
        {
            v34_set_k56_phase2(s, k56);
            if (!k56)
            {
                /* Plain V.34 needs a viable INFO1c row and a measured L2
                   profile before it can encode the frequency offset. */
                s->rx.info1c_received = true;
                s->rx.info1c.rate_data[V34_BAUD_RATE_2400].max_bit_rate = 4;
                s->rx.l1_l2_gain_count = 1;
                for (int tone = 0; tone < 25; tone++)
                    s->rx.l1_l2_gain_sum[tone] = 100.0f;
            }
            info1_baud_init(s);
            assert(s->tx.stage == V34_TX_STAGE_INFO1);
            int bits[70];
            for (int bit = 0; bit < 70; bit++)
                bits[bit] = (s->tx.txbuf[bit/8] >> (bit%8)) & 1;
            unsigned field = 0;
            for (int bit = 0; bit < 10; bit++)
                field |= bits[40 + bit] << bit;
            unsigned crc = 0xffff;
            for (int bit = 12; bit < 66; bit++)
                crc = ((crc ^ bits[bit]) & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
            assert(crc == 0);
            assert(field == (k56 ? 1u : (unsigned) offsets[i] & 0x3ff));
        }
        v34_free(s);
    }
    puts("PASS: K56 INFO1a declares mu-law mode independently of V.34 frequency offset");
}

int main(void)
{
    v34_state_t *s = v34_init(NULL, 2400, 9600, true, true, NULL, NULL, NULL, NULL);
    int symbols;

    assert(s);
    check_v34_info1c_resend();
    check_invalid_info1c_rows();
    check_l2_grade_uses_all_occupied_tones();
    check_k56_info1a_mode_flags();
    check_k56_cc_tail_sample_boundary();
    check_k56_probe_window();
    check_v90_nominal_power_declaration();
    check_v90_info_wire_boundaries();
    check_v90_info0_recovery_boundaries();
    /* Table 18's exact 16-point request was overridden as "nearly tied".
       Exercise the production classifier and the selected MP generator. */
    int distance;
    assert(v34_rx_j_classify(0x8990U, &distance) == 0 && distance == 0);
    assert(v34_rx_j_classify(0x89B0U, &distance) == 1 && distance == 0);
    assert(v34_rx_j_classify(0x899FU, &distance) == 2 && distance == 0);
    assert(mp_bits_per_symbol(s, v34_rx_j_classify(0x89B0U, &distance), false) == 4);
    assert(mp_bits_per_symbol(s, 0, false) == 2);      /* J asked for 4-point */
    assert(mp_bits_per_symbol(s, -1, false) == 2);     /* J never decoded */
    assert(mp_bits_per_symbol(s, 1, false) == 4);      /* J asked for 16-point */
    assert(mp_bits_per_symbol(s, 1, true) == 2);       /* 11.6 is four-point */

    /* Independently grade mean symbol energy, not just table membership. */
    double mean_energy = 0;
    s->rx.phase3_j_trn16 = 1;
    s->tx.reneg_active = false;
    for (int i = 0; i < 16; i++)
    {
        complex_sig_t p = phase4_training_point(s, i);
        mean_energy += p.re*p.re + p.im*p.im;
    }
    mean_energy /= 16;
    double nominal = TRAINING_SCALE(TRAINING_AMP);
    assert(fabs(mean_energy/(nominal*nominal) - 1.0) < 0.002);
    /* E: 20 bits = ten 4-point symbols or five 16-point ones, all on the
     * 16-point table when 16-point. */
    for (int j = 0; j <= 1; j++)
    {
        s->rx.phase3_j_trn16 = j;
        s->tx.reneg_active = false;
        s->tx.scramble_reg = 0;
        s->tx.diff = 0;
        e_baud_init(s);
        symbols = 0;
        while (s->tx.current_getbaud == get_e_baud  &&  symbols < 40)
        {
            complex_sig_t p = get_e_baud(s);

            symbols++;
            assert(j ? on_16point_table(p) : true);
        }
        assert(symbols == (j ? 5 : 10));
    }
    check_spec_encoder(s);
    v34_free(s);
    /* Table 22 bit 30 selects half-duplex Phase 3 TRN size. Grade the
     * actual generator over a long scrambled sequence: 10.2.3 requires
     * the same selected line power for either constellation. */
    v34_state_t *hdx = v34_init(NULL, 3429, 9600, true, false,
                               fake_get_bit, NULL, NULL, NULL);
    assert(hdx);
    for (int point16 = 0; point16 <= 1; point16++)
    {
        hdx->tx.stage = V34_TX_STAGE_TRN;
        hdx->tx.tone_duration = 0;
        hdx->tx.scramble_reg = 0;
        hdx->tx.infoh.trn16 = point16;
        hdx->rx.infoh.baud_rate = V34_BAUD_RATE_3429;
        hdx->rx.infoh.length_of_trn = 127;
        double energy = 0;
        for (int i = 0; i < 8192; i++)
        {
            complex_sig_t p = get_trn_baud(hdx);
            energy += p.re*p.re + p.im*p.im;
        }
        assert(fabs(energy/8192/(nominal*nominal) - 1.0) < 0.025);
    }
    v34_free(hdx);
    puts("PASS: half-duplex Phase 3 TRN preserves selected power in both constellations (10.2.3)");
    check_hdx_control_burst_after_silence();
    check_hdx_source_mph_unused_fields();
    check_hdx_pph_power();
    check_hdx_primary_s_sequence();
    check_low_rate_mapping_bit_count();
    check_native_nonlinear_power();
    check_reneg_keeps_precoder();
    puts("PASS: 11.6 keeps the startup precoder until an MP1 replaces it (10.1.3.9)");
    puts("PASS: 8.2/9.3.2 low-rate mapping consumes the normative bit count");
    puts("PASS: 10.2.4.5 PPh preserves nominal control-channel power");
    puts("PASS: Table 23 note 2 source MPh bits 29:32 are zero in both call roles");
    puts("PASS: 12.4.1.1 control burst cannot inherit primary pulse-shaper history");
    for (int calling = 0; calling <= 1; calling++)
        for (int rate_n = 5; rate_n <= 13; rate_n += 4)
            for (int nonlinear = 1; nonlinear >= 0; nonlinear--)
                for (int stale_history = 0; stale_history <= 1; stale_history++)
                    check_native_data_entry(calling, rate_n, nonlinear, stale_history);
    puts("PASS: Table 18 J classification selects 16-point and Phase 4 preserves nominal power");
    puts("PASS: V.34 Phase 4 MP/E constellation follows the received J");
    puts("PASS: native V.34 B1 resets precoder history and projects output (9.6.2/9.7/10.1.3.1)");
    puts("PASS: Figure 9/10 encoder and 9.6.2 rounding match independent spec oracles");
    return 0;
}
