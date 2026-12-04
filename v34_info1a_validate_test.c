/* V.34 Tables 15 and 16: validate INFO1a fields and symbol-rate selections.
 * Includes the production v34rx.c so the static parser can be called after
 * the framing/CRC stage.  A rejected frame must change nothing and must not
 * set info1a_received; a defined one must still be accepted afterwards. */
#include "spandsp-master/src/v34rx.c"

#include <assert.h>

static void pack(uint8_t buf[], int pr, int apr, int md, int hi, int pe,
                 int rate, int a2c, int c2a)
{
    /* Table 16 field order, packed the way process_rx_info1a() reads it. */
    bitstream_state_t bs;
    uint8_t *p = buf;
    int fields[][2] = {{pr,3},{apr,3},{md,7},{hi,1},{pe,4},{rate,4},
                       {a2c,3},{c2a,3},{0,10}};

    memset(buf, 0, 25);
    bitstream_init(&bs, true);
    for (unsigned f = 0; f < sizeof(fields)/sizeof(fields[0]); f++)
        bitstream_put(&bs, &p, fields[f][0], fields[f][1]);
}

static int try_frame(v34_rx_state_t *s, int pe, int rate, int a2c, int c2a)
{
    uint8_t buf[25];

    pack(buf, 0, 0, 0, 0, pe, rate, a2c, c2a);
    return process_rx_info1a(s, &s->info1a, buf);
}

static void check_answer_rate_pair(int ceiling, int offered_baud, bool caller_may_tx_3429,
                                   int expected_c2a)
{
    int bps = ceiling == 3429 ? 33600 : 31200;
    v34_state_t *call = v34_init(NULL, ceiling, bps, true, true, NULL, NULL, NULL, NULL);
    v34_state_t *answer = v34_init(NULL, ceiling, bps, false, true, NULL, NULL, NULL, NULL);
    int16_t from_call[80];
    int16_t from_answer[80];

    assert(call && answer);
    v34_set_info0_max_baud_difference(call, 1);
    v34_set_info0_max_baud_difference(answer, 2);
    for (int block = 0; block < 600 && !answer->rx.info1c_received; block++)
    {
        int call_len = v34_tx(call, from_call, 80);
        int answer_len = v34_tx(answer, from_answer, 80);
        v34_rx(answer, from_call, call_len);
        v34_rx(call, from_answer, answer_len);
    }
    assert(answer->rx.info1c_received);
    assert(answer->rx.received_event == V34_EVENT_INFO1_OK);
    assert(answer->rx.far_capabilities.max_baud_rate_difference == 1);
    assert(answer->rx.local_info0_max_baud_difference == 2);
    for (int baud = V34_BAUD_RATE_2400; baud <= V34_BAUD_RATE_3429; baud++)
        assert(call->rx.local_info1c_usable[baud] ==
               (answer->rx.info1c.rate_data[baud].max_bit_rate > 0));

    /* Keep the measured probe and give the answerer one INFO1c row. */
    answer->rx.far_capabilities.rate_3429_allowed = caller_may_tx_3429;
    memset(answer->rx.info1c.rate_data, 0, sizeof(answer->rx.info1c.rate_data));
    answer->rx.info1c.rate_data[offered_baud].max_bit_rate =
        offered_baud == V34_BAUD_RATE_3429 ? 14 : 13;
    v34_tx(answer, from_answer, 80);
    if (expected_c2a < 0)
    {
        assert(v34_phase2_no_rate_pair(answer));
        assert(v34_get_tx_stage(answer) < V34_TX_STAGE_INFO1);
    }
    else
    {
        assert(!v34_phase2_no_rate_pair(answer));
        assert(v34_get_tx_stage(answer) == V34_TX_STAGE_INFO1);
        assert(answer->tx.info1a.baud_rate_a_to_c == offered_baud);
        assert(answer->tx.info1a.baud_rate_c_to_a == expected_c2a);
    }

    assert(v34_restart(answer, ceiling, bps, true) == 0);
    assert(!v34_phase2_no_rate_pair(answer));
    assert(answer->rx.local_info0_max_baud_difference == 2);
    v34_free(answer);
    v34_free(call);
}

static void check_diva_rate_selection(void)
{
    v34_state_t *call = v34_init(NULL, 3429, 33600, true, true, NULL, NULL, NULL, NULL);
    v34_rx_state_t *rx;
    info1a_t before;
    int baud_before;

    assert(call);
    rx = &call->rx;
    /* Reproduce the saved table rows: INFO1c offers only 3429;
       Diva INFO1a selects 2400 in both directions with N=10. */
    rx->local_info1c_usable[V34_BAUD_RATE_3429] = true;
    before = rx->info1a;
    baud_before = rx->baud_rate;
    assert(try_frame(rx, 0, 10, V34_BAUD_RATE_2400, V34_BAUD_RATE_2400) < 0);
    assert(!rx->info1a_received && rx->baud_rate == baud_before);
    assert(memcmp(&before, &rx->info1a, sizeof(before)) == 0);

    assert(try_frame(rx, 0, 14, V34_BAUD_RATE_3429, V34_BAUD_RATE_3429) == 0);
    assert(rx->info1a_received && rx->baud_rate == V34_BAUD_RATE_3429);

    assert(v34_restart(call, 3429, 33600, true) == 0);
    assert(!rx->local_info1c_usable[V34_BAUD_RATE_3429]);
    v34_free(call);
}

static void check_info1a_info0_limits(void)
{
    v34_state_t *call = v34_init(NULL, 3200, 31200, true, true, NULL, NULL, NULL, NULL);
    v34_rx_state_t *rx;

    assert(call);
    rx = &call->rx;
    rx->info0_received = true;
    rx->local_info1c_usable[V34_BAUD_RATE_3200] = true;
    rx->far_capabilities.max_baud_rate_difference = 5;
    assert(try_frame(rx, 0, 9, V34_BAUD_RATE_3200, V34_BAUD_RATE_3000) < 0);
    rx->local_info0_max_baud_difference = 5;
    rx->far_capabilities.max_baud_rate_difference = 0;
    assert(try_frame(rx, 0, 9, V34_BAUD_RATE_3200, V34_BAUD_RATE_3000) < 0);
    rx->far_capabilities.max_baud_rate_difference = 5;
    assert(try_frame(rx, 0, 9, V34_BAUD_RATE_3200, V34_BAUD_RATE_3429) < 0);
    assert(try_frame(rx, 0, 9, V34_BAUD_RATE_3200, V34_BAUD_RATE_2800) < 0);
    assert(!rx->info1a_received);
    assert(try_frame(rx, 0, 9, V34_BAUD_RATE_3200, V34_BAUD_RATE_3000) == 0);
    assert(rx->info1a_received);
    v34_free(call);
}

static void check_peer_3429_receive_only(void)
{
    v34_state_t *call = v34_init(NULL, 3429, 33600, true, true, NULL, NULL, NULL, NULL);
    v34_rx_state_t *rx;

    assert(call);
    rx = &call->rx;
    rx->info0_received = true;
    rx->local_info1c_usable[V34_BAUD_RATE_3200] = true;
    rx->local_info0_max_baud_difference = 1;
    rx->far_capabilities.max_baud_rate_difference = 1;
    rx->far_capabilities.support_baud_rate_low_carrier[V34_BAUD_RATE_3429] = true;
    rx->far_capabilities.support_baud_rate_high_carrier[V34_BAUD_RATE_3429] = true;
    /* INFO0a bit 14 allows the answerer to receive 3429. Its clear bit 19
       limits its own transmitter to a different rate. */
    assert(!rx->far_capabilities.rate_3429_allowed);
    assert(try_frame(rx, 0, 14, V34_BAUD_RATE_3200, V34_BAUD_RATE_3429) == 0);
    assert(rx->info1a_received && rx->baud_rate == V34_BAUD_RATE_3200);
    assert(rx->info1a.baud_rate_c_to_a == V34_BAUD_RATE_3429);
    v34_free(call);
}

static void check_probe_frequency_offset(void)
{
    v34_state_t *answer = v34_init(NULL, 3200, 31200, false, true, NULL, NULL, NULL, NULL);
    v34_rx_state_t *rx;

    assert(answer);
    rx = &answer->rx;
    for (int i = 1; i < 8; i++)
        rx->l1_l2_l1_empty[i] = 1500.0f;

    /* Table 17 probe with a 1052 Hz pilot. Block 10 has interference
       in the unoccupied 900 Hz bin and should be skipped. */
    for (int block = 8; block <= 12; block++)
    {
        rx->l1_l2_duration = block;
        for (int i = 0; i < LINE_PROBE_SAMPLES; i++)
        {
            double t = (block*LINE_PROBE_SAMPLES + i)/8000.0;
            float sample = 0.0f;

            for (int hz = 150; hz <= 3750; hz += 150)
            {
                if (hz != 900 && hz != 1200 && hz != 1800 && hz != 2400)
                    sample += 100.0f*cos(2*M_PI*(hz == 1050 ? 1052 : hz)*t);
            }
            if (block == 10)
                sample += 1000.0f*cos(2*M_PI*900*t);
            rx->dft_buffer[i].re = sample;
            rx->dft_buffer[i].im = 0.0f;
        }
        perform_l1_l2_analysis(rx);
    }
    assert(rx->l1_l2_gain_count == 4);
    assert(rx->l1_l2_1050_phase_step_count == 2);
    double offset_hz = rx->l1_l2_1050_phase_step_sum/(2*2*M_PI*0.020);
    assert(fabs(offset_hz - 2.0) < 0.05);
    v34_free(answer);
}

int main(void)
{
    v34_state_t *v = v34_init(NULL, 2400, 9600, true, true, NULL, NULL, NULL, NULL);
    v34_rx_state_t *rx;
    info1a_t before;

    assert(v);
    rx = &v->rx;
    rx->v90_mode = false;
    rx->info1a_received = false;
    rx->local_info1c_usable[V34_BAUD_RATE_3200] = true;

    before = rx->info1a;
    assert(try_frame(rx, 15, 15, 7, 7) < 0);            /* the all-ones frame */
    assert(!rx->info1a_received && memcmp(&before, &rx->info1a, sizeof(before)) == 0);
    assert(try_frame(rx, 3, 5, 6, 4) < 0);              /* a2c code 6 (V.90 PCM) in a plain frame */
    assert(try_frame(rx, 3, 5, 4, 7) < 0);              /* c2a undefined */
    assert(try_frame(rx, 11, 5, 4, 4) < 0);             /* pre-emphasis 11 */
    assert(try_frame(rx, 3, 15, 4, 4) < 0);             /* projected rate 15 */
    assert(!rx->info1a_received);
    assert(try_frame(rx, 3, 9, 4, 4) == 0);             /* a valid one still goes through */
    assert(rx->info1a_received && rx->info1a.baud_rate_a_to_c == 4);
    v34_free(v);
    check_diva_rate_selection();
    check_info1a_info0_limits();
    check_peer_3429_receive_only();
    check_probe_frequency_offset();
    check_answer_rate_pair(3200, V34_BAUD_RATE_3429, true, -1);
    check_answer_rate_pair(3200, V34_BAUD_RATE_3200, true, V34_BAUD_RATE_3200);
    check_answer_rate_pair(3429, V34_BAUD_RATE_3429, false, V34_BAUD_RATE_3200);
    puts("PASS: V.34 INFO1a validates received and transmitted selections");
    return 0;
}
