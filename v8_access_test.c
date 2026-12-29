/* V.8 6.3/6.5, Tables 5/7: PCM role and network access are independent.
 * Exercise the production CM/JM serializer, including the zero-valued PSTN
 * category that is mandatory whenever PCM availability is present.
 * V.8 7.4: an answerer's JM carries the PCM category only when the received
 * CM did (an Agere offering V.34 alone read our digital-PCM octet as V.90). */
#include "spandsp-master/src/v8.c"
#include <stdio.h>

/* Exercise the real receive state machine with a validated CM already
 * latched: normal V.8 8.2.2 must start JM immediately, while an explicitly
 * selected SmartLink test line retains the legacy ANSam hold and CJ budget. */
static int jm_policy_test(const char *setting, int compat, int gateway)
{
    if (setting)
        setenv("ME_V8_SMARTLINK_COMPAT", setting, 1);
    else
        unsetenv("ME_V8_SMARTLINK_COMPAT");
    v8_parms_t p = {0};
    p.modem_connect_tone = MODEM_CONNECT_TONES_ANSAM_PR;
    p.v92 = -1;
    p.gateway_mode = gateway;
    p.jm_cm.call_function = V8_CALL_V_SERIES;
    p.jm_cm.modulations = V8_MOD_V90 | V8_MOD_V34;
    p.jm_cm.nsf = p.jm_cm.t66 = -1;
    v8_state_t *s = v8_init(NULL, false, &p, NULL, NULL);
    if (!s) return 1;
    s->got_cm_jm = true;
    const int block = 160;
    const int initial = milliseconds_to_samples(2600);
    s->negotiation_timer = initial;
    int16_t silence[160] = {0};
    v8_rx(s, silence, block);
    int ok;
    if (compat)
    {
        ok = s->state == V8_CM_WAIT && s->negotiation_timer == initial - block;
        while (s->negotiation_timer > milliseconds_to_samples(600)
               && s->state == V8_CM_WAIT)
            v8_rx(s, silence, block);
        ok &= s->state == V8_CM_WAIT;
        v8_rx(s, silence, block);
    }
    else
        ok = s->state != V8_CM_WAIT;
    ok &= s->state == (gateway ? V8_POST_CM_WAIT : V8_JM_ON);
    ok &= s->result.status == V8_STATUS_V8_OFFERED;
    if (!gateway)
        ok &= s->negotiation_timer == milliseconds_to_samples(compat ? 10000 : 5000);
    printf("%s JM policy %s gateway=%d\n", ok ? "PASS" : "FAIL",
           setting ? setting : "unset", gateway);
    v8_free(s);
    return !ok;
}

int main(void)
{
    int failures = 0;
    for (int gateway = 0; gateway <= 1; gateway++)
    {
        failures += jm_policy_test(NULL, 0, gateway);
        failures += jm_policy_test("0", 0, gateway);
        failures += jm_policy_test("1", 1, gateway);
        failures += jm_policy_test("unexpected", 0, gateway);
    }
    unsetenv("ME_V8_SMARTLINK_COMPAT");
    for (int caller = 0; caller <= 1; caller++)
    for (int pcm = 0; pcm <= 7; pcm++)
    for (int v90 = 0; v90 <= 1; v90++)
    for (int digital = 0; digital <= 1; digital++)
    for (int far_pcm = 0; far_pcm <= 1; far_pcm++)
    {
        v8_parms_t p = {0};
        p.modem_connect_tone = MODEM_CONNECT_TONES_ANSAM_PR;
        p.v92 = -1;
        p.jm_cm.call_function = V8_CALL_V_SERIES;
        p.jm_cm.modulations = V8_MOD_V34 | (v90 ? V8_MOD_V90 : 0);
        p.jm_cm.protocols = V8_PROTOCOL_LAPM_V42;
        p.jm_cm.pcm_modem_availability = pcm;
        p.jm_cm.pstn_access = digital ? V8_PSTN_ACCESS_DCE_ON_DIGITAL : 0;
        p.jm_cm.nsf = p.jm_cm.t66 = -1;
        v8_state_t *s = v8_init(NULL, caller, &p, NULL, NULL);
        if (!s) return 2;
        s->result.jm_cm = p.jm_cm;
        s->modulation_bytes = 3;
        s->far_pcm_category = far_pcm;
        int want_pcm = pcm && (caller || far_pcm);
        queue_flush(s->tx_queue);
        send_cm_jm(s);
        uint8_t bits[256];
        int n = queue_read(s->tx_queue, bits, sizeof(bits));
        int access_count = 0, pcm_count = 0, indicator_count = 0, ok = (n >= 20 && n % 10 == 0);
        for (int i = 10; i + 9 < n; i += 10)
        {
            unsigned value = 0;
            ok &= bits[i] == 0 && bits[i + 9] == 1;
            for (int k = 0; k < 8; k++) value |= (bits[i + 1 + k] & 1) << k;
            if ((value & 0x1f) == 0x05)
            {
                indicator_count++;
                ok &= !!(value & 0x20) == !!(v90 || (want_pcm && (pcm & V8_PSTN_PCM_MODEM_V91)));
            }
            if ((value & 0x1f) == V8_PSTN_ACCESS_TAG)
            {
                access_count++;
                ok &= value == (unsigned)((p.jm_cm.pstn_access << 5) | V8_PSTN_ACCESS_TAG);
            }
            if ((value & 0x1f) == V8_PCM_MODEM_AVAILABILITY_TAG)
            {
                pcm_count++;
                ok &= value == (unsigned)((pcm << 5) | V8_PCM_MODEM_AVAILABILITY_TAG);
            }
        }
        ok &= indicator_count == 1;
        ok &= access_count == ((want_pcm || digital) ? 1 : 0);
        ok &= pcm_count == (want_pcm ? 1 : 0);
        printf("%s %s PCM=%d V90=%d access=%s far CM PCM=%d\n", ok ? "PASS" : "FAIL",
               caller ? "CM" : "JM", pcm, v90, digital ? "digital" : "analogue", far_pcm);
        failures += !ok;
        v8_free(s);
    }
    return failures != 0;
}
