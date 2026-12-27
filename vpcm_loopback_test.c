/*
 * vpcm_loopback_test.c - Local PCM-modem self-test
 *
 * This harness is intended for the V.PCM modem family under a single
 * "vpcm" umbrella:
 *   - V.91 has a dedicated G.711 bearer/data-plane helper in v91.[ch]
 *   - V.90/V.92 startup should ultimately be driven by the SpanDSP-backed
 *     V.8/V.34/V.90 family code already present in the tree
 *
 * The current V.90/V.92 session coverage below is therefore a startup
 * contract/transport placeholder layered on top of shared PCM helpers.
 * It is useful for end-to-end harness work, but it is not a spec-faithful
 * replacement for the real V.90/V.92 Phase 2/3 engine.
 */

#include "v91.h"
#include "p3_demod.h"
#include "vpcm_call.h"
#include "vpcm_call_pair.h"
#include "vpcm_link.h"
#include "vpcm_v90_session.h"
#include "vpcm_v91_loopback.h"
#include "v90_cp_rx.h"
#include "v90_dil_rx.h"
#include "v90_dil_measure.h"
#include "v90_dil_presets.h"
#include "v92_cp_rx.h"
#include "v92_ja_decode.h"
#include "v92_phase4_decode.h"
#include "v92_trn2u.h"
#include "v92_upstream_data.h"
#include "v92_upstream_rx.h"

#include <spandsp.h>
#include <pjsua-lib/pjsua.h>
#include <pjmedia-codec/passthrough.h>
#include <pjmedia/frame.h>
#include <pjmedia/transport.h>
#include <pjmedia/rtp.h>
#include <pjmedia/stream.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <stdarg.h>
#include <errno.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>

#define TEST_PAYLOAD_LEN 4096
#define TEST_CHUNK_MAX    257
#define VPCM_CHUNK_SAMPLES 160
#define VPCM_V8_MAX_CHUNKS 1500

typedef enum {
    VPCM_PATH_ANALOG_G711 = 0,
    VPCM_PATH_PCM_G711 = 1
} vpcm_path_mode_t;

typedef struct {
    v91_law_t law;
    vpcm_path_mode_t mode;
} vpcm_channel_t;

typedef struct {
    bool seen;
    v8_parms_t result;
} vpcm_v8_result_t;

/*
 * Minimal V.34/V.90 stage and event enums copied from SpanDSP internals.
 * We intentionally avoid including the full private header tree here.
 */
enum vpcm_v34_rx_stages_e {
    V34_RX_STAGE_INFO0 = 1,
    V34_RX_STAGE_INFOH,
    V34_RX_STAGE_INFO1C,
    V34_RX_STAGE_INFO1A,
    V34_RX_STAGE_TONE_A,
    V34_RX_STAGE_TONE_B,
    V34_RX_STAGE_L1_L2,
    V34_RX_STAGE_CC,
    V34_RX_STAGE_PRIMARY_CHANNEL,
    V34_RX_STAGE_PHASE3_WAIT_S,
    V34_RX_STAGE_PHASE3_TRAINING,
    V34_RX_STAGE_PHASE3_DONE,
    V34_RX_STAGE_PHASE4_S,
    V34_RX_STAGE_PHASE4_S_BAR,
    V34_RX_STAGE_PHASE4_TRN,
    V34_RX_STAGE_PHASE4_MP,
    V34_RX_STAGE_DATA,
    V34_RX_STAGE_V90_CP
};

enum vpcm_v34_tx_stages_e {
    V34_TX_STAGE_INITIAL_PREAMBLE = 1,
    V34_TX_STAGE_INFO0,
    V34_TX_STAGE_INITIAL_A,
    V34_TX_STAGE_FIRST_A,
    V34_TX_STAGE_FIRST_NOT_A,
    V34_TX_STAGE_FIRST_NOT_A_REVERSAL_SEEN,
    V34_TX_STAGE_SECOND_A,
    V34_TX_STAGE_L1,
    V34_TX_STAGE_L2,
    V34_TX_STAGE_POST_L2_A,
    V34_TX_STAGE_POST_L2_NOT_A,
    V34_TX_STAGE_A_SILENCE,
    V34_TX_STAGE_PRE_INFO1_A,
    V34_TX_STAGE_INFOMARKSA,
    V34_TX_STAGE_V90_WAIT_TONE_A,
    V34_TX_STAGE_V90_WAIT_INFO1A,
    V34_TX_STAGE_V90_WAIT_RX_L2,
    V34_TX_STAGE_V90_WAIT_TONE_A_REV,
    V34_TX_STAGE_V90_B_REV_DELAY,
    V34_TX_STAGE_V90_B_REV_10MS,
    V34_TX_STAGE_V90_PHASE2_B,
    V34_TX_STAGE_V90_PHASE2_B_INFO0_SEEN,
    V34_TX_STAGE_V90_RETRAIN_SILENCE,
    V34_TX_STAGE_INFO1,
    V34_TX_STAGE_FIRST_B,
    V34_TX_STAGE_FIRST_B_INFO_SEEN,
    V34_TX_STAGE_FIRST_NOT_B_WAIT,
    V34_TX_STAGE_FIRST_NOT_B,
    V34_TX_STAGE_FIRST_B_SILENCE,
    V34_TX_STAGE_FIRST_B_POST_REVERSAL_SILENCE,
    V34_TX_STAGE_SECOND_B,
    V34_TX_STAGE_SECOND_B_WAIT,
    V34_TX_STAGE_SECOND_NOT_B,
    V34_TX_STAGE_INFO0_RETRY,
    V34_TX_STAGE_FIRST_S,
    V34_TX_STAGE_FIRST_NOT_S,
    V34_TX_STAGE_MD,
    V34_TX_STAGE_SECOND_S,
    V34_TX_STAGE_SECOND_NOT_S,
    V34_TX_STAGE_TRN,
    V34_TX_STAGE_J,
    V34_TX_STAGE_J_DASHED,
    V34_TX_STAGE_PHASE4_WAIT,
    V34_TX_STAGE_PHASE4_S,
    V34_TX_STAGE_PHASE4_NOT_S,
    V34_TX_STAGE_PHASE4_TRN,
    V34_TX_STAGE_MP
};

enum vpcm_v34_events_e {
    V34_EVENT_NONE = 0,
    V34_EVENT_TONE_SEEN,
    V34_EVENT_REVERSAL_1,
    V34_EVENT_REVERSAL_2,
    V34_EVENT_REVERSAL_3,
    V34_EVENT_INFO0_OK,
    V34_EVENT_INFO0_BAD,
    V34_EVENT_INFO1_OK,
    V34_EVENT_INFO1_BAD,
    V34_EVENT_INFOH_OK,
    V34_EVENT_INFOH_BAD,
    V34_EVENT_L2_SEEN,
    V34_EVENT_S,
    V34_EVENT_J,
    V34_EVENT_J_DASHED,
    V34_EVENT_PHASE4_TRN_READY,
    V34_EVENT_TRAINING_FAILED
};

static void vpcm_transport_robbed_bit_codewords(uint8_t *dst,
                                                const uint8_t *src,
                                                int len);
static size_t vpcm_link_copy_transform(uint8_t *dst,
                                       size_t dst_cap,
                                       const uint8_t *src,
                                       size_t src_len,
                                       void *user_data);
static size_t vpcm_link_robbed_bit_transform(uint8_t *dst,
                                             size_t dst_cap,
                                             const uint8_t *src,
                                             size_t src_len,
                                             void *user_data);
static bool vpcm_call_transfer_codewords(vpcm_call_t *src_call,
                                         vpcm_call_t *dst_call,
                                         const uint8_t *tx_codewords,
                                         int codeword_len,
                                         bool robbed_bit,
                                         uint8_t *rx_codewords,
                                         size_t scratch_cap);
static void vpcm_log_call_pair_state(const vpcm_call_pair_t *pair);
static void vpcm_log_call_pair_mode(const vpcm_call_pair_t *pair);
static void vpcm_log_call_pair_v91_state(const vpcm_call_pair_t *pair);
static void vpcm_log_call_pair_v91_chunk(const vpcm_call_pair_v91_chunk_t *chunk,
                                         void *user_data);
static bool run_v8_exchange(v91_law_t law,
                            const v8_parms_t *caller_parms,
                            const v8_parms_t *answer_parms,
                            vpcm_v8_result_t *caller_result,
                            vpcm_v8_result_t *answer_result,
                            vpcm_call_pair_t *call_pair);
static bool vpcm_record_call_simplex_g711(vpcm_call_pair_t *call_pair,
                                          v91_law_t law,
                                          bool caller_to_answerer,
                                          const uint8_t *tx_codewords,
                                          int codeword_len);
static bool vpcm_record_call_duplex_g711(vpcm_call_pair_t *call_pair,
                                         const uint8_t *caller_tx_codewords,
                                         const uint8_t *answerer_tx_codewords,
                                         int codeword_len);
static bool vpcm_v90_record_call_simplex_g711(void *user_data,
                                              v91_law_t law,
                                              bool digital_to_analogue,
                                              const uint8_t *tx_codewords,
                                              int codeword_len);
static bool vpcm_v90_record_call_duplex_g711(void *user_data,
                                             const uint8_t *digital_tx_codewords,
                                             const uint8_t *analogue_tx_codewords,
                                             int codeword_len);

static bool g_vpcm_verbose = false;
static bool g_vpcm_session_diag = false;
static bool g_vpcm_experimental_v90_info = false;
static bool g_vpcm_contract_path = false;
static bool g_vpcm_realtime = false;
static bool g_vpcm_compact_e2e = false;
static volatile sig_atomic_t g_vpcm_stop_requested = 0;

typedef enum {
    VPCM_TRANSPORT_LOOPBACK = 0,
    VPCM_TRANSPORT_PJ_SIP = 1
} vpcm_transport_backend_t;

typedef enum {
    VPCM_PJSIP_ROLE_CALLER = 0,
    VPCM_PJSIP_ROLE_ANSWERER = 1
} vpcm_pjsip_role_t;

static vpcm_transport_backend_t g_vpcm_transport_backend = VPCM_TRANSPORT_LOOPBACK;

typedef struct {
    pjsua_call_id call_id;
    pjsua_conf_port_id call_conf_port;
    vpcm_pjsip_role_t role;
    pjmedia_port *stream_port;
    pjmedia_transport *media_tp;
    bool stream_ready;
    bool media_tp_ready;
    bool call_confirmed;
    bool call_disconnected;
    bool media_ready;
    bool media_codec_checked;
    bool media_codec_ok;
    bool media_clock_wired;
    int disconnect_code;
    v91_law_t expected_law;
} vpcm_pjsip_runtime_t;

static vpcm_pjsip_runtime_t g_vpcm_pjsip_runtime;

typedef struct {
    bool initialized;
    bool failed;
    bool completed;
    bool v8_complete;
    bool data_started;
    bool data_mode_active;
    bool drain_logged;
    bool remote_data_logged;
    v91_law_t law;
    int packet_codewords_per_pull;
    int packets_per_second;
    int v91_codewords_per_packet;
    int v8_negotiation_timeout_packets;
    int post_v8_zero_preroll_packets;
    int drain_packets;
    int bytes_per_packet;
    int total_packets;
    int total_bytes;
    int total_codewords;
    int startup_tx_pkt;
    int data_tx_pkt;
    int v8_pkt_count;
    int v8_restart_count;
    int v8_rx_packets;
    int v8_rx_bytes;
    int tx_len;
    int rx_len;
    int rx_codewords;
    int drain_seen_packets;
    int last_v8_status;
    int startup_timeout_packets;
    int startup_pkt_count;
    int startup_rx_stage;
    int startup_remote_rx_len;
    int startup_local_tx_len;
    int startup_local_tx_pos;
    int startup_remote_total_len;
    int startup_stage_offsets[8];
    int startup_stage_lengths[8];
    uint8_t idle_codeword;
    uint64_t bit_errors;
    uint64_t bits_checked;
    uint8_t last_rx_pcm_sample[6];
    uint8_t last_rx_decoded_sample[6];
    uint8_t last_expected_sample[6];
    bool have_last_rx_pcm;
    bool have_last_rx_decoded;
    uint8_t *tx_data;
    uint8_t *expected_rx;
    uint8_t *rx_data;
    uint8_t *tx_codeword_stream;
    uint8_t *startup_local_stream;
    uint8_t *startup_remote_stream;
    uint8_t *startup_remote_rx_stream;
    vpcm_cp_frame_t cp;
    vpcm_cp_frame_t cp_ack;
    vpcm_cp_frame_t expected_remote_cp;
    v91_dil_desc_t default_dil;
    v91_state_t tx_state;
    v91_state_t rx_state;
    v8_parms_t v8_parms;
    v8_state_t *v8_state;
    vpcm_v8_result_t v8_result;
} vpcm_pjsip_modem_state_t;

static vpcm_pjsip_modem_state_t g_vpcm_pjsip_modem;
static pj_mutex_t *g_vpcm_pjsip_modem_lock;
static pj_pool_t *g_vpcm_pjsip_modem_pool;

typedef struct {
    pjmedia_port base;
    pj_pool_t *pool;
    pjmedia_port *downstream_port;
    unsigned payload_samples_per_frame;
    uint8_t tx_payload[320];
    uint8_t tx_ext_buf[1024];
    uint8_t rx_ext_buf[2048];
} vpcm_pjsip_passthrough_port_t;

static char g_vpcm_passthrough_port_marker;

typedef enum {
    VPCM_STARTUP_STAGE_PHASE1 = 0,
    VPCM_STARTUP_STAGE_EZ = 1,
    VPCM_STARTUP_STAGE_INFO = 2,
    VPCM_STARTUP_STAGE_STARTUP_DIL = 3,
    VPCM_STARTUP_STAGE_SCR = 4,
    VPCM_STARTUP_STAGE_CP = 5,
    VPCM_STARTUP_STAGE_ES = 6,
    VPCM_STARTUP_STAGE_B1 = 7,
    VPCM_STARTUP_STAGE_COUNT = 8
} vpcm_startup_stage_t;

static void vpcm_log(const char *fmt, ...);
static void vpcm_log_e2e_phase(const char *phase, const char *fmt, ...);
static void fill_pattern(uint8_t *buf, int len, uint32_t seed);
static bool expect_equal(const char *label,
                         const uint8_t *expected,
                         const uint8_t *actual,
                         int len);
static void vpcm_log_data_sample(const uint8_t *data_tx,
                                 int data_tx_len,
                                 const uint8_t *pcm_tx,
                                 int pcm_tx_len,
                                 const uint8_t *remote_pcm_rx,
                                 int remote_pcm_rx_len,
                                 const uint8_t *remote_data_rx,
                                 int remote_data_rx_len);
static void vpcm_log_data_sample_named(const char *h1,
                                       const char *h2,
                                       const char *h3,
                                       const char *h4,
                                       const uint8_t *data_tx,
                                       int data_tx_len,
                                       const uint8_t *pcm_tx,
                                       int pcm_tx_len,
                                       const uint8_t *remote_pcm_rx,
                                       int remote_pcm_rx_len,
                                       const uint8_t *remote_data_rx,
                                       int remote_data_rx_len);
static void vpcm_bytes_to_hex(char *out, size_t out_len, const uint8_t *buf, int len);
static uint64_t vpcm_count_bit_errors(const uint8_t *a, const uint8_t *b, int len);
static bool test_vpcm_cp_robbed_bit_safe_profile(void);
static bool test_v90_dil_generation_matches_section_8_4_1(v91_law_t law);
static bool test_v90_dil_rx_roundtrip(v91_law_t law);
static bool test_v90_smartlink_dil_profile(void);
static bool test_v90_phase3_raw_codeword_parity(v91_law_t law);
static bool test_v90_jd_resync_request(v91_law_t law);
static bool test_v90_startup_contract_failure_cleanup(void);
static bool test_v90_data_codeword_state(v91_law_t law);
static bool test_v90_strict_receiver_events(v91_law_t law);
static bool test_v90_shaped_phase4(v91_law_t law);
static bool test_v90_codec_output_constellation_mapping(void);
static bool test_v90_smartlink_dummy_cpt_repair(void);
static bool test_v90_strict_cp_bitstream_receiver(v91_law_t law);
static bool test_v90_cp_short_fill_back_to_back(void);
static bool test_v90_v34_rx_stage_isolation(void);
static bool test_v90_v90cp_upstream_data_reconfiguration(void);
static bool test_v90_upstream_t3_b1_acquisition(void);
static bool test_v90_upstream_t3_resync_request(void);
static bool test_v90_adaptive_ja_acceptance(void);
static bool test_v90_negotiated_data_rates(v91_law_t law);
static bool test_v90_spectral_shaping(v91_law_t law);
static bool test_v92_suvd_codec_and_phase4(void);
static bool test_v92_phase3_transitions(void);
static bool test_v92_native_cpu_receiver(void);
static bool run_vpcm_session_suite(void);
static bool run_vpcm_primitive_suite(void);

static void vpcm_test_put_bit(uint8_t *buf, int pos, int bit)
{
    uint8_t mask = (uint8_t) (1U << (pos % 8));

    if (bit)
        buf[pos / 8] |= mask;
    else
        buf[pos / 8] &= (uint8_t) ~mask;
}

static int vpcm_test_get_bit(const uint8_t *buf, int pos)
{
    return (int) ((buf[pos / 8] >> (pos % 8)) & 1U);
}

static void vpcm_test_put_bits_le(uint8_t *buf, int *bit_pos, uint32_t value, int n)
{
    int i;

    for (i = 0; i < n; i++)
        vpcm_test_put_bit(buf, (*bit_pos)++, (int) ((value >> i) & 1U));
}

static uint16_t vpcm_test_crc16_bits(const uint8_t *bits, int bit_count)
{
    uint16_t crc = 0xFFFFu;
    int i;

    for (i = 0; i < bit_count; i++) {
        int b = vpcm_test_get_bit(bits, i);

        if (i < 18 || i == 34 || (i >= 51 && ((i - 51) % 17) == 0))
            continue;
        if (((int)crc ^ b) & 1)
            crc = (uint16_t)((crc >> 1) ^ 0x8408u);
        else
            crc = (uint16_t)(crc >> 1);
    }
    return crc;
}

static bool vpcm_build_v92_table20_bits(const v90_dil_desc_t *desc,
                                        uint16_t rate_mask_lo,
                                        uint16_t rate_mask_hi,
                                        uint8_t *buf,
                                        int buf_len,
                                        int *bit_len_out)
{
    uint8_t v90_bits[512];
    int bit_pos;
    int alpha;
    int beta;
    int crc_start;
    uint16_t crc;

    if (!desc || !buf || buf_len <= 0)
        return false;
    if (!v90_build_dil_descriptor_bits(v90_bits, (int) sizeof(v90_bits), NULL, desc))
        return false;

    memset(buf, 0, (size_t) buf_len);
    alpha = ((int)desc->lsp + 15) / 16 * 17;
    beta = alpha + (((int)desc->ltp + 15) / 16) * 17;
    crc_start = 187 + beta + (((int)desc->n + 1) / 2) * 17;
    bit_pos = crc_start + 1; /* copy through the V.90 CRC start bit */
    if (((bit_pos + 52 + 11) + 7) / 8 > buf_len)
        return false;
    memcpy(buf, v90_bits, (size_t) ((bit_pos + 7) / 8));
    vpcm_test_put_bits_le(buf, &bit_pos, rate_mask_lo, 16);
    vpcm_test_put_bits_le(buf, &bit_pos, 0, 1);
    vpcm_test_put_bits_le(buf, &bit_pos, rate_mask_hi & 0x0007u, 16);
    crc = vpcm_test_crc16_bits(buf, bit_pos);
    vpcm_test_put_bits_le(buf, &bit_pos, 0, 1);
    vpcm_test_put_bits_le(buf, &bit_pos, crc, 16);
    vpcm_test_put_bits_le(buf, &bit_pos, 0, 1);
    while ((bit_pos % 12) != 0)
        vpcm_test_put_bits_le(buf, &bit_pos, 0, 1);
    if (bit_len_out)
        *bit_len_out = bit_pos;
    return true;
}

static void vpcm_test_init_default_ja_profile(v90_dil_desc_t *desc)
{
    static const uint8_t clean_training_offsets[8] = {2, 4, 6, 8, 10, 12, 14, 15};
    static const uint16_t clean_sp_bits = 0x0A6DU;
    static const uint16_t clean_tp_bits = 0x0DB7U;
    int i;

    if (!desc)
        return;

    memset(desc, 0, sizeof(*desc));
    desc->n = 125;
    desc->lsp = 12;
    desc->ltp = 12;
    for (i = 0; i < 12; i++) {
        desc->sp[i] = (uint8_t) ((clean_sp_bits >> i) & 1U);
        desc->tp[i] = (uint8_t) ((clean_tp_bits >> i) & 1U);
    }
    for (i = 0; i < 8; i++) {
        desc->h[i] = 1;
        desc->ref[i] = (uint8_t) ((i << 4) | 1);
    }
    for (i = 0; i < desc->n; i++) {
        int uchord = i % 8;
        int variant = (i / 8) % 8;

        desc->train_u[i] = (uint8_t) ((uchord << 4) | clean_training_offsets[variant]);
    }
}

static int vpcm_test_dil_uchord_index(int training_ucode)
{
    int idx = training_ucode >> 4;

    if (idx < 0)
        idx = 0;
    if (idx > 7)
        idx = 7;
    return idx;
}

static int vpcm_test_dil_cycle_len(const v90_dil_desc_t *desc)
{
    int total = 0;

    if (!desc)
        return 0;
    for (int seg = 0; seg < desc->n; seg++) {
        int training_ucode = desc->train_u[seg] & 0x7F;
        int uchord_idx = vpcm_test_dil_uchord_index(training_ucode);
        total += ((int) (desc->h[uchord_idx] & 0x7F) + 1) * 6;
    }
    return total;
}

static bool test_v90_smartlink_dil_profile(void)
{
    v90_dil_desc_t desc;
    v90_dil_desc_t reparsed;
    uint8_t packed[256];
    int bit_len = 0;

    memset(&desc, 0, sizeof(desc));
    memset(&reparsed, 0, sizeof(reparsed));
    if (!v90_dil_load_smartlink_adi_qc(&desc)) {
        fprintf(stderr, "SmartLink ADI-QC DIL profile did not pass strict parsing\n");
        return false;
    }
    if (desc.n != 144 || desc.lsp != 120 || desc.ltp != 120
        || v90_dil_cycle_len(&desc) != 32280) {
        fprintf(stderr,
                "SmartLink ADI-QC DIL profile mismatch: N=%u LSP=%u LTP=%u cycle=%d\n",
                (unsigned)desc.n, (unsigned)desc.lsp, (unsigned)desc.ltp,
                v90_dil_cycle_len(&desc));
        return false;
    }
    if (!v90_build_dil_descriptor_bits(packed, sizeof(packed), &bit_len, &desc)
        || bit_len != 1702
        || !v90_parse_dil_descriptor(&reparsed, packed, bit_len)
        || memcmp(&desc, &reparsed, sizeof(desc)) != 0) {
        fprintf(stderr, "SmartLink ADI-QC DIL profile did not round-trip\n");
        return false;
    }

    vpcm_log("PASS: SmartLink ADI-QC DIL fallback (N=144, cycle=32280 symbols)");

    memset(&desc, 0, sizeof(desc));
    if (!v90_dil_load_smartlink_adi(&desc)
        || desc.n != 144 || desc.lsp != 60 || desc.ltp != 60
        || v90_dil_cycle_len(&desc) != 16140) {
        fprintf(stderr,
                "SmartLink ADI DIL profile mismatch: N=%u LSP=%u LTP=%u cycle=%d\n",
                (unsigned)desc.n, (unsigned)desc.lsp, (unsigned)desc.ltp,
                v90_dil_cycle_len(&desc));
        return false;
    }
    vpcm_log("PASS: SmartLink ADI DIL fallback (N=144, cycle=16140 symbols)");
    return true;
}

static bool test_v90_dil_generation_matches_section_8_4_1(v91_law_t law)
{
    v90_dil_desc_t profile;
    v90_state_t *tx = NULL;
    int cycle_len;
    int16_t *expected = NULL;
    int16_t *actual = NULL;
    int pos = 0;
    int phase_spin = 0;
    int post_s_spin = 0;
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    int16_t throwaway;

    vpcm_log("Test: V.90 DIL generation matches 8.4.1 (%s)", law_name);

    vpcm_test_init_default_ja_profile(&profile);
    cycle_len = vpcm_test_dil_cycle_len(&profile);
    if (cycle_len <= 0) {
        fprintf(stderr, "8.4.1 DIL test computed invalid cycle length %d\n", cycle_len);
        return false;
    }

    expected = (int16_t *) calloc((size_t) cycle_len, sizeof(*expected));
    actual = (int16_t *) calloc((size_t) cycle_len, sizeof(*actual));
    tx = v90_init_data_pump(v90_law);
    if (!expected || !actual || !tx) {
        fprintf(stderr, "8.4.1 DIL test allocation/init failed\n");
        free(expected);
        free(actual);
        if (tx)
            v90_free(tx);
        return false;
    }

    for (int seg = 0; seg < profile.n; seg++) {
        int training_ucode = profile.train_u[seg] & 0x7F;
        int uchord_idx = vpcm_test_dil_uchord_index(training_ucode);
        int ref_u = profile.ref[uchord_idx] & 0x7F;
        int seg_len = ((int) (profile.h[uchord_idx] & 0x7F) + 1) * 6;

        for (int sym = 0; sym < seg_len; sym++) {
            int sp_bit = profile.sp[sym % profile.lsp] ? 1 : 0;
            int tp_bit = profile.tp[sym % profile.ltp] ? 1 : 0;
            int ucode = tp_bit ? training_ucode : ref_u;
            uint8_t codeword = v91_ucode_to_codeword(law, ucode, sp_bit != 0);

            expected[pos++] = v91_codeword_to_linear(law, codeword);
        }
    }
    if (pos != cycle_len) {
        fprintf(stderr, "8.4.1 DIL test generated %d expected samples, wanted %d\n", pos, cycle_len);
        free(expected);
        free(actual);
        v90_free(tx);
        return false;
    }

    v90_start_phase3(tx, 66);
    v90_set_dil_descriptor(tx, &profile);
    /* Phase 3 is entered in WAIT_JA.  Model the analogue modem's Ja before
       expecting the digital transmitter to send Sd through Jd. */
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_J)) {
        fprintf(stderr, "8.4.1 DIL test could not accept Ja\n");
        free(expected);
        free(actual);
        v90_free(tx);
        return false;
    }

    /* Bound this on the SPEC's ceiling, not on the current default: §9.3.1.4
     * allows TRN1d up to 4000 ms = 32000T, and Sd+S-bar-d is another 432T, so
     * 40000 clears any legal setting.  A bound tied to the default silently
     * becomes a failing test the next time the default moves. */
    while (v90_get_tx_phase(tx) != V90_TX_JD && phase_spin < 40000) {
        v90_phase3_tx(tx, &throwaway, 1);
        phase_spin++;
    }
    if (v90_get_tx_phase(tx) != V90_TX_JD) {
        fprintf(stderr, "8.4.1 DIL test never reached Jd phase (phase=%d after %d samples)\n",
                (int) v90_get_tx_phase(tx), phase_spin);
        free(expected);
        free(actual);
        v90_free(tx);
        return false;
    }

    v90_notify_s_detected(tx);
    while (v90_get_tx_phase(tx) != V90_TX_DIL && post_s_spin < 2048) {
        v90_phase3_tx(tx, &throwaway, 1);
        post_s_spin++;
    }
    if (v90_get_tx_phase(tx) != V90_TX_DIL) {
        fprintf(stderr, "8.4.1 DIL test never reached DIL phase (phase=%d after S and %d samples)\n",
                (int) v90_get_tx_phase(tx), post_s_spin);
        free(expected);
        free(actual);
        v90_free(tx);
        return false;
    }

    v90_phase3_tx(tx, actual, cycle_len);
    for (int i = 0; i < cycle_len; i++) {
        if (actual[i] != expected[i]) {
            fprintf(stderr,
                    "8.4.1 DIL mismatch at sample %d: expected=%d actual=%d\n",
                    i, expected[i], actual[i]);
            free(expected);
            free(actual);
            v90_free(tx);
            return false;
        }
    }

    vpcm_log("PASS: V.90 DIL generation matches 8.4.1 (%s, cycle=%d samples)",
             law_name, cycle_len);
    free(expected);
    free(actual);
    v90_free(tx);
    return true;
}

/* True when a DIL of `sent` symbols ends on a DIL-segment boundary (§8.4.1). */
static bool vpcm_test_dil_on_segment_boundary(const v90_dil_desc_t *desc,
                                              int cycle_len, int sent)
{
    int pos = sent % cycle_len;
    int edge = 0;

    if (pos == 0)
        return true;
    for (int seg = 0; seg < desc->n; seg++) {
        int uchord_idx = vpcm_test_dil_uchord_index(desc->train_u[seg] & 0x7F);

        edge += ((int) (desc->h[uchord_idx] & 0x7F) + 1) * 6;
        if (edge == pos)
            return true;
    }
    return false;
}

/*
 * V.90 §8.4.1 / §9.3.1.6: "The entire sequence ... is repeated until either
 * the analogue modem causes it to be terminated or a timeout occurs.  The
 * sequence shall be terminated on a DIL-segment boundary."
 *
 * Three endings: the S of §9.3.2.10 after the first cycle (the current
 * segment is completed), no S at all (5000 ms from §9.3.2.10 plus the
 * allowance in v90_dil_timeout_symbols()), and an S candidate inside the
 * first cycle (not trusted to cut the cycle short, so the cycle boundary).
 * Until 2026-11-10 the transmitter stopped after one cycle whatever arrived.
 */
static bool test_v90_dil_termination(v91_law_t law)
{
    enum { TIMEOUT_SYMBOLS = 5500 * 8, EARLY_HOLDOFF = 4000, MAX_SEG = 128 * 6 };
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    v90_dil_desc_t profile;
    int cycle_len;

    vpcm_log("Test: V.90 DIL termination, 8.4.1/9.3.1.6 (%s)", law_name);
    unsetenv("ME_V90_DIL_AUTOTERMINATE_CYCLES");
    unsetenv("ME_V90_DIL_PROFILE");
    unsetenv("ME_V90_DIL_TIMEOUT_MS");
    /* A real descriptor: the test one's cycle (1500 symbols) is shorter than
     * the holdoff.  This is SmartLink's, 144 segments and 16140 symbols. */
    memset(&profile, 0, sizeof(profile));
    if (!v90_dil_load_smartlink_adi(&profile))
        return false;
    cycle_len = vpcm_test_dil_cycle_len(&profile);
    if (cycle_len <= EARLY_HOLDOFF + 12 || cycle_len >= TIMEOUT_SYMBOLS) {
        fprintf(stderr, "DIL termination test: cycle of %d symbols does not "
                "separate the three cases\n", cycle_len);
        return false;
    }

    for (int scenario = 0; scenario < 3; scenario++) {
        v90_state_t *tx = v90_init_data_pump(v90_law);
        uint8_t codeword;
        int spin = 0;
        int sent = 0;
        int want_min;
        int want_max;
        bool ok = false;

        if (!tx)
            return false;
        v90_start_phase3(tx, 66);
        v90_set_dil_descriptor(tx, &profile);
        if (!v90_handle_rx_event(tx, V90_RX_EVENT_J))
            goto scenario_done;
        while (v90_get_tx_phase(tx) != V90_TX_JD && spin++ < 40000)
            v90_phase3_tx_codewords(tx, &codeword, 1);
        if (v90_get_tx_phase(tx) != V90_TX_JD
            || !v90_handle_rx_event(tx, V90_RX_EVENT_S))
            goto scenario_done;
        spin = 0;
        while (v90_get_tx_phase(tx) != V90_TX_DIL && spin++ < 2048)
            v90_phase3_tx_codewords(tx, &codeword, 1);
        if (v90_get_tx_phase(tx) != V90_TX_DIL)
            goto scenario_done;

        switch (scenario) {
        case 0:
            /* Into the second cycle with nothing received: still DIL. */
            for (; sent < cycle_len + 100; sent++)
                v90_phase3_tx_codewords(tx, &codeword, 1);
            if (v90_get_tx_phase(tx) != V90_TX_DIL) {
                fprintf(stderr, "DIL stopped after one cycle with no S\n");
                goto scenario_done;
            }
            if (!v90_dil_s_can_terminate(tx)
                || !v90_handle_rx_event(tx, V90_RX_EVENT_S)) {
                fprintf(stderr, "DIL refused S in its second cycle\n");
                goto scenario_done;
            }
            want_min = cycle_len + 100;
            want_max = cycle_len + 100 + MAX_SEG;
            break;
        case 1:
            want_min = TIMEOUT_SYMBOLS;
            want_max = TIMEOUT_SYMBOLS + MAX_SEG;
            break;
        default:
            /* Before the holdoff the S that was held through Jd is still
             * arriving; it must neither end DIL nor be remembered. */
            for (; sent < EARLY_HOLDOFF - 6; sent++)
                v90_phase3_tx_codewords(tx, &codeword, 1);
            if (v90_handle_rx_event(tx, V90_RX_EVENT_S)) {
                fprintf(stderr, "DIL accepted S before its holdoff\n");
                goto scenario_done;
            }
            for (; sent < EARLY_HOLDOFF + 6; sent++)
                v90_phase3_tx_codewords(tx, &codeword, 1);
            if (v90_handle_rx_event(tx, V90_RX_EVENT_S)) {
                fprintf(stderr, "DIL let a first-cycle S end it at once\n");
                goto scenario_done;
            }
            want_min = cycle_len;
            want_max = cycle_len;
            break;
        }
        while (v90_get_tx_phase(tx) == V90_TX_DIL
               && sent < TIMEOUT_SYMBOLS + 2 * MAX_SEG) {
            v90_phase3_tx_codewords(tx, &codeword, 1);
            sent++;
        }
        if (v90_get_tx_phase(tx) != V90_TX_RI) {
            fprintf(stderr, "DIL case %d: phase %d after %d symbols, wanted Ri\n",
                    scenario, (int) v90_get_tx_phase(tx), sent);
            goto scenario_done;
        }
        if (sent < want_min || sent > want_max
            || !vpcm_test_dil_on_segment_boundary(&profile, cycle_len, sent)) {
            fprintf(stderr, "DIL case %d ended after %d symbols (wanted "
                    "%d..%d, on a segment boundary; cycle %d)\n",
                    scenario, sent, want_min, want_max, cycle_len);
            goto scenario_done;
        }
        ok = true;
scenario_done:
        v90_free(tx);
        if (!ok) {
            fprintf(stderr, "V.90 DIL termination case %d failed (%s)\n",
                    scenario, law_name);
            return false;
        }
    }
    vpcm_log("PASS: V.90 DIL ends on S, on the 9.3.2.10 timeout and on a "
             "first-cycle S, each at a segment boundary (%s, cycle=%d)",
             law_name, cycle_len);
    return true;
}

/* V.90 §9.3.1.3: the wait before Sd that keeps it out of the analogue
 * modem's echo-canceller training.  Figures from the slmodemd rig. */
static bool test_v90_sd_round_trip_hold(void)
{
    static const struct { int age, rtd, margin, want; } c[] = {
        {635, 339, 60,   0},    /* slmodemd rig: arrival 974 ms already past 950 */
        {455, 319, 60, 176},    /* 243 wanted, arrival cap 950 - 319 - 455 */
        {635, 150, 60,   0},    /* short path: already past two round trips */
        {353, 243, 60, 193},    /* MT5634 behind the AudioCodes */
        {100, 400, 60, 450},    /* arrival cap: 950 - 400 - 100 */
        {200, 250, 60, 360},    /* 2 x 250 + 60 - 200, arrival 810 */
        {600, 450, 60,   0},    /* arrival cap: already past 950 */
        {900, 400, 60,   0},    /* two round trips already gone */
        {1300, 400, 60,  0},    /* no room left: send at once */
        {635,   0, 60,   0},    /* no round trip measured */
        { -1, 339, 60,   0},    /* Ja's start unknown */
    };

    vpcm_log("Test: V.90 9.3.1.3 round-trip hold before Sd");
    for (size_t i = 0; i < sizeof(c)/sizeof(c[0]); i++) {
        int got = v90_sd_round_trip_hold_ms(c[i].age, c[i].rtd, c[i].margin);

        if (got != c[i].want) {
            fprintf(stderr, "Sd hold: Ja age %d ms, round trip %d ms gave "
                    "%d ms, wanted %d\n", c[i].age, c[i].rtd, got, c[i].want);
            return false;
        }
    }
    vpcm_log("PASS: V.90 Sd leaves two round trips after Ja, within 9.3.1.3, "
             "9.3.2.4 and a 950 ms arrival");
    return true;
}

/*
 * Compare two DIL descriptors by their §8.4.1 expansion (waveform
 * equivalence), which is the fidelity contract of v90_dil_rx.
 */
static bool vpcm_test_dil_desc_equivalent(v90_law_t law,
                                          const v90_dil_desc_t *a,
                                          const v90_dil_desc_t *b,
                                          const char *what)
{
    int cycle_a = v90_dil_cycle_len(a);
    int cycle_b = v90_dil_cycle_len(b);
    int span;
    uint8_t *wave_a;
    uint8_t *wave_b;
    bool same = true;

    if (cycle_a <= 0 || cycle_b <= 0) {
        fprintf(stderr, "%s: bad cycle lengths %d/%d\n", what, cycle_a, cycle_b);
        return false;
    }
    /* Compare over a whole number of both cycles. */
    span = cycle_a * ((cycle_b + cycle_a - 1) / cycle_a);
    if (span % cycle_b != 0)
        span = cycle_a * cycle_b;
    wave_a = malloc((size_t) span);
    wave_b = malloc((size_t) span);
    if (!wave_a || !wave_b) {
        free(wave_a);
        free(wave_b);
        return false;
    }
    v90_dil_generate_codewords(law, a, wave_a, span);
    v90_dil_generate_codewords(law, b, wave_b, span);
    for (int i = 0; i < span; i++) {
        if (wave_a[i] != wave_b[i]) {
            fprintf(stderr, "%s: expansion differs at symbol %d (0x%02X vs 0x%02X)\n",
                    what, i, wave_a[i], wave_b[i]);
            same = false;
            break;
        }
    }
    free(wave_a);
    free(wave_b);
    return same;
}

static bool vpcm_test_dil_roundtrip_case(v90_law_t law,
                                         const v90_dil_desc_t *desc,
                                         const char *name,
                                         bool expect_field_equality)
{
    int cycle = v90_dil_cycle_len(desc);
    int lead = 400;
    int tail = 400;
    int body = cycle * 2 + cycle / 2;
    int total;

    /* Short cycles need more repetitions to clear the decoder's minimum
     * run length (real DILs run for seconds regardless of cycle size). */
    while (body < 600)
        body += cycle;
    total = lead + body + tail;
    uint8_t *stream;
    v90_dil_rx_result_t rx;
    bool ok = false;

    stream = malloc((size_t) total);
    if (!stream)
        return false;
    /* Idle before, pseudo-random sign-modulated UINFO codewords after
     * (Jd-flavoured junk) so the decoder must find its own boundaries. */
    memset(stream, (law == V90_LAW_ALAW) ? 0xD5 : 0xFF, (size_t) lead);
    v90_dil_generate_codewords(law, desc, stream + lead, body);
    {
        uint32_t lcg = 0x2545F491u;

        for (int i = 0; i < tail; i++) {
            lcg = lcg * 1664525u + 1013904223u;
            stream[lead + body + i] =
                v90_codeword_compose(law, 27, (int) ((lcg >> 16) & 1U));
        }
    }

    if (!v90_dil_rx_decode(stream, total, law, &rx)) {
        fprintf(stderr, "DIL roundtrip %s: decode failed\n", name);
        goto out;
    }
    if (!rx.exact) {
        fprintf(stderr, "DIL roundtrip %s: decode not exact\n", name);
        goto out;
    }
    if (rx.cycle_len != cycle) {
        fprintf(stderr, "DIL roundtrip %s: cycle %d, expected %d\n",
                name, rx.cycle_len, cycle);
        goto out;
    }
    if (rx.first_segment_at < lead - 6 || rx.first_segment_at >= lead + cycle) {
        fprintf(stderr, "DIL roundtrip %s: first segment at %d, DIL starts at %d\n",
                name, rx.first_segment_at, lead);
        goto out;
    }
    if (!vpcm_test_dil_desc_equivalent(law, desc, &rx.desc, name))
        goto out;
    /* SP/TP come back expanded to their observable extent (the longest
     * segment), which only matches the request when the requested period
     * equals that extent; pattern fidelity itself is guaranteed by the
     * expansion-equivalence check above, so only the structural fields
     * are compared literally here. */
    if (expect_field_equality) {
        if (rx.desc.n != desc->n
            || memcmp(rx.desc.h, desc->h, 8) != 0
            || memcmp(rx.desc.ref, desc->ref, 8) != 0
            || memcmp(rx.desc.train_u, desc->train_u, desc->n) != 0) {
            fprintf(stderr,
                    "DIL roundtrip %s: field mismatch (n=%d/%d lsp=%d/%d ltp=%d/%d)\n",
                    name, rx.desc.n, desc->n, rx.desc.lsp, desc->lsp,
                    rx.desc.ltp, desc->ltp);
            goto out;
        }
    }
    ok = true;

out:
    free(stream);
    return ok;
}

/*
 * Decode a DIL the peer sent exactly once.
 *
 * §8.4.1 lets the analogue modem terminate DIL on any segment boundary, and
 * real peers do: the Eicon card's DIL runs 1.97 s and stops after about one
 * pass.  Acquisition therefore cannot depend on the cycle repeating, and this
 * is the case that says so — vpcm_test_dil_roundtrip_case() always sends 2.5
 * cycles, which hid a hard requirement for two (docs/eicon_downstream_
 * comparison.md, Finding 4).
 *
 * No lead or tail padding: a single pass is exactly the DIL and nothing else,
 * which is also the hardest version for finding where the region starts.
 */
static bool vpcm_test_dil_single_pass_case(v90_law_t law,
                                           const v90_dil_desc_t *desc,
                                           const char *name,
                                           bool expect_field_equality)
{
    int cycle = v90_dil_cycle_len(desc);
    uint8_t *stream;
    uint8_t *regen;
    v90_dil_rx_result_t rx;
    bool ok = false;

    if (cycle <= 0)
        return false;
    stream = malloc((size_t) cycle);
    regen = malloc((size_t) cycle);
    if (!stream || !regen) {
        free(stream);
        free(regen);
        return false;
    }
    v90_dil_generate_codewords(law, desc, stream, cycle);

    if (!v90_dil_rx_decode(stream, cycle, law, &rx)) {
        fprintf(stderr, "DIL single-pass %s: decode failed\n", name);
        goto out;
    }
    /* The whole pass has to be accounted for, however the descriptor is
     * canonicalised: a decode that covers part of it is the fragment
     * behaviour this test exists to catch. */
    if (rx.run_start != 0 || rx.run_len != cycle) {
        fprintf(stderr, "DIL single-pass %s: covered [%d,%d) of [0,%d)\n",
                name, rx.run_start, rx.run_start + rx.run_len, cycle);
        goto out;
    }
    v90_dil_generate_codewords(law, &rx.desc, regen, cycle);
    if (memcmp(regen, stream, (size_t) cycle) != 0) {
        fprintf(stderr, "DIL single-pass %s: re-expansion differs\n", name);
        goto out;
    }

    if (expect_field_equality) {
        if (rx.cycle_len != cycle) {
            fprintf(stderr, "DIL single-pass %s: cycle %d, expected %d\n",
                    name, rx.cycle_len, cycle);
            goto out;
        }
        if (rx.desc.n != desc->n
            || memcmp(rx.desc.train_u, desc->train_u, desc->n) != 0) {
            fprintf(stderr, "DIL single-pass %s: segment mismatch (n=%d/%d)\n",
                    name, rx.desc.n, desc->n);
            goto out;
        }
        /* Hc and REFc are only recoverable for chords the DIL actually
         * trains in; an unused chord's fields are not on the wire. */
        for (int i = 0; i < desc->n; i++) {
            int chord = vpcm_test_dil_uchord_index(desc->train_u[i] & 0x7F);

            if (rx.desc.h[chord] != desc->h[chord]
                || rx.desc.ref[chord] != desc->ref[chord]) {
                fprintf(stderr,
                        "DIL single-pass %s: chord %d mismatch (h=%d/%d ref=%d/%d)\n",
                        name, chord, rx.desc.h[chord], desc->h[chord],
                        rx.desc.ref[chord], desc->ref[chord]);
                goto out;
            }
        }
    }
    ok = true;

out:
    free(stream);
    free(regen);
    return ok;
}

static bool test_v90_dil_rx_single_pass(v91_law_t law)
{
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    v90_dil_desc_t desc;
    int i;

    vpcm_log("Test: V.90 DIL decoded from a single pass (%s)", law_name);

    /* Shaped like the card's: 66T segments (Hc = 10), REFc = Ucode 0, and a
     * distinct training Ucode per segment stepping down the ladder. */
    memset(&desc, 0, sizeof(desc));
    desc.n = 73;
    desc.lsp = 12;
    desc.ltp = 12;
    for (i = 0; i < 12; i++) {
        desc.sp[i] = (uint8_t) ((0x0A6DU >> i) & 1U);
        desc.tp[i] = (uint8_t) ((0x0DB7U >> i) & 1U);
    }
    for (i = 0; i < 8; i++) {
        desc.h[i] = 10;
        desc.ref[i] = 0;
    }
    for (i = 0; i < desc.n; i++)
        desc.train_u[i] = (uint8_t) (84 - i);
    if (!vpcm_test_dil_single_pass_case(v90_law, &desc, "ladder-73x66", true))
        return false;

    /*
     * The clean-line Ja profile sent once: short segments, per-chord REFc,
     * and training Ucodes that revisit each chord.
     *
     * Fields are not compared here, because from a single pass they are not
     * determined.  This profile's training Ucodes are (chord << 4) | offset
     * over 8 chords and 8 offsets, so the sequence repeats every 64 segments
     * while N is 125 -- and the first 125 segments of a 64-segment cycle are
     * the same symbols.  Nothing on the wire separates the two until the
     * cycle runs a second time.  What must still hold is that the decode
     * accounts for the whole pass and re-expands to it.
     */
    vpcm_test_init_default_ja_profile(&desc);
    if (!vpcm_test_dil_single_pass_case(v90_law, &desc, "default-125x12", false))
        return false;

    vpcm_log("PASS: V.90 DIL decoded from a single pass (%s)", law_name);
    return true;
}

/*
 * What the analogue modem does with DIL: measure the channel (§9.3.2.9).
 *
 * The descriptor is an input here, not an output — §8.4.1 sends it to the
 * digital modem in Ja, so this side already knows every codeword that was
 * meant to arrive.  Nothing needs decoding; what matters is the difference
 * between that and what did arrive.
 *
 * The DIL is deliberately cut at **half a cycle**.  §9.3.2.10 lets the
 * analogue modem stop as soon as it has "received enough of the DIL
 * sequence", and each segment measures one Ucode independently, so half a
 * pass measures half the ladder and is a perfectly good answer.
 */
static bool test_v90_dil_impairment_measurement(v91_law_t law)
{
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    v91_law_t v91_law = law;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    const int lead = 700;          /* Jd-ish junk ahead of the DIL */
    const int rbs_slot = 2;
    v90_dil_desc_t desc;
    v90_dil_measurement_t m;
    uint8_t *stream = NULL;
    uint8_t *dil = NULL;
    int cycle;
    int half;
    int total;
    int offset = -1;
    double score = 0.0;
    int collapsed = 0;
    int i;
    bool ok = false;

    vpcm_log("Test: V.90 DIL impairment measurement from half a pass (%s)", law_name);

    memset(&desc, 0, sizeof(desc));
    desc.n = 60;
    desc.lsp = 12;
    /*
     * LTP is 11, not 12, and that matters.  Segment lengths are multiples of
     * 6 and TP restarts each segment, so an LTP sharing a factor with 6 pins
     * each data-frame interval to the same TP bits forever — with LTP 12 and
     * this pattern, interval 1 lands only on TP bits 3 and 9, both zero, and
     * never receives a training symbol at all.  11 is coprime with 6, so the
     * training symbols sweep every interval.
     */
    desc.ltp = 11;
    for (i = 0; i < 12; i++)
        desc.sp[i] = (uint8_t) ((0x0A6DU >> i) & 1U);
    for (i = 0; i < 11; i++)
        desc.tp[i] = (uint8_t) ((0x6B7U >> i) & 1U);
    for (i = 0; i < 8; i++) {
        desc.h[i] = 10;            /* 66T segments */
        desc.ref[i] = 0;
    }
    for (i = 0; i < desc.n; i++)
        desc.train_u[i] = (uint8_t) (100 - i);

    cycle = v90_dil_cycle_len(&desc);
    half = (cycle / 2 / 6) * 6;
    total = lead + half;
    stream = malloc((size_t) total);
    dil = malloc((size_t) half);
    if (!stream || !dil)
        goto out;

    for (i = 0; i < lead; i++)
        stream[i] = v90_codeword_compose(v90_law, 48, (i / 3) & 1);
    v90_dil_generate_codewords(v90_law, &desc, dil, half);

    /*
     * Impair it the way a digital network does: a 3 dB pad on everything, and
     * robbed-bit signalling clearing the codeword LSB in one DS0 phase of six.
     */
    for (i = 0; i < half; i++) {
        int16_t linear = v91_codeword_to_linear(v91_law, dil[i]);
        uint8_t cw = v91_linear_to_codeword(v91_law, (int16_t) (linear * 0.708));

        if (((lead + i) % 6) == rbs_slot)
            cw &= (uint8_t) ~1u;
        stream[lead + i] = cw;
    }

    /*
     * Search a window, not the whole capture.  §9.3.2.8-9 has the analogue
     * modem transmit S and then receive the DIL it just requested, so it knows
     * when DIL starts to within the round-trip uncertainty — and it has to
     * use that, because a blind search is ambiguous by exactly one chord: the
     * levels of Ucodes u and u+16 differ by a factor of two, so a ladder that
     * steps one Ucode per segment repeats its own shape 16 segments later and
     * no scale-invariant score can tell the two apart.
     */
    if (!v90_dil_measure_align(stream, total, v90_law, &desc,
                               lead - 120, 240, &offset, &score)) {
        fprintf(stderr, "DIL measure %s: alignment failed\n", law_name);
        goto out;
    }
    if (offset != lead) {
        fprintf(stderr, "DIL measure %s: aligned at %d, DIL starts at %d (score %.3f)\n",
                law_name, offset, lead, score);
        goto out;
    }
    if (!v90_dil_measure(stream, total, v90_law, &desc, offset, &m)) {
        fprintf(stderr, "DIL measure %s: measurement failed\n", law_name);
        goto out;
    }

    /* Half a pass, and that is the point. */
    if (m.coverage < 0.45 || m.coverage > 0.55) {
        fprintf(stderr, "DIL measure %s: coverage %.2f, expected ~0.5\n",
                law_name, m.coverage);
        goto out;
    }
    if (m.ucodes_measured < desc.n / 3) {
        fprintf(stderr, "DIL measure %s: only %d Ucodes measured\n",
                law_name, m.ucodes_measured);
        goto out;
    }
    /* The pad: 0.708 linear is -3.0 dB. */
    if (m.gain_db > -2.0 || m.gain_db < -4.0) {
        fprintf(stderr, "DIL measure %s: gain %.2f dB, expected about -3\n",
                law_name, m.gain_db);
        goto out;
    }
    if (m.rbs_slot_mask != (uint8_t) (1u << rbs_slot)) {
        fprintf(stderr, "DIL measure %s: RBS slots 0x%02X, expected 0x%02X\n",
                law_name, m.rbs_slot_mask, 1u << rbs_slot);
        goto out;
    }
    /* A pad compresses the ladder, so some neighbours have to collapse onto
     * one received code — that is the impairment, stated as constellation
     * headroom. */
    for (i = 0; i < V90_DIL_UCODES; i++) {
        if (m.u[i].tx_count > 0 && !m.usable[i])
            collapsed++;
    }
    if (m.usable_count < 2 || m.usable_count > m.ucodes_measured) {
        fprintf(stderr, "DIL measure %s: %d usable of %d measured\n",
                law_name, m.usable_count, m.ucodes_measured);
        goto out;
    }

    /*
     * And the point of measuring: the rate.  §5.4.3 needs prod(Mi) >= 2^K, so
     * the per-interval constellations the measurement just produced decide
     * which drn the line will carry, and §5.4.1 turns drn into bit/s.
     */
    {
        v90_dil_rate_plan_t plan;

        if (!v90_dil_measure_plan_rate(&m, 0, 0.0, 0.0, v90_law, &plan)) {
            fprintf(stderr, "DIL measure %s: rate planning failed\n", law_name);
            goto out;
        }
        if (plan.intervals_unprobed != 0) {
            fprintf(stderr, "DIL measure %s: intervals 0x%02X never probed\n",
                    law_name, plan.intervals_unprobed);
            goto out;
        }
        if (!plan.robbed_bit_limited) {
            fprintf(stderr,
                    "DIL measure %s: RBS slot not reflected in Mi (%d %d %d %d %d %d)\n",
                    law_name, plan.mi[0], plan.mi[1], plan.mi[2],
                    plan.mi[3], plan.mi[4], plan.mi[5]);
            goto out;
        }
        if (plan.mi[rbs_slot] >= plan.mi[(rbs_slot + 1) % 6]) {
            fprintf(stderr, "DIL measure %s: robbed slot %d carries %d points, "
                    "clean slot carries %d\n", law_name, rbs_slot,
                    plan.mi[rbs_slot], plan.mi[(rbs_slot + 1) % 6]);
            goto out;
        }
        /* A padded, robbed line must not come out at the 56k ceiling. */
        if (plan.bps <= 0.0 || plan.bps >= 56000.0) {
            fprintf(stderr, "DIL measure %s: planned %.0f bps on an impaired line\n",
                    law_name, plan.bps);
            goto out;
        }
        /*
         * §8.5.2 is a second, independent ceiling: Table 15 caps the average
         * power of the constellation set against the digital modem's maximum
         * transmit power, so a line can be clean enough to carry points the
         * transmitter is not allowed to send.  -12 dBm0 is the common
         * setting, and the one that keeps real V.90 links off 56k.
         */
        {
            v90_dil_rate_plan_t capped;

            if (!v90_dil_measure_plan_rate(&m, 0, 0.0, -12.0, v90_law, &capped)) {
                fprintf(stderr, "DIL measure %s: power-limited planning failed\n",
                        law_name);
                goto out;
            }
            if (capped.power_limit <= 0.0) {
                fprintf(stderr, "DIL measure %s: no Table 15 limit resolved\n",
                        law_name);
                goto out;
            }
            if (capped.avg_power > capped.power_limit) {
                fprintf(stderr, "DIL measure %s: power %.0f still over limit %.0f\n",
                        law_name, capped.avg_power, capped.power_limit);
                goto out;
            }
            if (capped.bps > plan.bps) {
                fprintf(stderr, "DIL measure %s: power cap raised the rate\n",
                        law_name);
                goto out;
            }
            vpcm_log("PASS: V.90 DIL impairment measurement from half a pass (%s, "
                     "coverage=%.0f%%, %d Ucodes measured, gain=%.1f dB, "
                     "RBS slot mask=0x%02X, %d usable / %d collapsed)",
                     law_name, 100.0 * m.coverage, m.ucodes_measured, m.gain_db,
                     m.rbs_slot_mask, m.usable_count, collapsed);
            vpcm_log("      impairment only: Mi=[%d %d %d %d %d %d] drn=%u %.0f bps",
                     plan.mi[0], plan.mi[1], plan.mi[2], plan.mi[3], plan.mi[4],
                     plan.mi[5], (unsigned) plan.drn, plan.bps);
            vpcm_log("      §8.5.2 at -12 dBm0: Mi=[%d %d %d %d %d %d] drn=%u %.0f bps"
                     " (%d points dropped, power %.3g of limit %.3g, %s)",
                     capped.mi[0], capped.mi[1], capped.mi[2], capped.mi[3],
                     capped.mi[4], capped.mi[5], (unsigned) capped.drn, capped.bps,
                     capped.points_dropped, capped.avg_power, capped.power_limit,
                     capped.power_limited ? "rate reduced" : "rate unaffected");
        }

        /*
         * The same cap against a DIL that probes the *whole* ladder, on a
         * clean channel — which is the case that says what §8.5.2 actually
         * costs.
         *
         * It costs constellation, not rate.  Power is dominated by the
         * largest levels, and G.711 packs plenty of distinguishable levels
         * down low, so dropping the top still leaves far more points than
         * §5.4.3 needs for drn 22.  The rate only falls when the line has
         * already pushed the usable set up to the top of the ladder, where
         * there is nothing cheap left to keep — noise takes the low points,
         * §8.5.2 takes the high ones, and the two compound.
         */
        {
            v90_dil_desc_t wide;
            v90_dil_measurement_t wm;
            v90_dil_rate_plan_t wplan;
            uint8_t *clean;
            int wcycle;
            int j;

            memset(&wide, 0, sizeof(wide));
            wide.n = 120;
            wide.lsp = 12;
            wide.ltp = 11;
            for (j = 0; j < 12; j++)
                wide.sp[j] = (uint8_t) ((0x0A6DU >> j) & 1U);
            for (j = 0; j < 11; j++)
                wide.tp[j] = (uint8_t) ((0x6B7U >> j) & 1U);
            for (j = 0; j < 8; j++) {
                wide.h[j] = 10;
                wide.ref[j] = 0;
            }
            for (j = 0; j < wide.n; j++)
                wide.train_u[j] = (uint8_t) (2 + (j * 125) / (wide.n - 1));

            wcycle = v90_dil_cycle_len(&wide);
            clean = malloc((size_t) wcycle);
            if (!clean)
                goto out;
            v90_dil_generate_codewords(v90_law, &wide, clean, wcycle);
            if (!v90_dil_measure(clean, wcycle, v90_law, &wide, 0, &wm)
                || !v90_dil_measure_plan_rate(&wm, 0, 0.0, -12.0, v90_law, &wplan)) {
                free(clean);
                fprintf(stderr, "DIL measure %s: wide-ladder planning failed\n",
                        law_name);
                goto out;
            }
            free(clean);
            if (wplan.points_dropped == 0) {
                fprintf(stderr, "DIL measure %s: -12 dBm0 dropped nothing from a "
                        "full ladder\n", law_name);
                goto out;
            }
            if (wplan.bps < 56000.0) {
                fprintf(stderr, "DIL measure %s: full ladder fell to %.0f bps at "
                        "-12 dBm0\n", law_name, wplan.bps);
                goto out;
            }
            vpcm_log("      §8.5.2 vs a full ladder, clean line: %d points dropped,"
                     " Mi still %d, drn=%u %.0f bps — costs constellation, not rate",
                     wplan.points_dropped, wplan.mi[0], (unsigned) wplan.drn,
                     wplan.bps);
        }
    }
    ok = true;

out:
    free(stream);
    free(dil);
    return ok;
}

/*
 * Where the constellation actually gets decided: noise from below, §8.5.2
 * from above.
 *
 * G.711's levels are spaced geometrically, so they sit closest together at
 * the bottom of the ladder — which is exactly where noise merges them. §8.5.2
 * pushes the other way, removing the largest levels because they dominate the
 * average-power sum. Neither constraint alone says much; the rate is set by
 * what survives between them.
 */
/* DIL must preserve noise below the G.711 decision spacing, and its
 * constellation must retain distinguishable signs (§§8.4.1, 5.4.6). */
static bool test_v90_dil_analogue_noise(v91_law_t law)
{
    v90_law_t v90_law = law == V91_LAW_ALAW ? V90_LAW_ALAW : V90_LAW_ULAW;
    v90_dil_desc_t desc;
    v90_dil_measurement_t sliced, analogue;
    v90_dil_rate_plan_t clean, noisy;
    if (!v90_dil_preset_load(V90_DIL_PRESET_MEASUREMENT, &desc)) return false;
    int n = v90_dil_cycle_len(&desc);
    uint8_t *cw = malloc((size_t)n);
    int16_t *levels = malloc((size_t)n * sizeof(*levels));
    bool ok = false;
    if (!cw || !levels) goto done;
    if (v90_dil_generate_codewords(v90_law, &desc, cw, n) != n) goto done;
    uint32_t noise_state = 0x913bc7u;
    for (int i = 0; i < n; i++) {
        /* Independent of DIL's periodic signs and interval labels. Three
         * units cannot change a nonzero Ucode at the nearest-level slicer. */
        noise_state = noise_state * 1664525u + 1013904223u;
        levels[i] = v91_codeword_to_linear(law, cw[i])
                    + ((noise_state >> 31) ? 3 : -3);
    }
    if (!v90_dil_measure(cw, n, v90_law, &desc, 0, &sliced)
        || !v90_dil_measure_levels(cw, levels, n, v90_law, &desc, 0, &analogue)
        || sliced.u[13].rx_sigma != 0 || analogue.u[13].rx_sigma < 2
        || !v90_dil_measure_plan_rate(&sliced, 0, 3, 0, v90_law, &clean)
        || !v90_dil_measure_plan_rate(&analogue, 0, 3, 0, v90_law, &noisy)) goto done;
    for (int slot = 0; slot < 6; slot++) {
        if (noisy.mi[slot] > clean.mi[slot]
            || (law == V91_LAW_ULAW && noisy.mi[slot] == clean.mi[slot])) goto done;
        if (law == V91_LAW_ULAW
            && (vpcm_cp_mask_get(clean.mask[slot], 0)
                || vpcm_cp_mask_get(noisy.mask[slot], 0))) goto done;
    }
    ok = true;
done:
    free(cw);
    free(levels);
    if (!ok) fprintf(stderr, "DIL analogue noise/sign regression failed (%s)\n",
                     law == V91_LAW_ALAW ? "alaw" : "ulaw");
    return ok;
}

static bool test_v90_dil_constellation_tradeoff(v91_law_t law)
{
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    v91_law_t v91_law = law;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    const double noise_sigma = 40.0;
    const double sigmas = 3.0;
    v90_dil_desc_t desc;
    v90_dil_measurement_t m;
    v90_dil_rate_plan_t ideal;
    v90_dil_rate_plan_t noisy;
    v90_dil_rate_plan_t both;
    uint8_t *stream = NULL;
    uint32_t lcg = 0x13579BDFu;
    int cycle;
    int i;
    bool ok = false;

    vpcm_log("Test: V.90 constellation trade-off, noise vs §8.5.2 power (%s)",
             law_name);

    memset(&desc, 0, sizeof(desc));
    desc.n = 120;
    desc.lsp = 12;
    desc.ltp = 11;          /* coprime with 6: every interval gets probed */
    for (i = 0; i < 12; i++)
        desc.sp[i] = (uint8_t) ((0x0A6DU >> i) & 1U);
    for (i = 0; i < 11; i++)
        desc.tp[i] = (uint8_t) ((0x6B7U >> i) & 1U);
    for (i = 0; i < 8; i++) {
        desc.h[i] = 10;
        desc.ref[i] = 0;
    }
    for (i = 0; i < desc.n; i++)      /* sweep the whole ladder */
        desc.train_u[i] = (uint8_t) (2 + (i * 125) / (desc.n - 1));

    cycle = v90_dil_cycle_len(&desc);
    stream = malloc((size_t) cycle);
    if (!stream)
        goto out;
    v90_dil_generate_codewords(v90_law, &desc, stream, cycle);

    /* Additive noise, summed draws so it is roughly Gaussian, and
     * deterministic so the thresholds below mean something. */
    for (i = 0; i < cycle; i++) {
        double n = 0.0;
        int k;
        int32_t v;

        for (k = 0; k < 4; k++) {
            lcg = lcg * 1664525u + 1013904223u;
            n += ((double) ((lcg >> 16) & 0xFFFF) / 65535.0) - 0.5;
        }
        n *= noise_sigma / 0.577;      /* 4 uniforms: sd = sqrt(4/12) */
        v = v91_codeword_to_linear(v91_law, stream[i]) + (int32_t) n;
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        stream[i] = v91_linear_to_codeword(v91_law, (int16_t) v);
    }

    if (!v90_dil_measure(stream, cycle, v90_law, &desc, 0, &m)) {
        fprintf(stderr, "tradeoff %s: measurement failed\n", law_name);
        goto out;
    }
    if (!v90_dil_measure_plan_rate(&m, 0, 0.0, 0.0, v90_law, &ideal)
        || !v90_dil_measure_plan_rate(&m, 0, sigmas, 0.0, v90_law, &noisy)
        || !v90_dil_measure_plan_rate(&m, 0, sigmas, -12.0, v90_law, &both)) {
        fprintf(stderr, "tradeoff %s: planning failed\n", law_name);
        goto out;
    }

    /* The noise has to be visible in the measurement, and roughly the size
     * that went in -- a floor that is present but wrong would let everything
     * below through on a threshold that means nothing. */
    {
        int with_sigma = 0;

        for (i = 0; i < V90_DIL_UCODES; i++) {
            if (m.u[i].tx_count > 0 && m.u[i].rx_sigma > 0.0)
                with_sigma++;
        }
        if (with_sigma < m.ucodes_measured / 2) {
            fprintf(stderr, "tradeoff %s: only %d of %d Ucodes show noise\n",
                    law_name, with_sigma, m.ucodes_measured);
            goto out;
        }
        if (noisy.noise_floor < noise_sigma * 0.5
            || noisy.noise_floor > noise_sigma * 1.5) {
            fprintf(stderr, "tradeoff %s: measured floor %.1f, injected %.0f\n",
                    law_name, noisy.noise_floor, noise_sigma);
            goto out;
        }
    }
    /* Ignoring noise has to look better than accounting for it. */
    if (noisy.mi[0] >= ideal.mi[0] || !noisy.noise_limited) {
        fprintf(stderr, "tradeoff %s: noise did not thin the constellation "
                "(%d -> %d, %d below margin)\n", law_name, ideal.mi[0],
                noisy.mi[0], noisy.points_below_margin);
        goto out;
    }
    /* And the power cap has to take points off the other end. */
    if (both.points_dropped == 0 || both.mi[0] >= noisy.mi[0]) {
        fprintf(stderr, "tradeoff %s: power cap removed nothing (%d -> %d)\n",
                law_name, noisy.mi[0], both.mi[0]);
        goto out;
    }
    if (both.bps > noisy.bps || noisy.bps > ideal.bps) {
        fprintf(stderr, "tradeoff %s: rates not ordered (%.0f %.0f %.0f)\n",
                law_name, ideal.bps, noisy.bps, both.bps);
        goto out;
    }

    vpcm_log("PASS: V.90 constellation trade-off (%s, injected sigma=%.0f, "
             "measured floor=%.1f)", law_name, noise_sigma, noisy.noise_floor);
    vpcm_log("      noise ignored:        Mi=%3d  drn=%2u  %.0f bps",
             ideal.mi[0], (unsigned) ideal.drn, ideal.bps);
    vpcm_log("      %.0f-sigma margin:      Mi=%3d  drn=%2u  %.0f bps "
             "(%d points lost at the bottom)",
             sigmas, noisy.mi[0], (unsigned) noisy.drn, noisy.bps,
             noisy.points_below_margin);
    vpcm_log("      + §8.5.2 -12 dBm0:    Mi=%3d  drn=%2u  %.0f bps "
             "(%d more lost at the top)",
             both.mi[0], (unsigned) both.drn, both.bps, both.points_dropped);
    ok = true;

out:
    free(stream);
    return ok;
}

/*
 * Every DIL we could send, put through the whole chain: validate, transmit,
 * measure what comes back off an impaired line, and plan a rate.
 *
 * The descriptor is the analogue modem's choice (§8.4.1), and it decides what
 * can be learned — a DIL that never probes a data-frame interval leaves a
 * sixth of the constellation unknown however good the line is.  Checking that
 * here means a preset cannot be added without someone noticing.
 */
static bool test_v90_dil_presets(v91_law_t law)
{
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    v91_law_t v91_law = law;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    int which;

    vpcm_log("Test: V.90 DIL presets end to end (%s)", law_name);

    for (which = 0; which < V90_DIL_PRESET_COUNT; which++) {
        v90_dil_desc_t desc;
        v90_dil_desc_check_t check;
        v90_dil_measurement_t m;
        v90_dil_rate_plan_t plan;
        const char *name = v90_dil_preset_name((v90_dil_preset_t) which);
        uint8_t *stream;
        int cycle;
        int i;
        bool planned;

        if (!v90_dil_preset_load((v90_dil_preset_t) which, &desc)) {
            fprintf(stderr, "preset %s: load failed\n", name);
            return false;
        }
        if (!v90_dil_desc_validate(&desc, &check)) {
            fprintf(stderr, "preset %s: validate failed\n", name);
            return false;
        }
        if (!check.ok) {
            fprintf(stderr, "preset %s: intervals probed 0x%02X (want 0x3F), "
                    "%d distinct Ucodes, fewest levels in an interval %d\n",
                    name, check.intervals_probed, check.distinct_ucodes,
                    check.min_interval_levels);
            return false;
        }

        cycle = v90_dil_cycle_len(&desc);
        stream = malloc((size_t) cycle);
        if (!stream)
            return false;
        v90_dil_generate_codewords(v90_law, &desc, stream, cycle);
        /* A 3 dB pad, so the plan is answering about a real channel. */
        for (i = 0; i < cycle; i++) {
            int16_t lin = v91_codeword_to_linear(v91_law, stream[i]);

            stream[i] = v91_linear_to_codeword(v91_law, (int16_t) (lin * 0.708));
        }

        planned = v90_dil_measure(stream, cycle, v90_law, &desc, 0, &m)
               && v90_dil_measure_plan_rate(&m, 0, 3.0, -12.0, v90_law, &plan);
        free(stream);
        if (!planned) {
            fprintf(stderr, "preset %s: measure/plan failed\n", name);
            return false;
        }
        if ((uint8_t) ~plan.intervals_unprobed != (uint8_t) (check.intervals_probed | 0xC0)) {
            fprintf(stderr, "preset %s: validator said 0x%02X, measurement said "
                    "0x%02X unprobed\n", name, check.intervals_probed,
                    plan.intervals_unprobed);
            return false;
        }

        vpcm_log("      %-20s N=%3d cycle=%5dT (%6.1f ms) Ucodes %d..%d (%d distinct,"
                 " %d chords) -> Mi=%3d drn=%2u %.0f bps%s",
                 name, check.segments, check.cycle_symbols, check.cycle_ms,
                 check.lowest_ucode, check.highest_ucode, check.distinct_ucodes,
                 check.chords_covered, plan.mi[0], (unsigned) plan.drn, plan.bps,
                 plan.power_limited ? " [power-limited]" : "");
        vpcm_log("          intervals probed 0x%02X%s", check.intervals_probed,
                 check.ok ? " (all six)" : "  <-- INCOMPLETE");
    }

    /* A custom ladder, which is how anything not in the list gets built. */
    {
        uint8_t ladder[40];
        v90_dil_desc_t desc;
        v90_dil_desc_check_t check;
        int i;

        for (i = 0; i < 40; i++)
            ladder[i] = (uint8_t) (8 + i * 3);
        if (!v90_dil_desc_from_ucodes(ladder, 40, 10, &desc)
            || !v90_dil_desc_validate(&desc, &check) || !check.ok) {
            fprintf(stderr, "custom ladder: rejected (mask 0x%02X)\n",
                    check.intervals_probed);
            return false;
        }
        vpcm_log("      %-20s N=%3d cycle=%5dT (%6.1f ms) Ucodes %d..%d (%d distinct)",
                 "custom-from-ucodes", check.segments, check.cycle_symbols,
                 check.cycle_ms, check.lowest_ucode, check.highest_ucode,
                 check.distinct_ucodes);
    }

    /* And the trap: LTP sharing a factor with 6 blinds an interval. */
    {
        v90_dil_desc_t bad;
        v90_dil_desc_check_t check;
        int i;

        memset(&bad, 0, sizeof(bad));
        bad.n = 40;
        bad.lsp = 12;
        bad.ltp = 12;
        for (i = 0; i < 12; i++) {
            bad.sp[i] = (uint8_t) ((0x0A6DU >> i) & 1U);
            bad.tp[i] = (uint8_t) ((0x0DB7U >> i) & 1U);   /* bits 3 and 9 clear */
        }
        for (i = 0; i < 8; i++) {
            bad.h[i] = 10;       /* 66T: 66 % 12 == 6, so intervals stay pinned */
            bad.ref[i] = 0;
        }
        for (i = 0; i < bad.n; i++)
            bad.train_u[i] = (uint8_t) (100 - i);
        if (!v90_dil_desc_validate(&bad, &check))
            return false;
        if (check.ok || check.intervals_probed == 0x3F) {
            fprintf(stderr, "validator missed an unprobed interval (mask 0x%02X)\n",
                    check.intervals_probed);
            return false;
        }
        vpcm_log("      validator rejects LTP=12 with 66T segments: probed 0x%02X",
                 check.intervals_probed);
    }

    vpcm_log("PASS: V.90 DIL presets end to end (%s)", law_name);
    return true;
}

static bool test_v90_dil_rx_roundtrip(v91_law_t law)
{
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    v90_dil_desc_t desc;

    vpcm_log("Test: V.90 DIL waveform decoder roundtrip (%s)", law_name);

    /* Case 1: the clean-line Ja profile (125 segments x 12T, all chords). */
    vpcm_test_init_default_ja_profile(&desc);
    if (!vpcm_test_dil_roundtrip_case(v90_law, &desc, "default-125x12", true))
        return false;

    /* Case 2: laserbeam-style sweep, long segments (h=20 -> 126T), the
     * shape seen in real capture autocorrelation. */
    memset(&desc, 0, sizeof(desc));
    desc.n = 120;
    desc.lsp = 2;
    desc.ltp = 6;
    desc.sp[0] = 1;
    desc.sp[1] = 0;
    for (int i = 0; i < 6; i++)
        desc.tp[i] = (i != 3);
    for (int i = 0; i < 8; i++) {
        desc.h[i] = 20;
        desc.ref[i] = 0;
    }
    for (int i = 0; i < desc.n; i++)
        desc.train_u[i] = (uint8_t) (8 + i);
    if (!vpcm_test_dil_roundtrip_case(v90_law, &desc, "laserbeam-sweep", true))
        return false;

    /* Case 3: mixed per-chord segment lengths and non-zero references. */
    memset(&desc, 0, sizeof(desc));
    desc.n = 6;
    desc.lsp = 12;
    desc.ltp = 12;
    for (int i = 0; i < 12; i++) {
        desc.sp[i] = (uint8_t) ((0x0A6D >> i) & 1);
        desc.tp[i] = (uint8_t) ((0x0DB7 >> i) & 1);
    }
    for (int i = 0; i < 8; i++) {
        desc.h[i] = 1;
        desc.ref[i] = 0;
    }
    desc.h[1] = 1;
    desc.h[3] = 3;
    desc.h[5] = 2;
    desc.ref[1] = 2;
    desc.ref[3] = 1;
    desc.ref[5] = 0;
    desc.train_u[0] = 0x12;
    desc.train_u[1] = 0x35;
    desc.train_u[2] = 0x51;
    desc.train_u[3] = 0x13;
    desc.train_u[4] = 0x36;
    desc.train_u[5] = 0x52;
    if (!vpcm_test_dil_roundtrip_case(v90_law, &desc, "mixed-chords", true))
        return false;

    /* Case 4: adjacent segments sharing a training Ucode; a third
     * same-chord segment pins the length so the merge gets split. */
    memset(&desc, 0, sizeof(desc));
    desc.n = 4;
    desc.lsp = 12;
    desc.ltp = 12;
    for (int i = 0; i < 12; i++) {
        desc.sp[i] = (uint8_t) ((0x0A6D >> i) & 1);
        desc.tp[i] = (uint8_t) ((0x0DB7 >> i) & 1);
    }
    for (int i = 0; i < 8; i++) {
        desc.h[i] = 1;
        desc.ref[i] = 0;
    }
    desc.train_u[0] = 0x22;
    desc.train_u[1] = 0x22;
    desc.train_u[2] = 0x25;
    desc.train_u[3] = 0x35;
    if (!vpcm_test_dil_roundtrip_case(v90_law, &desc, "merged-twins", true))
        return false;

    /* Case 5: single segment (waveform-equivalence only: a lone segment
     * has no unique canonical form). */
    memset(&desc, 0, sizeof(desc));
    desc.n = 1;
    desc.lsp = 12;
    desc.ltp = 12;
    for (int i = 0; i < 12; i++) {
        desc.sp[i] = (uint8_t) ((0x09B3 >> i) & 1);
        desc.tp[i] = (uint8_t) ((0x0DB7 >> i) & 1);
    }
    for (int i = 0; i < 8; i++) {
        desc.h[i] = 1;
        desc.ref[i] = 0;
    }
    desc.train_u[0] = 0x35;
    if (!vpcm_test_dil_roundtrip_case(v90_law, &desc, "single-segment", false))
        return false;

    vpcm_log("PASS: V.90 DIL waveform decoder roundtrip (%s)", law_name);
    return true;
}

static bool test_v90_phase3_raw_codeword_parity(v91_law_t law)
{
    enum { SYMBOLS = 512, U_INFO = 66 };
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    v90_state_t *raw_tx = NULL;
    v90_state_t *linear_tx = NULL;
    uint8_t raw[SYMBOLS];
    uint8_t canonical[SYMBOLS];
    int16_t linear[SYMBOLS];
    int canonical_changes = 0;
    static const int sd_ucode[6] = {
        16 + U_INFO, 0, 16 + U_INFO, 16 + U_INFO, 0, 16 + U_INFO
    };
    static const bool sd_positive[6] = {true, true, true, false, false, false};
    bool ok = false;

    vpcm_log("Test: V.90 Phase 3 raw G.711 parity (%s)", law_name);
    raw_tx = v90_init_data_pump(v90_law);
    linear_tx = v90_init_data_pump(v90_law);
    if (!raw_tx || !linear_tx) {
        fprintf(stderr, "V.90 raw parity state initialization failed\n");
        goto done;
    }

    v90_start_phase3(raw_tx, U_INFO);
    v90_start_phase3(linear_tx, U_INFO);
    if (!v90_handle_rx_event(raw_tx, V90_RX_EVENT_J)
        || !v90_handle_rx_event(linear_tx, V90_RX_EVENT_J)) {
        fprintf(stderr, "V.90 raw parity test could not accept Ja\n");
        goto done;
    }
    if (v90_phase3_tx_codewords(raw_tx, raw, SYMBOLS) != SYMBOLS
        || v90_phase3_tx(linear_tx, linear, SYMBOLS) != SYMBOLS) {
        fprintf(stderr, "V.90 raw parity generation failed\n");
        goto done;
    }

    for (int i = 0; i < SYMBOLS; i++) {
        canonical[i] = v91_linear_to_codeword(law, linear[i]);
        if (linear[i] != v91_codeword_to_linear(law, raw[i])) {
            fprintf(stderr,
                    "V.90 raw/linear sample mismatch at symbol %d: raw=%02X raw-linear=%d linear=%d\n",
                    i, raw[i], v91_codeword_to_linear(law, raw[i]), linear[i]);
            goto done;
        }
        if (canonical[i] != raw[i])
            canonical_changes++;
    }
    for (int i = 0; i < 6; i++) {
        uint8_t expected = v91_ucode_to_codeword(law, sd_ucode[i], sd_positive[i]);
        if (raw[i] != expected) {
            fprintf(stderr,
                    "V.90 raw Sd mismatch at symbol %d: expected=%02X actual=%02X\n",
                    i, expected, raw[i]);
            goto done;
        }
    }

    if (law == V91_LAW_ULAW && canonical_changes == 0) {
        fprintf(stderr, "V.90 raw parity test did not exercise a non-canonical u-law codeword\n");
        goto done;
    }

    vpcm_log("PASS: V.90 Phase 3 raw G.711 parity (%s, symbols=%d, linear-roundtrip changes=%d)",
             law_name, SYMBOLS, canonical_changes);
    ok = true;

done:
    if (raw_tx)
        v90_free(raw_tx);
    if (linear_tx)
        v90_free(linear_tx);
    return ok;
}

/* A no-S Jd run is the marker consumed by modem_engine to restart the
 * V.90 Phase-2 control channel.  Keep this bounded and explicit so a change
 * to Phase-3 generation cannot silently restore the old 30-second stale-Jd
 * behaviour. */
static bool test_v90_jd_resync_request(v91_law_t law)
{
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    const char *configured_symbols;
    char *saved_symbols = NULL;
    v90_state_t *tx = NULL;
    uint8_t codeword;
    int symbols = 0;
    bool ok = false;

    vpcm_log("Test: V.90 Jd no-S resync request (%s)", law_name);
    /* Keep this test deterministic even when it is run from a live-modem
       shell that has an interop override configured. */
    configured_symbols = getenv("ME_V90_JD_RESYNC_SYMBOLS");
    if (configured_symbols) {
        saved_symbols = strdup(configured_symbols);
        if (!saved_symbols) {
            perror("strdup ME_V90_JD_RESYNC_SYMBOLS");
            return false;
        }
    }
    if (setenv("ME_V90_JD_RESYNC_SYMBOLS", "12000", 1) != 0) {
        perror("setenv ME_V90_JD_RESYNC_SYMBOLS");
        free(saved_symbols);
        return false;
    }

    tx = v90_init_data_pump(v90_law);
    if (!tx)
        goto done;
    v90_start_phase3(tx, 66);
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_J))
        goto done;

    while (v90_get_tx_phase(tx) != V90_TX_JD && symbols++ < 60000)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_JD) {
        fprintf(stderr, "V.90 Jd resync test did not reach Jd\n");
        goto done;
    }

    for (int i = 0; i < 12000; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_WAIT_JA) {
        fprintf(stderr, "V.90 Jd no-S resync did not return to WAIT_JA\n");
        goto done;
    }

    vpcm_log("PASS: V.90 Jd no-S resync request (%s)", law_name);
    ok = true;

done:
    if (saved_symbols) {
        setenv("ME_V90_JD_RESYNC_SYMBOLS", saved_symbols, 1);
        free(saved_symbols);
    } else {
        unsetenv("ME_V90_JD_RESYNC_SYMBOLS");
    }
    if (tx)
        v90_free(tx);
    return ok;
}

static bool test_v90_data_codeword_state(v91_law_t law)
{
    enum { OCTETS = 96 };
    static const int chunk_sizes[] = {6, 18, 30, 42};
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    v90_state_t *whole_tx = NULL;
    v90_state_t *chunked_tx = NULL;
    v90_state_t *rx = NULL;
    uint8_t input[OCTETS];
    uint8_t whole[OCTETS];
    uint8_t chunked[OCTETS];
    uint8_t repeated[OCTETS];
    uint8_t decoded[OCTETS];
    int pos = 0;
    bool ok = false;

    vpcm_log("Test: V.90 data codeword state and chunking (%s)", law_name);
    for (int i = 0; i < OCTETS; i++)
        input[i] = (uint8_t) ((i * 73 + 19) & 0xFF);

    whole_tx = v90_init_data_pump(v90_law);
    chunked_tx = v90_init_data_pump(v90_law);
    rx = v90_init_data_pump(v90_law);
    if (!whole_tx || !chunked_tx || !rx) {
        fprintf(stderr, "V.90 data codeword state initialization failed\n");
        goto done;
    }

    if (v90_tx_codewords(whole_tx, whole, OCTETS, input, OCTETS) != OCTETS) {
        fprintf(stderr, "V.90 whole-buffer data mapping failed\n");
        goto done;
    }
    for (size_t i = 0; i < sizeof(chunk_sizes) / sizeof(chunk_sizes[0]); i++) {
        int n = chunk_sizes[i];
        if (v90_tx_codewords(chunked_tx, chunked + pos, n, input + pos, n) != n) {
            fprintf(stderr, "V.90 chunked data mapping failed at offset %d\n", pos);
            goto done;
        }
        pos += n;
    }
    if (pos != OCTETS || memcmp(whole, chunked, OCTETS) != 0) {
        fprintf(stderr, "V.90 data mapping changed across packet chunking\n");
        goto done;
    }

    v90_reset_data_mode(chunked_tx);
    if (v90_tx_codewords(chunked_tx, repeated, OCTETS, input, OCTETS) != OCTETS
        || memcmp(whole, repeated, OCTETS) != 0) {
        fprintf(stderr, "V.90 data mapper reset did not reproduce the initial stream\n");
        goto done;
    }
    if (v90_rx_codewords(rx, decoded, OCTETS, whole, OCTETS) != OCTETS
        || memcmp(input, decoded, OCTETS) != 0) {
        fprintf(stderr, "V.90 data codeword round trip failed\n");
        goto done;
    }

    vpcm_log("PASS: V.90 data codeword state and chunking (%s, octets=%d)",
             law_name, OCTETS);
    ok = true;

done:
    if (whole_tx)
        v90_free(whole_tx);
    if (chunked_tx)
        v90_free(chunked_tx);
    if (rx)
        v90_free(rx);
    return ok;
}

static bool test_v90_strict_receiver_events(v91_law_t law)
{
    /* Sized against §9.3.1.4's ceiling (TRN1d up to 32000T) rather than the
     * current default, and generously, because the counter is not reset
     * between the successive phase-spin loops below -- it is a cumulative
     * budget for the whole of Phase 3. */
    enum { MAX_SYMBOLS = 60000 };
    static const int first_trn_ucode[6] = {1, 96, 127, 127, 127, 127};
    static const bool first_trn_positive[6] = {true, false, true, false, true, false};
    static const int first_b1_ucode[6] = {1, 64, 31, 112, 127, 127};
    static const bool first_b1_positive[6] = {true, false, true, false, true, false};
    static const int first_data_ucode[6] = {111, 91, 107, 113, 127, 127};
    static const bool first_data_positive[6] = {true, true, true, true, false, false};
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    v90_state_t *tx = NULL;
    vpcm_cp_frame_t cp;
    vpcm_cp_frame_t data_cp;
    uint8_t mp_bits[256];
    uint8_t data_codewords[6];
    const uint8_t data_bytes[4] = {0xA5, 0x5A, 0xC3, 0x3C};
    uint8_t long_data[400];
    uint8_t codeword;
    uint16_t crc;
    int mp_nbits;
    int symbols = 0;
    bool first_trn_mismatch = false;
    bool first_b1_mismatch = false;
    bool ok = false;

    vpcm_log("Test: V.90 strict receiver-driven transitions (%s)", law_name);
    tx = v90_init_data_pump(v90_law);
    if (!tx)
        goto done;
    vpcm_cp_init(&cp);
    cp.v90_compatibility = false; /* Table 14 bit 19: CPt */
    cp.drn = 9;
    cp.codec_alaw = (law == V91_LAW_ALAW);
    cp.upstream_rate_mask = 0x1FFF;
    cp.constellation_count = 2;
    for (int i = 0; i < VPCM_CP_FRAME_INTERVALS; i++)
        cp.dfi[i] = (uint8_t)(i & 1);
    vpcm_cp_enable_odd_ucodes(cp.masks[0]);
    vpcm_cp_enable_all_ucodes(cp.masks[1]);
    data_cp = cp;
    data_cp.v90_compatibility = true; /* Table 14 bit 19: data-mode CP */
    v90_start_phase3(tx, 66);
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_J)) {
        fprintf(stderr, "V.90 strict event test could not accept Ja\n");
        goto done;
    }
    symbols = 0;                /* per-stage bounds, not cumulative */
    while (v90_get_tx_phase(tx) != V90_TX_JD && symbols++ < MAX_SYMBOLS)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_JD) {
        fprintf(stderr, "V.90 strict event test did not reach Jd\n");
        goto done;
    }

    if (v90_handle_rx_event(tx, V90_RX_EVENT_J)
        || v90_handle_rx_event(tx, V90_RX_EVENT_J_PRIME)) {
        fprintf(stderr, "V.90 strict event test accepted J/J' as an S transition\n");
        goto done;
    }
    for (int i = 0; i < 144; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_JD) {
        fprintf(stderr, "V.90 Jd advanced without a strict S event\n");
        goto done;
    }
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_S)) {
        fprintf(stderr, "V.90 strict event test rejected S during Jd\n");
        goto done;
    }

    symbols = 0;                /* per-stage bounds below, not cumulative */
    while (v90_get_tx_phase(tx) != V90_TX_RI && symbols++ < MAX_SYMBOLS)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_RI) {
        fprintf(stderr, "V.90 strict event test did not reach Ri\n");
        goto done;
    }
    for (int i = 0; i < 192; i++) {
        bool positive = (i % 6) < 3;

        v90_phase3_tx_codewords(tx, &codeword, 1);
        if (codeword != v90_codeword_compose(v90_law, 66, positive)) {
            fprintf(stderr,
                    "V.90 initial Ri mismatch at symbol %d (0x%02X)\n",
                    i, codeword);
            goto done;
        }
    }
    if (v90_get_tx_phase(tx) != V90_TX_RI) {
        fprintf(stderr, "V.90 strict event test left Ri before CPt\n");
        goto done;
    }
    if (v90_handle_rx_event(tx, V90_RX_EVENT_J)
        || v90_handle_rx_event(tx, V90_RX_EVENT_CP_INVALID)) {
        fprintf(stderr, "V.90 strict event test accepted an invalid Phase 4 event\n");
        goto done;
    }
    for (int i = 0; i < 256; i++) {
        bool positive = (i % 6) < 3;

        v90_phase3_tx_codewords(tx, &codeword, 1);
        if (codeword != v90_codeword_compose(v90_law, 66, positive)) {
            fprintf(stderr,
                    "V.90 continued Ri mismatch at symbol %d (0x%02X)\n",
                    i, codeword);
            goto done;
        }
    }
    if (v90_get_tx_phase(tx) != V90_TX_RI) {
        fprintf(stderr, "V.90 Ri advanced before a valid CP event\n");
        goto done;
    }
    if (!v90_set_phase4_cp(tx, &cp)) {
        fprintf(stderr, "V.90 strict event test could not configure CPt mapper\n");
        goto done;
    }
    {
        vpcm_cp_frame_t early_cp_prime = data_cp;

        early_cp_prime.acknowledge = true;
        if (v90_set_phase4_cp(tx, &early_cp_prime)) {
            fprintf(stderr, "V.90 strict event test accepted CP' before MP\n");
            goto done;
        }
    }
    mp_nbits = v90_copy_phase4_mp_bits(tx, mp_bits, (int)sizeof(mp_bits));
    if (mp_nbits != 102 || mp_bits[17] != 0 || mp_bits[18] != 0
        || mp_bits[33] != 0 || mp_bits[34] != 0 || mp_bits[51] != 0
        || mp_bits[68] != 0 || mp_bits[85] != 0) {
        fprintf(stderr, "V.90 Type-0 MP layout/padding is invalid (bits=%d)\n", mp_nbits);
        goto done;
    }
    for (int i = 0; i < 17; i++) {
        if (mp_bits[i] != 1) {
            fprintf(stderr, "V.90 Type-0 MP sync field is invalid\n");
            goto done;
        }
    }
    crc = 0xFFFF;
    for (int start = 17; start < 68; start += 17) {
        for (int bit = start + 1; bit <= start + 16; bit++)
            crc = crc_itu16_bits(mp_bits[bit], 1, crc);
    }
    for (int i = 0; i < 16; i++) {
        if (mp_bits[69 + i] != ((crc >> i) & 1)) {
            fprintf(stderr, "V.90 Type-0 MP CRC field is invalid\n");
            goto done;
        }
    }
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_CP_VALID)) {
        fprintf(stderr, "V.90 strict event test rejected valid CP during Ri\n");
        goto done;
    }
    /* ITU-T V.90 §8.6.4: barred R is "4 repetitions of the 6-symbol sequence
     * - - - + + +", so it must begin on a frame boundary.  CPt is accepted here
     * after 256 unbarred Ri symbols, which is not a whole number of
     * 6-symbol periods (256 % 6 = 4).  Per §9.4.1.1 (Ri is a *minimum* of 192T)
     * the digital modem completes the current +++--- period first, so 2 more
     * unbarred symbols precede the 24T barred R (see phase4_ri_align_remaining
     * in v90.c).  Sending barred R mid-period would not be "4 repetitions of
     * the 6-symbol sequence" and, per the §8.6.4 NOTE, could not be recognized
     * as the R-to-barred-R event by the polarity-independent analogue receiver. */
    {
        int align = (6 - (256 % 6)) % 6;

        for (int a = 0; a < align; a++) {
            bool positive = ((256 + a) % 6) < 3;

            v90_phase3_tx_codewords(tx, &codeword, 1);
            if (codeword != v90_codeword_compose(v90_law, 66, positive)) {
                fprintf(stderr,
                        "V.90 Ri frame-alignment mismatch at symbol %d (0x%02X)\n",
                        a, codeword);
                goto done;
            }
        }
    }
    for (int i = 0; i < 24; i++) {
        bool positive = (i % 6) >= 3;

        v90_phase3_tx_codewords(tx, &codeword, 1);
        if (codeword != v90_codeword_compose(v90_law, 66, positive)) {
            fprintf(stderr,
                    "V.90 post-CP barred Ri mismatch at symbol %d (0x%02X)\n",
                    i, codeword);
            goto done;
        }
    }
    /* ITU-T V.90 §9.4.1.2: TRN2d is a *minimum* of 2040T; §9.4.1.3 requires MP
     * within 2000 ms (16000T) of starting TRN2d.  The digital modem may choose
     * any length in that window (currently V90_TRN2D_SYMBOLS), so pump until the
     * phase advances rather than assuming the minimum — validating every symbol
     * stays inside the negotiated constellation and that the first six form the
     * zero-state mapping vector.  The 16000T bound also enforces the §9.4.1.3
     * ceiling: if TRN2d never yields to MP within it, the test fails below. */
    for (int i = 0; v90_get_tx_phase(tx) == V90_TX_TRN2D && i < 16000; i++) {
        int ucode;
        int constellation;

        v90_phase3_tx_codewords(tx, &codeword, 1);
        if (i < 6
            && codeword != v91_ucode_to_codeword(law,
                                                 first_trn_ucode[i],
                                                 first_trn_positive[i])) {
            fprintf(stderr,
                    "V.90 first TRN2d vector[%d] actual ucode=%d positive=%d\n",
                    i,
                    v91_codeword_to_ucode(law, codeword),
                    (codeword & 0x80) != 0);
            first_trn_mismatch = true;
        }
        if (i == 5 && first_trn_mismatch) {
            fprintf(stderr,
                    "V.90 first TRN2d mapping frame mismatched the zero-state vector\n");
            goto done;
        }
        ucode = v91_codeword_to_ucode(law, codeword);
        constellation = cp.dfi[i % VPCM_CP_FRAME_INTERVALS];
        if (ucode < 0 || !vpcm_cp_mask_get(cp.masks[constellation], ucode)) {
            fprintf(stderr, "V.90 TRN2d symbol escaped negotiated constellation\n");
            goto done;
        }
    }
    if (v90_get_tx_phase(tx) != V90_TX_MP) {
        fprintf(stderr, "V.90 valid CPt did not advance TRN2d to MP\n");
        goto done;
    }

    /* D=17 gives a 102-bit MP: six mapping frames, 36 symbols.  MP must
     * continue with acknowledge clear until the data-mode CP arrives. */
    for (int i = 0; i < 36; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    mp_nbits = v90_copy_phase4_mp_bits(tx, mp_bits, (int)sizeof(mp_bits));
    if (v90_get_tx_phase(tx) != V90_TX_MP || mp_nbits != 102 || mp_bits[33] != 0) {
        fprintf(stderr, "V.90 transmitter acknowledged before receiving data-mode CP\n");
        goto done;
    }
    if (v90_handle_rx_event(tx, V90_RX_EVENT_E)) {
        fprintf(stderr, "V.90 transmitter accepted E before starting MP'\n");
        goto done;
    }

    for (int i = 0; i < 6; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (!v90_set_phase4_cp(tx, &data_cp)
        || !v90_handle_rx_event(tx, V90_RX_EVENT_CP_VALID)) {
        fprintf(stderr, "V.90 strict event test rejected data-mode CP\n");
        goto done;
    }
    for (int i = 0; i < 30; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    mp_nbits = v90_copy_phase4_mp_bits(tx, mp_bits, (int)sizeof(mp_bits));
    if (v90_get_tx_phase(tx) != V90_TX_MP || mp_nbits != 102 || mp_bits[33] != 1) {
        fprintf(stderr, "V.90 transmitter did not change MP to MP' after data-mode CP\n");
        goto done;
    }

    for (int i = 0; i < 6; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    {
        vpcm_cp_frame_t mismatched_cp = data_cp;

        mismatched_cp.acknowledge = true;
        mismatched_cp.drn++;
        if (v90_set_phase4_cp(tx, &mismatched_cp)) {
            fprintf(stderr, "V.90 transmitter accepted CP' with changed mapper parameters\n");
            goto done;
        }
    }
    if (law == V91_LAW_ULAW) {
        if (!v90_handle_rx_event(tx, V90_RX_EVENT_E)) {
            fprintf(stderr, "V.90 strict event test rejected 20-bit E during MP'\n");
            goto done;
        }
    } else {
        data_cp.acknowledge = true;
        if (!v90_set_phase4_cp(tx, &data_cp)
            || !v90_handle_rx_event(tx, V90_RX_EVENT_CP_VALID)) {
            fprintf(stderr, "V.90 strict event test rejected matching CP'\n");
            goto done;
        }
    }
    symbols = 0;
    while (v90_get_tx_phase(tx) == V90_TX_MP && symbols++ < 200)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_ED) {
        fprintf(stderr, "V.90 CP'/E did not terminate MP' at a frame boundary\n");
        goto done;
    }
    for (int i = 0; i < 12; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_B1D) {
        fprintf(stderr, "V.90 Ed did not contain exactly two mapping frames\n");
        goto done;
    }

    for (int i = 0; i < 288; i++) {
        int ucode;
        int constellation;

        v90_phase3_tx_codewords(tx, &codeword, 1);
        if (i < 6
            && codeword != v91_ucode_to_codeword(law,
                                                 first_b1_ucode[i],
                                                 first_b1_positive[i])) {
            fprintf(stderr,
                    "V.90 first B1d vector[%d] actual ucode=%d positive=%d\n",
                    i,
                    v91_codeword_to_ucode(law, codeword),
                    (codeword & 0x80) != 0);
            first_b1_mismatch = true;
        }
        if (i == 5 && first_b1_mismatch) {
            fprintf(stderr,
                    "V.90 first B1d frame mismatched the zero-state data vector\n");
            goto done;
        }
        ucode = v91_codeword_to_ucode(law, codeword);
        constellation = data_cp.dfi[i % VPCM_CP_FRAME_INTERVALS];
        if (ucode < 0
            || !vpcm_cp_mask_get(data_cp.masks[constellation], ucode)) {
            fprintf(stderr, "V.90 B1d symbol escaped data-mode constellation\n");
            goto done;
        }
    }
    if (v90_get_tx_phase(tx) != V90_TX_DATA
        || !v90_training_complete(tx)
        || v90_data_bits_per_frame(tx) != 29
        || v90_data_input_bytes_needed(tx) != 4) {
        fprintf(stderr, "V.90 B1d did not enter negotiated 38666-bit/s data mode\n");
        goto done;
    }
    {
        int consumed = 0;
        bool first_data_mismatch = false;

        if (v90_tx_data_frame_codewords(tx,
                                        data_codewords,
                                        data_bytes,
                                        (int)sizeof(data_bytes),
                                        &consumed,
                                        false) != 6
            || consumed != 4
            || v90_data_input_bytes_needed(tx) != 4) {
            fprintf(stderr, "V.90 negotiated mapper consumed the wrong number of payload bits\n");
            goto done;
        }
        for (int i = 0; i < 6; i++) {
            int ucode = v91_codeword_to_ucode(law, data_codewords[i]);
            int constellation = data_cp.dfi[i];

            if (data_codewords[i]
                    != v91_ucode_to_codeword(law,
                                             first_data_ucode[i],
                                             first_data_positive[i])) {
                fprintf(stderr,
                        "V.90 first payload vector[%d] actual ucode=%d positive=%d\n",
                        i,
                        ucode,
                        (data_codewords[i] & 0x80) != 0);
                first_data_mismatch = true;
            }
            if (ucode < 0
                || !vpcm_cp_mask_get(data_cp.masks[constellation], ucode)) {
                fprintf(stderr, "V.90 payload symbol escaped data-mode constellation\n");
                goto done;
            }
        }
        if (first_data_mismatch) {
            fprintf(stderr,
                    "V.90 first payload frame mismatched B1d-continuous vector\n");
            goto done;
        }
    }
    fill_pattern(long_data, (int)sizeof(long_data), 0x90DA7A11U);
    {
        int total_consumed = 0;

        for (int frame = 0; frame < 100; frame++) {
            int consumed = 0;

            if (v90_tx_data_frame_codewords(tx,
                                            data_codewords,
                                            long_data + total_consumed,
                                            (int)sizeof(long_data) - total_consumed,
                                            &consumed,
                                            false) != 6) {
                fprintf(stderr, "V.90 negotiated mapper stalled during long-run packing\n");
                goto done;
            }
            total_consumed += consumed;
            for (int i = 0; i < 6; i++) {
                int ucode = v91_codeword_to_ucode(law, data_codewords[i]);
                int constellation = data_cp.dfi[i];

                if (ucode < 0
                    || !vpcm_cp_mask_get(data_cp.masks[constellation], ucode)) {
                    fprintf(stderr, "V.90 long-run payload escaped negotiated constellation\n");
                    goto done;
                }
            }
        }
        if (total_consumed != 363 || v90_data_input_bytes_needed(tx) != 3) {
            fprintf(stderr,
                    "V.90 long-run mapper bit reservoir drifted (bytes=%d, need=%d)\n",
                    total_consumed, v90_data_input_bytes_needed(tx));
            goto done;
        }
    }

    vpcm_log("PASS: V.90 strict receiver-driven transitions (%s)", law_name);
    ok = true;

done:
    if (tx)
        v90_free(tx);
    return ok;
}

typedef struct {
    int count;
    vpcm_cp_frame_t frame;
} v90_cp_test_capture_t;

static void v90_cp_test_frame_handler(void *user_data, const vpcm_cp_diag_t *diag)
{
    v90_cp_test_capture_t *capture = (v90_cp_test_capture_t *)user_data;

    if (!capture || !diag)
        return;
    capture->count++;
    capture->frame = diag->frame;
}

static bool test_v90_shaped_phase4(v91_law_t law)
{
    /* Sized against §9.3.1.4's ceiling (TRN1d up to 32000T) rather than the
     * current default, and generously, because the counter is not reset
     * between the successive phase-spin loops below -- it is a cumulative
     * budget for the whole of Phase 3. */
    enum { MAX_SYMBOLS = 60000 };
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    int first_magnitudes[3][VPCM_CP_FRAME_INTERVALS] = {{0}};

    vpcm_log("Test: V.90 shaped CPt Phase 4 Sr=1/2/3 ld=0..3 (%s)", law_name);
    for (int sr = 1; sr <= 3; sr++) {
        for (int lookahead = 0; lookahead <= 3; lookahead++) {
            for (int drn = 4; drn <= 22 - sr; drn++) {
                vpcm_cp_frame_t cpt;
                v90_state_t *tx = v90_init_data_pump(v90_law);
                uint8_t mp_bits[256];
                int mp_nbits;

                if (!tx)
                    return false;
                vpcm_cp_init(&cpt);
                cpt.v90_compatibility = false;
                cpt.codec_alaw = (law == V91_LAW_ALAW);
                cpt.upstream_rate_mask = 0x1FFF;
                cpt.shaping_redundancy = (uint8_t)sr;
                cpt.shaping_lookahead = (uint8_t)lookahead;
                cpt.drn = (uint8_t)drn;
                vpcm_cp_enable_all_ucodes(cpt.masks[0]);
                if (!v90_set_phase4_cp(tx, &cpt)) {
                    fprintf(stderr,
                            "V.90 rejected valid shaped CPt rate Sr=%d ld=%d drn=%d\n",
                            sr, lookahead, drn);
                    v90_free(tx);
                    return false;
                }
                mp_nbits = v90_copy_phase4_mp_bits(tx,
                                                   mp_bits,
                                                   (int)sizeof(mp_bits));
                if (mp_nbits <= 0 || mp_nbits % (drn + 8) != 0) {
                    fprintf(stderr,
                            "V.90 shaped MP padding is not frame aligned Sr=%d ld=%d drn=%d\n",
                            sr, lookahead, drn);
                    v90_free(tx);
                    return false;
                }
                v90_free(tx);
            }
        }
    }
    for (int sr = 1; sr <= 3; sr++) {
        for (int lookahead = 0; lookahead <= 3; lookahead++) {
            v90_state_t *tx = v90_init_data_pump(v90_law);
            vpcm_cp_frame_t cpt;
            vpcm_cp_frame_t data_cp;
            uint8_t mp_bits[256];
            uint8_t codeword = 0;
            uint8_t mapped_frame[VPCM_CP_FRAME_INTERVALS];
            uint8_t demapped_bits[32];
            uint32_t demap_scrambler = 0;
            v90_shaped_rx_state_t demap_shaper = {0};
            uint32_t expected_sign_scrambler = 0;
            v90_shaped_rx_state_t sign_shaper = {0};
            int symbols = 0;
            int mp_nbits;
            int ed_symbols = 0;
            int delay_frames = (lookahead + sr - 1) / sr;
            bool failed = false;

            if (!tx)
                return false;
            vpcm_cp_init(&cpt);
            cpt.v90_compatibility = false;
            cpt.drn = 9;
            cpt.codec_alaw = (law == V91_LAW_ALAW);
            cpt.upstream_rate_mask = 0x1FFF;
            cpt.constellation_count = 2;
            cpt.shaping_redundancy = (uint8_t)sr;
            cpt.shaping_lookahead = (uint8_t)lookahead;
            cpt.shaping_a1_q1_6 = 0x18;
            cpt.shaping_a2_q1_6 = 0xF0;
            cpt.shaping_b1_q1_6 = 0x10;
            cpt.shaping_b2_q1_6 = 0xF8;
            for (int i = 0; i < VPCM_CP_FRAME_INTERVALS; i++)
                cpt.dfi[i] = (uint8_t)(i & 1);
            vpcm_cp_enable_odd_ucodes(cpt.masks[0]);
            vpcm_cp_enable_all_ucodes(cpt.masks[1]);
            data_cp = cpt;
            data_cp.v90_compatibility = true;
            data_cp.shaping_redundancy = 0;
            data_cp.shaping_lookahead = 0;

            v90_start_phase3(tx, 66);
            if (!v90_handle_rx_event(tx, V90_RX_EVENT_J)) {
                failed = true;
                goto shaped_phase4_done;
            }
            while (v90_get_tx_phase(tx) != V90_TX_JD
                   && symbols++ < MAX_SYMBOLS) {
                v90_phase3_tx_codewords(tx, &codeword, 1);
            }
            if (v90_get_tx_phase(tx) != V90_TX_JD
                || !v90_handle_rx_event(tx, V90_RX_EVENT_S)) {
                failed = true;
                goto shaped_phase4_done;
            }
            while (v90_get_tx_phase(tx) != V90_TX_RI
                   && symbols++ < MAX_SYMBOLS) {
                v90_phase3_tx_codewords(tx, &codeword, 1);
            }
            if (v90_get_tx_phase(tx) != V90_TX_RI) {
                failed = true;
                goto shaped_phase4_done;
            }
            for (int i = 0; i < 192; i++)
                v90_phase3_tx_codewords(tx, &codeword, 1);
            if (!v90_set_phase4_cp(tx, &cpt)
                || !v90_handle_rx_event(tx, V90_RX_EVENT_CP_VALID)) {
                failed = true;
                goto shaped_phase4_done;
            }
            for (int i = 0; i < 24; i++)
                v90_phase3_tx_codewords(tx, &codeword, 1);
            if (v90_get_tx_phase(tx) != V90_TX_TRN2D) {
                fprintf(stderr,
                        "V.90 shaped CPt did not complete barred Ri Sr=%d ld=%d\n",
                        sr, lookahead);
                failed = true;
                goto shaped_phase4_done;
            }
            /* Exercise every emitted training symbol and wait for the
             * configured transmitter to advance to MP, including optional
             * extended interop durations, while retaining the normative
             * 16000T upper bound from V.90 §9.4.1.3. */
            for (int i = 0;
                 v90_get_tx_phase(tx) == V90_TX_TRN2D && i < 16000;
                 i++) {
                int ucode;
                int constellation;

                v90_phase3_tx_codewords(tx, &codeword, 1);
                mapped_frame[i % VPCM_CP_FRAME_INTERVALS] = codeword;
                ucode = v91_codeword_to_ucode(law, codeword);
                constellation = cpt.dfi[i % VPCM_CP_FRAME_INTERVALS];
                if (ucode < 0
                    || !vpcm_cp_mask_get(cpt.masks[constellation], ucode)) {
                    fprintf(stderr,
                            "V.90 shaped TRN2d escaped CPt constellation Sr=%d ld=%d\n",
                            sr, lookahead);
                    failed = true;
                    goto shaped_phase4_done;
                }
                if (i < VPCM_CP_FRAME_INTERVALS) {
                    if (lookahead == 0) {
                        first_magnitudes[sr - 1][i] = ucode;
                    } else if (ucode != first_magnitudes[sr - 1][i]) {
                        fprintf(stderr,
                                "V.90 first TRN2d magnitudes changed with ld Sr=%d interval=%d\n",
                                sr, i);
                        failed = true;
                        goto shaped_phase4_done;
                    }
                }
                if ((i % VPCM_CP_FRAME_INTERVALS)
                       == VPCM_CP_FRAME_INTERVALS - 1) {
                    int got = v90_demap_shaped_frame(
                        v90_law,
                        &cpt,
                        cpt.drn + 8,
                        &demap_scrambler,
                        &demap_shaper,
                        mapped_frame,
                        demapped_bits);

                    if (got != cpt.drn + 8) {
                        fprintf(stderr,
                                "V.90 shaped TRN2d demap rejected frame Sr=%d frame=%d\n",
                                sr, i / VPCM_CP_FRAME_INTERVALS);
                        failed = true;
                        goto shaped_phase4_done;
                    }
                    for (int bit = 0; bit < got; bit++) {
                        if (demapped_bits[bit] != 1) {
                            fprintf(stderr,
                                    "V.90 shaped TRN2d demap bit mismatch Sr=%d frame=%d bit=%d\n",
                                    sr, i / VPCM_CP_FRAME_INTERVALS, bit);
                            failed = true;
                            goto shaped_phase4_done;
                        }
                    }
                    {
                        uint8_t signs[VPCM_CP_FRAME_INTERVALS];
                        uint8_t recovered_sign_bits[5];
                        uint8_t expected_sign_bits[5];
                        int sign_bits = VPCM_CP_FRAME_INTERVALS - sr;
                        int expected_count = 0;

                        for (int sym = 0;
                             sym < VPCM_CP_FRAME_INTERVALS;
                             sym++) {
                            signs[sym] = mapped_frame[sym] >> 7;
                        }
                        if (v90_demap_shaped_sign_frame(
                                &cpt,
                                &sign_shaper,
                                signs,
                                recovered_sign_bits) != sign_bits) {
                            fprintf(stderr,
                                    "V.90 shaped TRN2d sign inverse rejected Sr=%d frame=%d\n",
                                    sr,
                                    i / VPCM_CP_FRAME_INTERVALS);
                            failed = true;
                            goto shaped_phase4_done;
                        }
                        for (int bit = 0; bit < cpt.drn + 8; bit++) {
                            int feedback = ((expected_sign_scrambler >> 22)
                                          ^ (expected_sign_scrambler >> 17))
                                         & 1;
                            int scrambled = 1 ^ feedback;

                            expected_sign_scrambler =
                                ((expected_sign_scrambler << 1) | scrambled)
                                & 0x7FFFFF;
                            if (bit < sign_bits)
                                expected_sign_bits[expected_count++] =
                                    (uint8_t)scrambled;
                        }
                        for (int bit = 0; bit < sign_bits; bit++) {
                            if (recovered_sign_bits[bit]
                                != expected_sign_bits[bit]) {
                                fprintf(stderr,
                                        "V.90 shaped TRN2d sign inverse mismatch Sr=%d frame=%d bit=%d\n",
                                        sr,
                                        i / VPCM_CP_FRAME_INTERVALS,
                                        bit);
                                failed = true;
                                goto shaped_phase4_done;
                            }
                        }
                    }
                }
            }
            if (v90_get_tx_phase(tx) != V90_TX_MP
                || !v90_set_phase4_cp(tx, &data_cp)
                || !v90_handle_rx_event(tx, V90_RX_EVENT_CP_VALID)) {
                failed = true;
                goto shaped_phase4_done;
            }
            for (int i = 0; i < 500; i++) {
                v90_phase3_tx_codewords(tx, &codeword, 1);
                mp_nbits = v90_copy_phase4_mp_bits(tx,
                                                   mp_bits,
                                                   (int)sizeof(mp_bits));
                if (mp_nbits > 33 && mp_bits[33] == 1)
                    break;
            }
            mp_nbits = v90_copy_phase4_mp_bits(tx,
                                               mp_bits,
                                               (int)sizeof(mp_bits));
            if (mp_nbits <= 33 || mp_bits[33] != 1
                || !v90_handle_rx_event(tx, V90_RX_EVENT_E)) {
                fprintf(stderr,
                        "V.90 shaped MP did not reach acknowledged MP' Sr=%d ld=%d\n",
                        sr, lookahead);
                failed = true;
                goto shaped_phase4_done;
            }
            symbols = 0;
            while (v90_get_tx_phase(tx) == V90_TX_MP && symbols++ < 500)
                v90_phase3_tx_codewords(tx, &codeword, 1);
            if (v90_get_tx_phase(tx) != V90_TX_ED) {
                failed = true;
                goto shaped_phase4_done;
            }
            while (v90_get_tx_phase(tx) == V90_TX_ED && ed_symbols < 30) {
                int ucode;
                int constellation;

                v90_phase3_tx_codewords(tx, &codeword, 1);
                ucode = v91_codeword_to_ucode(law, codeword);
                constellation = cpt.dfi[ed_symbols % VPCM_CP_FRAME_INTERVALS];
                if (ucode < 0
                    || !vpcm_cp_mask_get(cpt.masks[constellation], ucode)) {
                    failed = true;
                    goto shaped_phase4_done;
                }
                ed_symbols++;
            }
            if (v90_get_tx_phase(tx) != V90_TX_B1D
                || ed_symbols != 12
                              + delay_frames * VPCM_CP_FRAME_INTERVALS) {
                fprintf(stderr,
                        "V.90 shaped Ed drain length wrong Sr=%d ld=%d symbols=%d\n",
                        sr, lookahead, ed_symbols);
                failed = true;
            }

shaped_phase4_done:
            v90_free(tx);
            if (failed)
                return false;
        }
    }
    for (int sr = 1; sr <= 3; sr++) {
        vpcm_cp_frame_t cpt;
        v90_state_t *valid = v90_init_data_pump(v90_law);
        v90_state_t *invalid = v90_init_data_pump(v90_law);

        if (!valid || !invalid) {
            if (valid)
                v90_free(valid);
            if (invalid)
                v90_free(invalid);
            return false;
        }
        vpcm_cp_init(&cpt);
        cpt.v90_compatibility = false;
        cpt.codec_alaw = (law == V91_LAW_ALAW);
        cpt.upstream_rate_mask = 0x1FFF;
        cpt.shaping_redundancy = (uint8_t)sr;
        cpt.shaping_lookahead = 1;
        cpt.drn = (uint8_t)(22 - sr);
        vpcm_cp_enable_all_ucodes(cpt.masks[0]);
        if (!v90_set_phase4_cp(valid, &cpt)) {
            fprintf(stderr, "V.90 rejected valid Table 17 boundary Sr=%d drn=%d\n",
                    sr, cpt.drn);
            v90_free(valid);
            v90_free(invalid);
            return false;
        }
        cpt.drn++;
        if (v90_set_phase4_cp(invalid, &cpt)) {
            fprintf(stderr, "V.90 accepted out-of-range Table 17 K Sr=%d drn=%d\n",
                    sr, cpt.drn);
            v90_free(valid);
            v90_free(invalid);
            return false;
        }
        v90_free(valid);
        v90_free(invalid);
    }
    vpcm_log("PASS: V.90 shaped CPt Phase 4 Sr=1/2/3 ld=0..3 (%s)", law_name);
    return true;
}

static bool test_v90_codec_output_constellation_mapping(void)
{
    /* Exact one-constellation shape recovered from the SmartLink CPt.  The
     * first set is what the digital modem must put on its mu-law bearer; the
     * second set is the corresponding A-law codec-output constellation used
     * by the analogue modem and by the spectral-shaping metric. */
    static const int transmitter_ucodes[8] = {
        2, 43, 55, 61, 71, 74, 78, 81
    };
    static const int codec_output_ucodes[8] = {
        11, 30, 42, 49, 55, 61, 67, 68
    };
    vpcm_cp_frame_t cpt;
    v90_shaped_rx_state_t initial = {0};
    v90_state_t *tx = NULL;
    uint8_t codewords[VPCM_CP_FRAME_INTERVALS];
    bool ok = false;

    vpcm_log("Test: V.90 Table-14 transmitter versus codec-output constellations");
    vpcm_cp_init(&cpt);
    cpt.v90_compatibility = false;
    cpt.drn = 15;
    cpt.codec_alaw = true;
    cpt.upstream_rate_mask = 0x1FFF;
    cpt.shaping_redundancy = 1;
    cpt.shaping_lookahead = 1;
    cpt.trn1d_gain_q3_13 = 0x2FA3;
    cpt.shaping_a1_q1_6 = 0x40;
    cpt.codec_constellations_differ = true;
    memset(cpt.masks[0], 0, sizeof(cpt.masks[0]));
    memset(cpt.codec_masks[0], 0, sizeof(cpt.codec_masks[0]));
    for (int i = 0; i < 8; i++) {
        vpcm_cp_mask_set(cpt.masks[0], transmitter_ucodes[i], true);
        vpcm_cp_mask_set(cpt.codec_masks[0], codec_output_ucodes[i], true);
    }

    tx = v90_init_data_pump(V90_LAW_ULAW);
    if (!tx || !v90_set_phase4_cp(tx, &cpt)) {
        fprintf(stderr,
                "V.90 rejected the live cardinality-matched CPt masks\n");
        goto done;
    }
    if (v90_generate_trn2d_codewords(V90_LAW_ULAW,
                                     &cpt,
                                     &initial,
                                     1,
                                     codewords,
                                     (int)sizeof(codewords))
            != VPCM_CP_FRAME_INTERVALS) {
        fprintf(stderr,
                "V.90 could not generate the live codec-differ TRN2d frame\n");
        goto done;
    }
    for (int i = 0; i < VPCM_CP_FRAME_INTERVALS; i++) {
        int ucode = v91_codeword_to_ucode(V91_LAW_ULAW, codewords[i]);

        if (ucode < 0 || !vpcm_cp_mask_get(cpt.masks[0], ucode)) {
            fprintf(stderr,
                    "V.90 TRN2d interval %d emitted Ucode %d outside the transmitter mask\n",
                    i, ucode);
            goto done;
        }
    }

    /* A corresponding output mask without one point cannot describe every
     * transmitter label and must not configure a live mapper. */
    vpcm_cp_mask_set(cpt.codec_masks[0], codec_output_ucodes[0], false);
    if (v90_set_phase4_cp(tx, &cpt)) {
        fprintf(stderr,
                "V.90 accepted mismatched transmitter/output cardinalities\n");
        goto done;
    }

    vpcm_log("PASS: V.90 transmits primary masks and shapes against codec-output masks");
    ok = true;

done:
    if (tx)
        v90_free(tx);
    return ok;
}

static bool test_v90_smartlink_dummy_cpt_repair(void)
{
    static const int leaked_tx_ucodes[] = {
        0, 71, 72, 73, 74, 75, 76, 77, 78
    };
    static const int leaked_codec_ucodes[] = {
        71, 72, 73, 74, 75, 76, 77, 78, 83, 122
    };
    vpcm_cp_frame_t cpt;
    vpcm_cp_frame_t near_miss;
    v90_state_t *tx = NULL;
    bool ok = false;

    vpcm_log("Test: SmartLink failed-design dummy CPt fingerprint repair");
    vpcm_cp_init(&cpt);
    cpt.v90_compatibility = false;
    cpt.drn = 15;
    cpt.codec_alaw = true;
    cpt.shaping_redundancy = 1;
    cpt.shaping_lookahead = 1;
    cpt.trn1d_gain_q3_13 = 0x2000;
    cpt.shaping_a1_q1_6 = 0x40;
    cpt.upstream_rate_mask = 0x1FFF;
    cpt.codec_constellations_differ = true;
    for (int i = 0;
         i < (int)(sizeof(leaked_tx_ucodes) / sizeof(leaked_tx_ucodes[0]));
         i++)
        vpcm_cp_mask_set(cpt.masks[0], leaked_tx_ucodes[i], true);
    for (int i = 0;
         i < (int)(sizeof(leaked_codec_ucodes)
                   / sizeof(leaked_codec_ucodes[0]));
         i++)
        vpcm_cp_mask_set(cpt.codec_masks[0], leaked_codec_ucodes[i], true);
    near_miss = cpt;
    vpcm_cp_mask_set(near_miss.masks[0], 70, true);

    tx = v90_init_data_pump(V90_LAW_ULAW);
    if (!tx) {
        fprintf(stderr, "SmartLink dummy repair could not allocate a mapper\n");
        goto done;
    }
    if (v90_set_phase4_cp(tx, &cpt)) {
        fprintf(stderr,
                "SmartLink leaked dummy CPt unexpectedly configured TRN2d\n");
        goto done;
    }
    if (v90_repair_smartlink_dummy_cpt(&near_miss)) {
        fprintf(stderr, "SmartLink dummy repair accepted a non-fingerprint mask\n");
        goto done;
    }
    if (!v90_repair_smartlink_dummy_cpt(&cpt)
        || !vpcm_cp_validate(&cpt, NULL, 0)
        || vpcm_cp_mask_population(cpt.masks[0]) != 8
        || vpcm_cp_mask_population(cpt.codec_masks[0]) != 8) {
        fprintf(stderr, "SmartLink dummy CPt repair did not produce valid 8-point masks\n");
        goto done;
    }
    for (int ucode = 0; ucode < VPCM_CP_MASK_BITS; ucode++) {
        bool expected = ucode >= 71 && ucode <= 78;

        if (vpcm_cp_mask_get(cpt.masks[0], ucode) != expected
            || vpcm_cp_mask_get(cpt.codec_masks[0], ucode) != expected) {
            fprintf(stderr,
                    "SmartLink dummy CPt repaired mask mismatch at Ucode %d\n",
                    ucode);
            goto done;
        }
    }
    if (!v90_set_phase4_cp(tx, &cpt)) {
        fprintf(stderr, "SmartLink repaired dummy CPt did not configure TRN2d\n");
        goto done;
    }

    vpcm_log("PASS: exact SmartLink dummy CPt repaired to Ucodes 71..78");
    ok = true;

done:
    if (tx)
        v90_free(tx);
    return ok;
}

/* Physical roles for the V.92 startup tests: the analogue modem emits
 * linear PCM; only this simulated network A/D compands it. The digital
 * receiver consumes the resulting DS0 unchanged (V.92 3.1/3.2). */
static int v92_test_analogue_bits(v92_trn2u_tx_t *tx, const uint8_t *bits,
                                int nbits, uint8_t *wire, int capacity)
{
    int16_t samples[4096];
    if (capacity > 4096)
        capacity = 4096;
    int count = v92_trn2u_tx_bits_linear(tx, bits, nbits, samples, capacity);
    for (int i = 0; i < count; i++)
        wire[i] = tx->alaw ? linear_to_alaw(samples[i]) : linear_to_ulaw(samples[i]);
    return count;
}

static int v92_test_analogue_ones(v92_trn2u_tx_t *tx, uint8_t *wire, int count)
{
    for (int i = 0; i < count; i++) {
        int16_t sample;
        if (v92_trn2u_tx_ones_linear(tx, &sample, 1) != 1)
            return 0;
        wire[i] = tx->alaw ? linear_to_alaw(sample) : linear_to_ulaw(sample);
    }
    return count;
}

static bool test_v92_suvd_codec_and_phase4(void)
{
    /* V.34 10.1.2.3.2: the single information word is
     * 1 | (silent << 14) | (ack << 15); sync/start bits are excluded. */
    static const uint16_t expected_crc[2][2] = {
        {0xE960, 0x6D68},
        {0xAB64, 0x2F6C}
    };
    uint8_t bits[V92_SUVD_BITS];

    vpcm_log("Test: V.92 Table 30/31 CPd/SUVd codecs and Phase 4 progression");
    for (int silent = 0; silent <= 1; silent++) {
        for (int acknowledge = 0; acknowledge <= 1; acknowledge++) {
            v92_suvd_frame_t input = {
                .silent_period_requested = silent != 0,
                .acknowledge = acknowledge != 0
            };
            v92_suvd_frame_t output;
            v92_suvd_diag_t diag;

            if (!v92_suvd_encode(&input, bits, (int)sizeof(bits))
                || !v92_suvd_decode(bits, V92_SUVD_BITS, &output, &diag)
                || !diag.valid
                || diag.crc_field != expected_crc[silent][acknowledge]
                || diag.crc_expected != diag.crc_field
                || output.silent_period_requested != input.silent_period_requested
                || output.acknowledge != input.acknowledge) {
                fprintf(stderr,
                        "V.92 SUVd round trip failed silent=%d ack=%d crc=%04X/%04X\n",
                        silent, acknowledge, diag.crc_field, diag.crc_expected);
                return false;
            }
        }
    }
    {
        v92_suvd_frame_t frame = {false, false};
        v92_suvd_diag_t diag;

        if (!v92_suvd_encode(&frame, bits, (int)sizeof(bits)))
            return false;
        bits[19] = 1;
        if (v92_suvd_decode(bits, V92_SUVD_BITS, NULL, &diag)
            || diag.reserved_ok) {
            fprintf(stderr, "V.92 SUVd accepted a corrupted reserved bit without an updated CRC\n");
            return false;
        }
        if (!v92_suvd_encode(&frame, bits, (int)sizeof(bits)))
            return false;
        bits[35] ^= 1;
        if (v92_suvd_decode(bits, V92_SUVD_BITS, NULL, &diag) || diag.crc_ok) {
            fprintf(stderr, "V.92 SUVd accepted a damaged CRC\n");
            return false;
        }
        if (!v92_suvd_encode(&frame, bits, (int)sizeof(bits)))
            return false;
        bits[53] = 1;
        if (v92_suvd_decode(bits, V92_SUVD_BITS, NULL, &diag)
            || diag.fill_bits_ok) {
            fprintf(stderr, "V.92 SUVd accepted non-zero frame fill\n");
            return false;
        }
        if (v92_suvd_decode(bits, V92_SUVD_BITS - 1, NULL, &diag)) {
            fprintf(stderr, "V.92 SUVd accepted a truncated sequence\n");
            return false;
        }
        if (!v92_suvd_encode(&frame, bits, (int)sizeof(bits)))
            return false;
        bits[10] = 2;
        if (v92_suvd_decode(bits, V92_SUVD_BITS, NULL, &diag)
            || diag.binary_bits_ok) {
            fprintf(stderr, "V.92 SUVd accepted a non-binary bit value\n");
            return false;
        }
    }
    {
        uint8_t cpd_bits[V92_CPD_BASE_BITS];
        v92_cpd_base_frame_t input = {
            .selected_upstream_drn = 19,
            .trellis_select = 2,
            .extend_e2u = true,
            .acknowledge = true,
            .gain_q0_16 = 0x8000
        };
        v92_cpd_base_frame_t output;
        v92_cpd_base_diag_t diag;

        if (!v92_cpd_base_encode(&input, cpd_bits, (int)sizeof(cpd_bits))
            || !v92_cpd_base_decode(cpd_bits,
                                    V92_CPD_BASE_BITS,
                                    &output,
                                    &diag)
            || !diag.valid
            || diag.crc_field != 0x3848
            || output.selected_upstream_drn != input.selected_upstream_drn
            || output.trellis_select != input.trellis_select
            || output.extend_e2u != input.extend_e2u
            || output.acknowledge != input.acknowledge
            || output.gain_q0_16 != input.gain_q0_16) {
            fprintf(stderr, "V.92 mandatory-part CPd round trip failed\n");
            return false;
        }
        cpd_bits[20] = 1;
        if (v92_cpd_base_decode(cpd_bits,
                                V92_CPD_BASE_BITS,
                                NULL,
                                &diag)
            || diag.optional_parts_absent) {
            fprintf(stderr, "V.92 base CPd accepted an unsupported optional part\n");
            return false;
        }
        if (!v92_cpd_base_encode(&input, cpd_bits, (int)sizeof(cpd_bits)))
            return false;
        cpd_bits[52] ^= 1;
        if (v92_cpd_base_decode(cpd_bits,
                                V92_CPD_BASE_BITS,
                                NULL,
                                &diag)
            || diag.crc_ok) {
            fprintf(stderr, "V.92 base CPd accepted a damaged CRC\n");
            return false;
        }
        input.gain_q0_16 = 0;
        if (v92_cpd_base_encode(&input, cpd_bits, (int)sizeof(cpd_bits))) {
            fprintf(stderr, "V.92 base CPd accepted zero prefilter gain\n");
            return false;
        }
    }
    {
        v92_phase4_observation_t obs;
        v92_phase4_result_t result;

        memset(&obs, 0, sizeof(obs));
        obs.phase4_sample = -1;
        if (!v92_phase4_analyze(&obs, &result)
            || strcmp(result.status, "waiting_phase4") != 0)
            return false;
        obs.phase4_seen = true;
        obs.phase4_sample = 100;
        if (!v92_phase4_analyze(&obs, &result)
            || strcmp(result.status, "waiting_suvd") != 0)
            return false;
        obs.suvd_seen = true;
        if (!v92_phase4_analyze(&obs, &result)
            || strcmp(result.status, "invalid_suvd") != 0)
            return false;
        obs.suvd_valid = true;
        if (!v92_phase4_analyze(&obs, &result)
            || strcmp(result.status, "waiting_cpd") != 0)
            return false;
        obs.cpd_seen = true;
        if (!v92_phase4_analyze(&obs, &result)
            || strcmp(result.status, "invalid_cpd") != 0)
            return false;
        obs.cpd_valid = true;
        if (!v92_phase4_analyze(&obs, &result)
            || strcmp(result.status, "waiting_suvd_ack") != 0)
            return false;
        obs.suvd_acknowledge_seen = true;
        if (!v92_phase4_analyze(&obs, &result)
            || strcmp(result.status, "waiting_ed") != 0)
            return false;
        obs.ed_seen = true;
        if (!v92_phase4_analyze(&obs, &result)
            || strcmp(result.status, "waiting_b1d") != 0)
            return false;
        obs.b1d_seen = true;
        if (!v92_phase4_analyze(&obs, &result)
            || strcmp(result.status, "waiting_data") != 0)
            return false;
        obs.data_seen = true;
        if (!v92_phase4_analyze(&obs, &result)
            || !result.complete
            || strcmp(result.status, "complete") != 0)
            return false;
        obs.training_failed = true;
        if (!v92_phase4_analyze(&obs, &result)
            || result.complete
            || strcmp(result.status, "failed") != 0)
            return false;
    }
    vpcm_log("PASS: V.92 Table 30/31 CPd/SUVd codecs and Phase 4 progression");
    return true;
}

typedef struct {
    int cp_count;
    int cpus_count;
    int suvu_count;
    v92_p4u_kind_t last_kind;
    v92_cp_frame_t last_cp;
    v92_cpus_frame_t last_cpus;
    v92_suvu_frame_t last_suvu;
} v92_p4u_capture_t;

static void v92_p4u_test_handler(void *user_data,
                                 v92_p4u_kind_t kind,
                                 const v92_cp_diag_t *cp,
                                 const v92_cpus_diag_t *cpus,
                                 const v92_suvu_diag_t *suvu)
{
    v92_p4u_capture_t *capture = (v92_p4u_capture_t *)user_data;

    if (!capture)
        return;
    capture->last_kind = kind;
    if ((kind == V92_P4U_KIND_CPT || kind == V92_P4U_KIND_CPU) && cp) {
        capture->cp_count++;
        capture->last_cp = cp->frame;
    } else if (kind == V92_P4U_KIND_CPUS && cpus) {
        capture->cpus_count++;
        capture->last_cpus = cpus->frame;
    } else if (kind == V92_P4U_KIND_SUVU && suvu) {
        capture->suvu_count++;
        capture->last_suvu = suvu->frame;
    }
}

static void v92_test_build_cpu(v92_cp_frame_t *cpu, bool alaw, bool ack)
{
    memset(cpu, 0, sizeof(*cpu));
    cpu->type = V92_CP_TYPE_CPU;
    cpu->drn = 9;
    cpu->acknowledge = ack;
    cpu->codec_alaw = alaw;
    cpu->trn1d_gain_q3_13 = 0x2000;   /* 1.0 in Q3.13 */
    cpu->shaping_a1_q1_6 = 0x18;
    cpu->shaping_a2_q1_6 = 0xF0;
    cpu->shaping_b1_q1_6 = 0x10;
    cpu->shaping_b2_q1_6 = 0xF8;
    for (int i = 0; i < VPCM_CP_FRAME_INTERVALS; i++)
        cpu->dfi[i] = (uint8_t)(i & 1);
    cpu->constellation_count = 2;
    vpcm_cp_enable_odd_ucodes(cpu->masks[0]);
    vpcm_cp_enable_all_ucodes(cpu->masks[1]);
}

static bool v92_test_feed_frame(v92_cp_rx_t *rx, const uint8_t *bits, int nbits)
{
    bool accepted = false;

    for (int i = 0; i < nbits; i++) {
        if (v92_cp_rx_put_bit(rx, bits[i]))
            accepted = true;
    }
    return accepted;
}

static bool test_v92_native_cpu_receiver(void)
{
    uint8_t bits[V92_CP_RX_MAX_BITS];
    int nbits;
    v92_cp_frame_t cpu;
    v92_cp_diag_t cp_diag;
    v92_cp_rx_t rx;
    v92_p4u_capture_t capture;

    vpcm_log("Test: V.92 Table 23/24/27 CPu/CPus/SUVu codecs and bitstream receiver");

    /* Long CPu with two constellations and differing codec sets. */
    v92_test_build_cpu(&cpu, false, false);
    cpu.codec_constellations_differ = true;
    vpcm_cp_enable_all_ucodes(cpu.codec_masks[0]);
    vpcm_cp_enable_odd_ucodes(cpu.codec_masks[1]);
    if (v92_cp_bit_length(&cpu, 4) != 720
        || v92_cp_bit_length(&cpu, 8) != 720
        || !v92_cp_encode(&cpu, 4, bits, (int)sizeof(bits), &nbits)
        || nbits != 720
        || !v92_cp_decode_diag(bits, nbits, &cp_diag)
        || cp_diag.frame.type != V92_CP_TYPE_CPU
        || cp_diag.frame.drn != cpu.drn
        || cp_diag.frame.trn1d_gain_q3_13 != cpu.trn1d_gain_q3_13
        || cp_diag.frame.shaping_a1_q1_6 != cpu.shaping_a1_q1_6
        || cp_diag.frame.shaping_b2_q1_6 != cpu.shaping_b2_q1_6
        || cp_diag.frame.constellation_count != 2
        || !cp_diag.frame.codec_constellations_differ
        || memcmp(cp_diag.frame.dfi, cpu.dfi, sizeof(cpu.dfi)) != 0
        || memcmp(cp_diag.frame.masks[0], cpu.masks[0], V92_CP_MASK_BYTES) != 0
        || memcmp(cp_diag.frame.masks[1], cpu.masks[1], V92_CP_MASK_BYTES) != 0
        || memcmp(cp_diag.frame.codec_masks[0], cpu.codec_masks[0], V92_CP_MASK_BYTES) != 0
        || memcmp(cp_diag.frame.codec_masks[1], cpu.codec_masks[1], V92_CP_MASK_BYTES) != 0) {
        fprintf(stderr, "V.92 CPu round trip failed\n");
        return false;
    }

    /* Single-constellation CPt at the 8-point TRN2u alignment. */
    {
        v92_cp_frame_t cpt;

        memset(&cpt, 0, sizeof(cpt));
        cpt.type = V92_CP_TYPE_CPT;
        cpt.drn = 14;   /* d = drn + 8 = 22 for CPt */
        cpt.codec_alaw = true;
        cpt.constellation_count = 1;
        vpcm_cp_enable_all_ucodes(cpt.masks[0]);
        if (!v92_cp_encode(&cpt, 8, bits, (int)sizeof(bits), &nbits)
            || nbits != 324
            || !v92_cp_decode_diag(bits, nbits, &cp_diag)
            || cp_diag.frame.type != V92_CP_TYPE_CPT
            || cp_diag.frame.drn != 14
            || !cp_diag.frame.codec_alaw
            || cp_diag.frame.constellation_count != 1) {
            fprintf(stderr, "V.92 CPt round trip failed\n");
            return false;
        }
    }

    /* Phase-3 CPt is carried by the two-point TRN1u source, so its Table 23
     * frame is filled to 12 bits and must survive the GPA/differential raw
     * G.711 path before Phase 4 begins. */
    {
        v92_cp_frame_t cpt;
        v92_cp_rx_t p3_rx;
        v92_trn2u_tx_t p3_tx;
        v92_trn2u_demod_t p3_demod;
        v92_p4u_capture_t p3_capture;
        uint8_t codewords[1024];
        int nsymbols;

        memset(&cpt, 0, sizeof(cpt));
        memset(&p3_capture, 0, sizeof(p3_capture));
        cpt.type = V92_CP_TYPE_CPT;
        cpt.drn = 9;
        cpt.codec_alaw = false;
        cpt.constellation_count = 1;
        vpcm_cp_enable_all_ucodes(cpt.masks[0]);
        if (v92_cp_bit_length(&cpt, 2) != 300
            || !v92_cp_encode(&cpt, 2, bits, (int)sizeof(bits), &nbits)) {
            fprintf(stderr, "V.92 two-point CPt encoding failed\n");
            return false;
        }
        v92_cp_rx_init(&p3_rx, 2, false, v92_p4u_test_handler, &p3_capture);
        v92_trn2u_tx_init(&p3_tx, 2, 8000.0, false);
        v92_trn2u_tx_start(&p3_tx, 0);
        v92_trn2u_demod_init(&p3_demod, 2, 8000.0, false, &p3_rx);
        nsymbols = v92_test_analogue_ones(&p3_tx, codewords, 96);
        if (nsymbols != 96
            || v92_trn2u_demod_feed(&p3_demod, codewords, nsymbols) != 0) {
            fprintf(stderr, "V.92 two-point TRN1u seed failed\n");
            return false;
        }
        nsymbols = v92_test_analogue_bits(&p3_tx, bits, nbits,
                                      codewords, (int)sizeof(codewords));
        if (nsymbols != nbits
            || v92_trn2u_demod_feed(&p3_demod, codewords, nsymbols) != 1
            || p3_capture.cp_count != 1
            || p3_capture.last_kind != V92_P4U_KIND_CPT
            || p3_capture.last_cp.drn != cpt.drn) {
            fprintf(stderr, "V.92 two-point TRN1u CPt receiver failed\n");
            return false;
        }
    }

    /* Strict rejections. */
    v92_test_build_cpu(&cpu, false, false);
    if (!v92_cp_encode(&cpu, 4, bits, (int)sizeof(bits), &nbits))
        return false;
    bits[26] = 1;
    if (v92_cp_decode_diag(bits, nbits, &cp_diag) || cp_diag.reserved_ok) {
        fprintf(stderr, "V.92 CPu accepted a non-zero reserved bit\n");
        return false;
    }
    if (!v92_cp_encode(&cpu, 4, bits, (int)sizeof(bits), &nbits))
        return false;
    bits[nbits - 30] ^= 1;   /* inside the CRC/fill tail */
    if (v92_cp_decode_diag(bits, nbits, &cp_diag)) {
        fprintf(stderr, "V.92 CPu accepted a damaged frame\n");
        return false;
    }
    if (!v92_cp_encode(&cpu, 4, bits, (int)sizeof(bits), &nbits))
        return false;
    bits[103] = 0;
    bits[104] = 1;
    bits[105] = 1;
    bits[106] = 0;   /* dfi0 = 6, out of range */
    if (v92_cp_decode_diag(bits, nbits, &cp_diag) || cp_diag.parameters_ok) {
        fprintf(stderr, "V.92 CPu accepted dfi > 5\n");
        return false;
    }
    if (!v92_cp_encode(&cpu, 4, bits, (int)sizeof(bits), &nbits))
        return false;
    if (v92_cp_decode_diag(bits, nbits - 24, &cp_diag)) {
        fprintf(stderr, "V.92 CPu accepted a truncated frame\n");
        return false;
    }
    bits[10] = 2;
    if (v92_cp_decode_diag(bits, nbits, &cp_diag) || cp_diag.binary_bits_ok) {
        fprintf(stderr, "V.92 CPu accepted a non-binary bit value\n");
        return false;
    }

    /* Short frames. */
    {
        v92_cpus_frame_t cpus_in = { .drn = 9, .acknowledge = true };
        v92_cpus_diag_t cpus_diag;
        v92_suvu_frame_t suvu_in = {
            .wait_for_cpu = true,
            .prefilter_level_q2_2 = 16,
            .silent_period_requested = false,
            .acknowledge = true
        };
        v92_suvu_diag_t suvu_diag;

        if (!v92_cpus_encode(&cpus_in, 4, bits, (int)sizeof(bits), &nbits)
            || nbits != 72
            || !v92_cpus_decode_diag(bits, nbits, &cpus_diag)
            || cpus_diag.frame.drn != 9
            || !cpus_diag.frame.acknowledge) {
            fprintf(stderr, "V.92 CPus round trip failed\n");
            return false;
        }
        bits[35] ^= 1;
        if (v92_cpus_decode_diag(bits, nbits, &cpus_diag) || cpus_diag.crc_ok) {
            fprintf(stderr, "V.92 CPus accepted a damaged CRC\n");
            return false;
        }
        if (!v92_suvu_encode(&suvu_in, 4, bits, (int)sizeof(bits), &nbits)
            || nbits != 72
            || !v92_suvu_decode_diag(bits, nbits, &suvu_diag)
            || !suvu_diag.frame.wait_for_cpu
            || suvu_diag.frame.prefilter_level_q2_2 != 16
            || suvu_diag.frame.silent_period_requested
            || !suvu_diag.frame.acknowledge) {
            fprintf(stderr, "V.92 SUVu round trip failed\n");
            return false;
        }
        bits[19] = 1;
        if (v92_suvu_decode_diag(bits, nbits, &suvu_diag) || suvu_diag.reserved_ok) {
            fprintf(stderr, "V.92 SUVu accepted a non-zero reserved bit\n");
            return false;
        }
    }

    /* Bitstream receiver: idle ones, then SUVu, CPu, CPus in sequence. */
    memset(&capture, 0, sizeof(capture));
    v92_cp_rx_init(&rx, 4, false, v92_p4u_test_handler, &capture);
    for (int i = 0; i < 40; i++)
        v92_cp_rx_put_bit(&rx, 1);
    {
        v92_suvu_frame_t suvu_in = {
            .wait_for_cpu = false,
            .prefilter_level_q2_2 = 5,
            .silent_period_requested = false,
            .acknowledge = false
        };

        if (!v92_suvu_encode(&suvu_in, 4, bits, (int)sizeof(bits), &nbits)
            || !v92_test_feed_frame(&rx, bits, nbits)
            || capture.suvu_count != 1
            || capture.last_kind != V92_P4U_KIND_SUVU
            || capture.last_suvu.prefilter_level_q2_2 != 5) {
            fprintf(stderr, "V.92 receiver did not deliver SUVu\n");
            return false;
        }
    }
    v92_test_build_cpu(&cpu, false, true);
    if (!v92_cp_encode(&cpu, 4, bits, (int)sizeof(bits), &nbits)
        || !v92_test_feed_frame(&rx, bits, nbits)
        || capture.cp_count != 1
        || capture.last_kind != V92_P4U_KIND_CPU
        || capture.last_cp.drn != 9
        || !capture.last_cp.acknowledge) {
        fprintf(stderr, "V.92 receiver did not deliver CPu'\n");
        return false;
    }
    {
        v92_cpus_frame_t cpus_in = { .drn = 9, .acknowledge = false };

        if (!v92_cpus_encode(&cpus_in, 4, bits, (int)sizeof(bits), &nbits)
            || !v92_test_feed_frame(&rx, bits, nbits)
            || capture.cpus_count != 1
            || capture.last_kind != V92_P4U_KIND_CPUS) {
            fprintf(stderr, "V.92 receiver did not deliver CPus\n");
            return false;
        }
    }

    /* Receiver resynchronises after a damaged frame and rejects a law
     * mismatch. */
    if (!v92_cp_encode(&cpu, 4, bits, (int)sizeof(bits), &nbits))
        return false;
    bits[nbits - 30] ^= 1;
    if (v92_test_feed_frame(&rx, bits, nbits) || rx.rejected_frames != 1) {
        fprintf(stderr, "V.92 receiver accepted a damaged CPu\n");
        return false;
    }
    if (!v92_cp_encode(&cpu, 4, bits, (int)sizeof(bits), &nbits)
        || !v92_test_feed_frame(&rx, bits, nbits)
        || capture.cp_count != 2) {
        fprintf(stderr, "V.92 receiver failed to resynchronise\n");
        return false;
    }
    v92_test_build_cpu(&cpu, true, false);   /* A-law against µ-law receiver */
    if (!v92_cp_encode(&cpu, 4, bits, (int)sizeof(bits), &nbits))
        return false;
    /* Default (commit 4d8dce8): the RTP payload IS the DS0, so a CRC-valid
     * frame naming the other law is taken in the bearer's law and delivered. */
    {
        int before = capture.cp_count;

        if (!v92_test_feed_frame(&rx, bits, nbits)
            || capture.cp_count != before + 1
            || capture.last_cp.codec_alaw != rx.expected_alaw) {
            fprintf(stderr, "V.92 receiver rejected a codec-law mismatch it should follow\n");
            return false;
        }
    }
    /* V92_CP_LAW_STRICT=1 restores the rejection. */
    setenv("V92_CP_LAW_STRICT", "1", 1);
    if (v92_test_feed_frame(&rx, bits, nbits)) {
        unsetenv("V92_CP_LAW_STRICT");
        fprintf(stderr, "V.92 receiver accepted a codec-law mismatch under V92_CP_LAW_STRICT\n");
        return false;
    }
    unsetenv("V92_CP_LAW_STRICT");

    vpcm_log("PASS: V.92 Table 23/24/27 CPu/CPus/SUVu codecs and bitstream receiver");
    return true;
}

static bool test_v92_phase3_transitions(void)
{
    /* Sized against §9.3.1.4's ceiling (TRN1d up to 32000T) rather than the
     * current default, and generously, because the counter is not reset
     * between the successive phase-spin loops below -- it is a cumulative
     * budget for the whole of Phase 3. */
    enum { MAX_SYMBOLS = 60000 };
    v90_state_t *tx = NULL;
    vpcm_cp_frame_t cpt;
    uint8_t codeword = 0;
    int symbols = 0;
    bool ok = false;

    vpcm_log("Test: V.92 Phase 3 Jd -> Jp -> Jp' -> SCR/CPt transitions");
    tx = v90_init_data_pump(V90_LAW_ULAW);
    if (!tx)
        goto done;
    v90_enable_v92_phase3(tx);
    v90_enable_v92_mode(tx);
    v90_enable_v92_native_cpu_rx(tx);
    v90_start_phase3(tx, 66);
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_J)) {
        fprintf(stderr, "V.92 Phase 3 test did not accept strict Ja\n");
        goto done;
    }
    symbols = 0;                /* per-stage bounds, not cumulative */
    while (v90_get_tx_phase(tx) != V90_TX_JD && symbols++ < MAX_SYMBOLS)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_JD) {
        fprintf(stderr, "V.92 Phase 3 test did not reach Jd\n");
        goto done;
    }
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_SU)
        || !v90_handle_rx_event(tx, V90_RX_EVENT_SU_BAR)) {
        fprintf(stderr, "V.92 Phase 3 test rejected Su transitions during Jd\n");
        goto done;
    }
    while (v90_get_tx_phase(tx) != V90_TX_JP && symbols++ < MAX_SYMBOLS)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_JP) {
        fprintf(stderr, "V.92 Phase 3 test did not enter Jp\n");
        goto done;
    }
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_SU_FINAL)) {
        fprintf(stderr, "V.92 Phase 3 test rejected final Su transition during Jp\n");
        goto done;
    }
    while (v90_get_tx_phase(tx) != V90_TX_SCR && symbols++ < MAX_SYMBOLS)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_SCR) {
        fprintf(stderr, "V.92 Phase 3 test did not enter SCR after Jp'\n");
        goto done;
    }

    vpcm_cp_init(&cpt);
    cpt.v90_compatibility = false;
    cpt.drn = 9;
    cpt.codec_alaw = false;
    cpt.upstream_rate_mask = 0x1FFF;
    cpt.constellation_count = 1;
    vpcm_cp_enable_all_ucodes(cpt.masks[0]);
    if (!v90_set_phase4_cp(tx, &cpt)
        || !v90_handle_rx_event(tx, V90_RX_EVENT_CP_VALID)
        || v90_get_tx_phase(tx) != V90_TX_RI) {
        fprintf(stderr, "V.92 Phase 3 test did not turn strict CPt into Ri\n");
        goto done;
    }
    ok = true;
    vpcm_log("PASS: V.92 Phase 3 Jp/Jp'/CPt state path");

done:
    if (tx)
        v90_free(tx);
    return ok;
}

static bool test_v92_upstream_modulus_frames(void)
{
    uint32_t prng = 0x92C0FFEEU;

    vpcm_log("Test: V.92 PCM-upstream GPA/modulus data frames");
    for (int drn = 1; drn <= 19; drn++) {
        v92_upstream_profile_t profile;
        v92_upstream_tx_state_t tx;
        v92_upstream_rx_state_t rx;
        uint8_t input[V92_UPSTREAM_MAX_FRAME_BITS];
        uint8_t output[V92_UPSTREAM_MAX_FRAME_BITS];
        uint8_t ki[V92_UPSTREAM_INTERVALS];
        int k = v92_upstream_bits_per_frame((uint8_t)drn);
        int base = k/V92_UPSTREAM_INTERVALS;
        int extra = k%V92_UPSTREAM_INTERVALS;
        int sign_changes = 0;

        memset(&profile, 0, sizeof(profile));
        profile.drn = (uint8_t)drn;
        /* A power-of-two profile with product(Mi)=2^K.  Across drn=1..19
         * this exercises Mi=8..64 without relying on a self-derived rate. */
        for (int i = 0; i < V92_UPSTREAM_INTERVALS; i++)
            profile.moduli[i] = (uint8_t)(1U << (base + (i < extra)));
        if (!v92_upstream_profile_validate(&profile)) {
            fprintf(stderr, "V.92 upstream rejected valid drn=%d profile\n", drn);
            return false;
        }
        v92_upstream_tx_init(&tx);
        v92_upstream_rx_init(&rx);

        /* With zero GPA history, an all-zero first frame has R=0 and all
         * twelve §6.4.1 remainders are zero. */
        memset(input, 0, sizeof(input));
        if (!v92_upstream_encode_frame(&tx, &profile, input, k, ki))
            return false;
        for (int i = 0; i < V92_UPSTREAM_INTERVALS; i++) {
            if (ki[i] != 0) {
                fprintf(stderr,
                        "V.92 upstream zero vector failed at drn=%d interval=%d\n",
                        drn, i);
                return false;
            }
        }
        if (!v92_upstream_decode_frame(&rx, &profile, ki, output,
                                       (int)sizeof(output))
            || memcmp(input, output, (size_t)k) != 0)
            return false;

        for (int frame = 0; frame < 128; frame++) {
            int old_sign = tx.previous_differential_sign;

            for (int i = 0; i < k; i++) {
                prng = prng*1664525U + 1013904223U;
                input[i] = (uint8_t)(prng >> 31);
            }
            if (!v92_upstream_encode_frame(&tx, &profile, input, k, ki)
                || !v92_upstream_decode_frame(&rx, &profile, ki, output,
                                               (int)sizeof(output))
                || memcmp(input, output, (size_t)k) != 0
                || tx.previous_differential_sign
                   != rx.previous_differential_sign) {
                fprintf(stderr,
                        "V.92 upstream frame round trip failed (drn=%d frame=%d)\n",
                        drn, frame);
                return false;
            }
            if (old_sign != tx.previous_differential_sign)
                sign_changes++;
        }
        if (sign_changes == 0) {
            fprintf(stderr,
                    "V.92 upstream differential-sign path not exercised (drn=%d)\n",
                    drn);
            return false;
        }
    }

    {
        v92_upstream_profile_t bad;

        memset(&bad, 0, sizeof(bad));
        bad.drn = 19;
        for (int i = 0; i < V92_UPSTREAM_INTERVALS; i++)
            bad.moduli[i] = 2;
        if (v92_upstream_profile_validate(&bad)
            || v92_upstream_bits_per_frame(0) != 0
            || v92_upstream_bits_per_frame(20) != 0) {
            fprintf(stderr, "V.92 upstream accepted an invalid profile/rate\n");
            return false;
        }
    }

    vpcm_log("PASS: V.92 PCM-upstream GPA/modulus data frames (drn=1..19)");
    return true;
}

static void v92_test_build_upstream_cpd(v92_cpd_frame_t *cpd, int drn,
                                         bool filters)
{
    int k = v92_upstream_bits_per_frame((uint8_t)drn);
    int base = k/V92_UPSTREAM_INTERVALS;
    int extra = k%V92_UPSTREAM_INTERVALS;

    memset(cpd, 0, sizeof(*cpd));
    cpd->modulus_present = true;
    cpd->constellations_present = true;
    cpd->selected_upstream_drn = (uint8_t)drn;
    cpd->trellis_select = 0;          /* Figure 10/V.34, 16 states */
    cpd->gain_q0_16 = 0xFFFF;
    for (int i = 0; i < V92_UPSTREAM_INTERVALS; i++)
        cpd->moduli[i] = (uint8_t)(1U << (base + (i < extra)));
    cpd->set_sizes[0] = 64;
    for (int i = 0; i < 64; i++)
        cpd->points[0][i] = (uint16_t)(2*i + 1);
    if (filters) {
        cpd->coeffs_present = true;
        cpd->lz1 = 1;
        cpd->precoder_ff[0] = 4096;   /* z1(1) = 0.125, Q0.15 */
        cpd->lp1 = 1;
        cpd->precoder_fb[0] = -1024;  /* p1(1) = -0.0625, Q1.14 */
        cpd->lz2 = 2;
        cpd->prefilter_ff[0] = 24576; /* z2(0) = 0.75 */
        cpd->prefilter_ff[1] = 4096;  /* z2(1) = 0.125 */
        cpd->lp2 = 1;
        cpd->prefilter_fb[0] = 1024;  /* p2(1) = 0.0625 */
    }
}

/* V.92 8.7.4: RM and RM' are Ki patterns (Tables 25/26) through the
 * data-mode precoder, prefilter and trellis.  Data before and after them must
 * still decode bit-exact through the same state, and each kind of frame
 * must be named as itself and nothing else. */
static bool test_v92_upstream_rm(void)
{
    uint32_t prng = 0x8C74A1U;
    static const int drns[] = { 1, 9, 19 };

    vpcm_log("Test: V.92 8.7.4 RM/RM' through the upstream data waveform path");
    for (int filtered = 0; filtered <= 1; filtered++) {
        for (size_t d = 0; d < sizeof(drns)/sizeof(drns[0]); d++) {
            int drn = filtered ? 9 : drns[d];
            int k = v92_upstream_bits_per_frame((uint8_t)drn);
            v92_cpd_frame_t cpd;
            v92_upstream_wave_tx_t tx;
            v92_upstream_wave_rx_t rx;

            if (filtered && d > 0)
                break;
            v92_test_build_upstream_cpd(&cpd, drn, filtered != 0);
            v92_upstream_wave_tx_init(&tx);
            v92_upstream_wave_rx_init(&rx);
            for (int frame = 0; frame < 8 + 32 + 2 + 8; frame++) {
                double wave[V92_UPSTREAM_INTERVALS];
                uint8_t ki[V92_UPSTREAM_INTERVALS];
                v92_rm_class_t want = frame < 8 ? V92_RM_NONE
                                    : frame < 40 ? V92_RM
                                    : frame < 42 ? V92_RM_PRIME : V92_RM_NONE;

                if (want == V92_RM_NONE) {
                    uint8_t in[V92_UPSTREAM_MAX_FRAME_BITS], out[V92_UPSTREAM_MAX_FRAME_BITS];
                    v92_upstream_wave_rx_t probe;

                    for (int i = 0; i < k; i++) {
                        prng = prng*1664525U + 1013904223U;
                        in[i] = (uint8_t)(prng >> 31);
                    }
                    if (!v92_upstream_wave_encode_frame(&tx, &cpd, in, k, wave))
                        return false;
                    probe = rx;
                    if (!v92_upstream_wave_decode_ki(&probe, &cpd, wave, ki)
                        || v92_upstream_rm_classify(&cpd, ki) != V92_RM_NONE
                        || !v92_upstream_wave_decode_frame(&rx, &cpd, wave, out, k)
                        || memcmp(in, out, (size_t)k) != 0) {
                        fprintf(stderr, "V.92 RM test: data frame %d drn=%d filtered=%d wrong\n",
                                frame, drn, filtered);
                        return false;
                    }
                } else {
                    if (!v92_upstream_rm_ki(&cpd, want == V92_RM_PRIME, ki)
                        || !v92_upstream_wave_encode_ki(&tx, &cpd, ki, wave)
                        || !v92_upstream_wave_decode_ki(&rx, &cpd, wave, ki)
                        || v92_upstream_rm_classify(&cpd, ki) != want) {
                        fprintf(stderr, "V.92 RM test: %s frame %d drn=%d filtered=%d not recovered\n",
                                want == V92_RM ? "RM" : "RM'", frame, drn, filtered);
                        return false;
                    }
                }
            }
        }
    }
    vpcm_log("PASS: V.92 RM/RM' Ki patterns round-trip through the trellis/precoder path; data either side bit-exact");
    return true;
}

static bool test_v92_upstream_waveform_frames(void)
{
    uint32_t prng = 0x6404B1U;

    vpcm_log("Test: V.92 §6.4 upstream constellation/precoder/trellis frames");
    for (int select = 0; select <= 2; select++)
    for (int filtered = 0; filtered <= 1; filtered++) {
        int first_drn = filtered ? 9 : 1;
        int last_drn = filtered ? 9 : 19;

        for (int drn = first_drn; drn <= last_drn; drn++) {
            v92_cpd_frame_t cpd;
            v92_upstream_wave_tx_t tx;
            v92_upstream_wave_rx_t rx;
            uint8_t input[V92_UPSTREAM_MAX_FRAME_BITS];
            uint8_t output[V92_UPSTREAM_MAX_FRAME_BITS];
            double samples[V92_UPSTREAM_INTERVALS];
            int k = v92_upstream_bits_per_frame((uint8_t)drn);

            v92_test_build_upstream_cpd(&cpd, drn, filtered != 0);
            cpd.trellis_select = (uint8_t)select;
            if (!v92_upstream_wave_profile_validate(&cpd)) {
                fprintf(stderr,
                        "V.92 upstream waveform rejected profile drn=%d filtered=%d\n",
                        drn, filtered);
                return false;
            }
            v92_upstream_wave_tx_init(&tx);
            v92_upstream_wave_rx_init(&rx);
            for (int frame = 0; frame < 96; frame++) {
                for (int i = 0; i < k; i++) {
                    prng = prng*1664525U + 1013904223U;
                    input[i] = (uint8_t)(prng >> 31);
                }
                if (!v92_upstream_wave_encode_frame(&tx, &cpd, input, k,
                                                    samples)
                    || !v92_upstream_wave_decode_frame(&rx, &cpd, samples,
                                                       output,
                                                       (int)sizeof(output))
                    || memcmp(input, output, (size_t)k) != 0
                    || tx.convolutional_state != rx.convolutional_state) {
                    fprintf(stderr,
                            "V.92 upstream waveform round trip failed "
                            "(drn=%d filtered=%d frame=%d)\n",
                            drn, filtered, frame);
                    return false;
                }
            }
            if (rx.symbols != 96U*V92_UPSTREAM_INTERVALS
                || rx.slicing_errors != 0) {
                fprintf(stderr,
                        "V.92 upstream waveform receiver counters wrong "
                        "(drn=%d filtered=%d symbols=%llu errors=%llu)\n",
                        drn, filtered,
                        (unsigned long long)rx.symbols,
                        (unsigned long long)rx.slicing_errors);
                return false;
            }
        }
    }
    /* Exercise each Viterbi path with one deliberately wrong hard
     * decision per frame.  Moving symbol 3 just across its nearest-point
     * boundary flips §6.4.2's Y0 parity; the second candidate is the valid
     * trellis survivor. */
    for (int select = 0; select <= 2; select++) {
        v92_cpd_frame_t cpd;
        v92_upstream_wave_tx_t tx;
        v92_upstream_wave_rx_t rx;
        uint8_t input[V92_UPSTREAM_MAX_FRAME_BITS];
        uint8_t output[V92_UPSTREAM_MAX_FRAME_BITS];
        double samples[V92_UPSTREAM_INTERVALS];
        double gain = 65535.0/(4.0*65536.0);
        int k = v92_upstream_bits_per_frame(9);

        v92_test_build_upstream_cpd(&cpd, 9, false);
        cpd.trellis_select = (uint8_t)select;
        v92_upstream_wave_tx_init(&tx);
        v92_upstream_wave_rx_init(&rx);
        for (int frame = 0; frame < 64; frame++) {
            for (int i = 0; i < k; i++) {
                prng = prng*1664525U + 1013904223U;
                input[i] = (uint8_t)(prng >> 31);
            }
            if (!v92_upstream_wave_encode_frame(&tx, &cpd, input, k,
                                                samples))
                return false;
            samples[3] += samples[3] >= 0.0 ? -1.1*gain : 1.1*gain;
            if (!v92_upstream_wave_decode_viterbi_frame(
                    &rx, &cpd, samples, output, (int)sizeof(output))
                || memcmp(input, output, (size_t)k) != 0
                || tx.convolutional_state != rx.convolutional_state) {
                fprintf(stderr,
                        "V.92 upstream Viterbi correction failed at frame %d\n",
                        frame);
                return false;
            }
        }
        if (rx.slicing_errors < 64) {
            fprintf(stderr,
                    "V.92 upstream Viterbi did not record corrected decisions\n");
            return false;
        }
    }

    vpcm_log("PASS: V.92 §6.4 upstream waveform frames (16/32/64-state, drn=1..19, Viterbi correction)");
    return true;
}

typedef struct {
    uint8_t bytes[2048];
    int count;
} v92_upstream_byte_capture_t;

static void v92_upstream_test_put_byte(void *user_data, uint8_t byte)
{
    v92_upstream_byte_capture_t *capture = user_data;

    if (capture->count < (int)sizeof(capture->bytes))
        capture->bytes[capture->count++] = byte;
}

static bool test_v92_upstream_b1u_receiver(bool channel)
{
    v92_cpd_frame_t cpd;
    v92_upstream_wave_tx_t tx;
    v92_upstream_rx_t rx;
    v92_upstream_byte_capture_t capture;
    uint8_t bits[V92_UPSTREAM_MAX_FRAME_BITS];
    uint8_t expected[2048];
    int16_t samples[4096];
    double wave[V92_UPSTREAM_INTERVALS];
    uint32_t prng = 0xB1B1B1U;
    int expected_count = 0;
    int expected_bit = 0;
    uint8_t expected_byte = 0;
    int sample_count = 37;
    int k = v92_upstream_bits_per_frame(9);

    vpcm_log("Test: V.92 B1u acquisition and upstream byte delivery");
    memset(samples, 0, sizeof(samples));
    memset(&capture, 0, sizeof(capture));
    v92_test_build_upstream_cpd(&cpd, 9, false);
    v92_upstream_wave_tx_init(&tx);

    memset(bits, 1, sizeof(bits));
    for (int frame = 0; frame < V92_B1U_FRAMES; frame++) {
        if (!v92_upstream_wave_encode_frame(&tx, &cpd, bits, k, wave))
            return false;
        for (int i = 0; i < V92_UPSTREAM_INTERVALS; i++)
            samples[sample_count++] = (int16_t)(100.0 + 120.0*wave[i]
                                                + (wave[i] >= 0.0 ? 0.5 : -0.5));
    }
    for (int frame = 0; frame < 80; frame++) {
        for (int i = 0; i < k; i++) {
            prng = prng*1664525U + 1013904223U;
            bits[i] = (uint8_t)(prng >> 31);
            expected_byte |= (uint8_t)(bits[i] << expected_bit);
            if (++expected_bit == 8) {
                expected[expected_count++] = expected_byte;
                expected_byte = 0;
                expected_bit = 0;
            }
        }
        if (!v92_upstream_wave_encode_frame(&tx, &cpd, bits, k, wave))
            return false;
        for (int i = 0; i < V92_UPSTREAM_INTERVALS; i++)
            samples[sample_count++] = (int16_t)(100.0 + 120.0*wave[i]
                                                + (wave[i] >= 0.0 ? 0.5 : -0.5));
    }

    /* A 0.2-symbol fractional phase/channel echo makes the raw B1u
     * correlation insufficient for a scalar gain fit and exercises the
     * supervised seven-tap equalizer.  Three tail samples flush its delay. */
    if (channel) {
        int16_t unfiltered[4096];

        memcpy(unfiltered, samples, (size_t)sample_count*sizeof(samples[0]));
        for (int i = 37; i < sample_count; i++) {
            double current = unfiltered[i] - 100.0;
            double previous = i > 37 ? unfiltered[i - 1] - 100.0 : 0.0;
            double value = 100.0 + 0.8*current + 0.2*previous;

            samples[i] = (int16_t)(value + (value >= 0.0 ? 0.5 : -0.5));
        }
        for (int i = 0; i < V92_UPSTREAM_EQ_TAPS/2; i++)
            samples[sample_count++] = 100;
    } else {
        /* A single wrong nearest-point decision in B1u must be corrected
         * by its data-mode trellis (V.92 §8.7.1), just as for payload.
         * Overall correlation remains above the scalar acquisition gate. */
        samples[37 + 41*V92_UPSTREAM_INTERVALS] += 40;
    }

    if (!v92_upstream_b1_rx_init(&rx, &cpd, v92_upstream_test_put_byte,
                                  &capture))
        return false;
    for (int pos = 0; pos < sample_count; ) {
        int chunk = sample_count - pos;

        if (chunk > 37)
            chunk = 37;
        (void)v92_upstream_b1_rx_feed(&rx, &samples[pos], chunk);
        pos += chunk;
    }
    if (!rx.locked || !rx.equalizer_trained
        || (channel ? rx.equalizer_delay == 0 : rx.equalizer_delay != 0)
        || rx.correlation < 0.995
        || capture.count != expected_count
        || memcmp(capture.bytes, expected, (size_t)expected_count) != 0
        || rx.rejected_frames != 0
        || rx.equalizer_updates != 80U*V92_UPSTREAM_INTERVALS) {
        fprintf(stderr,
                "V.92 B1u/data receiver failed: lock=%d corr=%.6f "
                "bytes=%d/%d rejected=%llu\n",
                rx.locked ? 1 : 0, rx.correlation,
                capture.count, expected_count,
                (unsigned long long)rx.rejected_frames);
        return false;
    }
    vpcm_log("PASS: V.92 B1u lock and upstream bytes (corr=%.6f bytes=%d)",
             rx.correlation, capture.count);
    return true;
}

static bool test_v92_cpd_full_codec(void)
{
    static uint8_t bits[4096];
    v92_cpd_frame_t in;
    v92_cpd_frame_t out;
    v92_cpd_diag_t diag;
    int nbits;

    vpcm_log("Test: V.92 full Table 30 CPd codec with optional parts");
    memset(&in, 0, sizeof(in));
    in.modulus_present = true;
    in.coeffs_present = true;
    in.constellations_present = true;
    in.selected_upstream_drn = 19;
    in.trellis_select = 2;
    in.extend_e2u = true;
    in.acknowledge = true;
    in.gain_q0_16 = 0xBEEF;
    for (int i = 0; i < 12; i++)
        in.moduli[i] = (uint8_t)(100 + i);
    in.lz1 = 2;
    in.precoder_ff[0] = 0x1234;
    in.precoder_ff[1] = -0x789;
    in.lp1 = 1;
    in.precoder_fb[0] = -0x4000;
    in.lz2 = 3;
    in.prefilter_ff[0] = 17;
    in.prefilter_ff[1] = -17;
    in.prefilter_ff[2] = 0x7FFF;
    in.lp2 = 0;
    for (int i = 0; i < VPCM_CP_FRAME_INTERVALS; i++)
        in.dfi[i] = (uint8_t)(i & 1);
    in.set_sizes[0] = 4;
    in.set_sizes[1] = 3;
    in.points[0][0] = 100;
    in.points[0][1] = 200;
    in.points[0][2] = 300;
    in.points[0][3] = 400;
    in.points[1][0] = 50;
    in.points[1][1] = 60;
    in.points[1][2] = 70;

    for (int alignment = 6; alignment <= 17; alignment += 11) {
        if (!v92_cpd_encode(&in, alignment, bits, (int)sizeof(bits), &nbits)
            || nbits != v92_cpd_bit_length(&in, alignment)
            || (nbits % alignment) != 0
            || !v92_cpd_decode(bits, nbits, &out, &diag)
            || !diag.valid
            || out.selected_upstream_drn != in.selected_upstream_drn
            || out.trellis_select != in.trellis_select
            || out.extend_e2u != in.extend_e2u
            || out.acknowledge != in.acknowledge
            || out.gain_q0_16 != in.gain_q0_16
            || memcmp(out.moduli, in.moduli, sizeof(in.moduli)) != 0
            || out.lz1 != in.lz1 || out.lp1 != in.lp1
            || out.lz2 != in.lz2 || out.lp2 != in.lp2
            || out.precoder_ff[0] != in.precoder_ff[0]
            || out.precoder_ff[1] != in.precoder_ff[1]
            || out.precoder_fb[0] != in.precoder_fb[0]
            || out.prefilter_ff[2] != in.prefilter_ff[2]
            || memcmp(out.dfi, in.dfi, sizeof(in.dfi)) != 0
            || memcmp(out.set_sizes, in.set_sizes, sizeof(in.set_sizes)) != 0
            || memcmp(out.points[0], in.points[0], sizeof(in.points[0])) != 0
            || memcmp(out.points[1], in.points[1], sizeof(in.points[1])) != 0) {
            fprintf(stderr, "V.92 full CPd round trip failed (align=%d)\n",
                    alignment);
            return false;
        }
    }

    if (!v92_cpd_encode(&in, 17, bits, (int)sizeof(bits), &nbits))
        return false;
    bits[nbits - 20] ^= 1;
    if (v92_cpd_decode(bits, nbits, NULL, &diag)) {
        fprintf(stderr, "V.92 full CPd accepted a damaged frame\n");
        return false;
    }
    if (!v92_cpd_encode(&in, 17, bits, (int)sizeof(bits), &nbits))
        return false;
    bits[163] = 1;   /* reserved bits of the LZ1 header word */
    if (v92_cpd_decode(bits, nbits, NULL, &diag) || diag.reserved_ok) {
        fprintf(stderr, "V.92 full CPd accepted a non-zero reserved bit\n");
        return false;
    }
    if (!v92_cpd_encode(&in, 17, bits, (int)sizeof(bits), &nbits))
        return false;
    if (v92_cpd_decode(bits, nbits - 17, NULL, &diag)) {
        fprintf(stderr, "V.92 full CPd accepted a truncated frame\n");
        return false;
    }
    {
        v92_cpd_frame_t bad = in;

        bad.points[0][1] = bad.points[0][0];
        if (v92_cpd_encode(&bad, 17, bits, (int)sizeof(bits), &nbits)) {
            fprintf(stderr, "V.92 full CPd accepted non-ascending points\n");
            return false;
        }
        bad = in;
        bad.set_sizes[0] = 0;
        if (v92_cpd_encode(&bad, 17, bits, (int)sizeof(bits), &nbits)) {
            fprintf(stderr,
                    "V.92 full CPd accepted a zero-size set listed first\n");
            return false;
        }
        bad = in;
        bad.selected_upstream_drn = 20;
        if (v92_cpd_encode(&bad, 17, bits, (int)sizeof(bits), &nbits)) {
            fprintf(stderr, "V.92 full CPd accepted drn > 19\n");
            return false;
        }
    }

    /* SUVd filled to a mapped data frame. */
    {
        v92_suvd_frame_t suvd = { .silent_period_requested = false,
                                  .acknowledge = true };
        v92_suvd_frame_t parsed;
        v92_suvd_diag_t sdiag;

        if (v92_suvd_bit_length(17) != 68
            || !v92_suvd_encode_aligned(&suvd, 17, bits, (int)sizeof(bits),
                                        &nbits)
            || nbits != 68
            || !v92_suvd_decode_bits(bits, nbits, &parsed, &sdiag)
            || !sdiag.valid
            || !parsed.acknowledge) {
            fprintf(stderr, "V.92 mapped SUVd round trip failed\n");
            return false;
        }
    }
    vpcm_log("PASS: V.92 full Table 30 CPd codec with optional parts");
    return true;
}

static bool test_v92_trn2u_loopback(void)
{
    static uint8_t frame_bits[V92_CP_RX_MAX_BITS];
    static uint8_t codewords[4096];
    int nbits;
    int nsym;

    vpcm_log("Test: V.92 TRN2u PAM loopback feeding the CPu receiver");
    for (int alaw = 0; alaw <= 1; alaw++) {
        for (int points = 4; points <= 8; points += 4) {
            v92_p4u_capture_t capture;
            v92_cp_rx_t rx;
            v92_trn2u_tx_t utx;
            v92_trn2u_demod_t udemod;
            v92_cp_frame_t cpu;
            v92_suvu_frame_t suvu = {
                .wait_for_cpu = true,
                .prefilter_level_q2_2 = 7,
                .silent_period_requested = false,
                .acknowledge = false
            };
            v92_cpus_frame_t cpus = { .drn = 3, .acknowledge = true };

            memset(&capture, 0, sizeof(capture));
            v92_cp_rx_init(&rx, points, alaw != 0,
                           v92_p4u_test_handler, &capture);
            v92_trn2u_tx_init(&utx, points, 8000.0, alaw != 0);
            /* TRN2u resets GPA but carries the final E1u differential sign. */
            v92_trn2u_tx_start(&utx, 1);
            v92_trn2u_demod_init(&udemod, points, 8000.0, alaw != 0, &rx);
            if (points == 4)
                v92_trn2u_demod_enable_adaptive(&udemod, 0.002, 0.01);

            /* The live adaptive path is armed for the long TRN2u interval,
             * not immediately before its first control frame. */
            nsym = v92_test_analogue_ones(&utx, codewords, 2048);
            (void)(points == 4
                ? v92_trn2u_demod_feed_adaptive(&udemod, codewords, nsym)
                : v92_trn2u_demod_feed(&udemod, codewords, nsym));
            if (udemod.longest_descrambled_one_run < 1024) {
                fprintf(stderr,
                        "V.92 TRN2u failed to lock to scrambled ones (alaw=%d points=%d run=%u)\n",
                        alaw, points,
                        (unsigned)udemod.longest_descrambled_one_run);
                return false;
            }

            if (!v92_suvu_encode(&suvu, points, frame_bits,
                                 (int)sizeof(frame_bits), &nbits))
                return false;
            nsym = v92_test_analogue_bits(&utx, frame_bits, nbits,
                                     codewords, (int)sizeof(codewords));
            /* The adaptive demodulator interpolates between codewords, so
             * a frame's last symbol leaves it only when the next codeword
             * arrives; on a line something always follows.  Whether a bare
             * frame came out depended on the timing phase -- A-law 4-point
             * lost it once the 8.5.x bit order was corrected. */
            if (nsym > 0)
                nsym += v92_test_analogue_ones(&utx, codewords + nsym, 12);
            if (nsym <= 0
                || v92_trn2u_demod_feed_adaptive(&udemod, codewords, nsym) != 1
                || capture.suvu_count != 1
                || !capture.last_suvu.wait_for_cpu
                || capture.last_suvu.prefilter_level_q2_2 != 7) {
                fprintf(stderr,
                        "V.92 TRN2u SUVu loopback failed (alaw=%d points=%d)\n",
                        alaw, points);
                return false;
            }

            v92_test_build_cpu(&cpu, alaw != 0, true);
            if (!v92_cp_encode(&cpu, points, frame_bits,
                               (int)sizeof(frame_bits), &nbits))
                return false;
            nsym = v92_test_analogue_bits(&utx, frame_bits, nbits,
                                     codewords, (int)sizeof(codewords));
            if (nsym > 0)
                nsym += v92_test_analogue_ones(&utx, codewords + nsym, 12);
            if (nsym <= 0
                || v92_trn2u_demod_feed_adaptive(&udemod, codewords, nsym) != 1
                || capture.cp_count != 1
                || capture.last_kind != V92_P4U_KIND_CPU
                || capture.last_cp.drn != cpu.drn
                || !capture.last_cp.acknowledge) {
                fprintf(stderr,
                        "V.92 TRN2u CPu loopback failed (alaw=%d points=%d)\n",
                        alaw, points);
                return false;
            }

            nsym = v92_test_analogue_ones(&utx, codewords, 24);
            v92_trn2u_demod_feed_adaptive(&udemod, codewords, nsym);
            if (!v92_cpus_encode(&cpus, points, frame_bits,
                                 (int)sizeof(frame_bits), &nbits))
                return false;
            nsym = v92_test_analogue_bits(&utx, frame_bits, nbits,
                                     codewords, (int)sizeof(codewords));
            if (nsym > 0)
                nsym += v92_test_analogue_ones(&utx, codewords + nsym, 12);
            if (nsym <= 0
                || v92_trn2u_demod_feed_adaptive(&udemod, codewords, nsym) != 1
                || capture.cpus_count != 1
                || capture.last_cpus.drn != 3
                || rx.rejected_frames != 0) {
                fprintf(stderr,
                        "V.92 TRN2u CPus loopback failed (alaw=%d points=%d)\n",
                        alaw, points);
                return false;
            }
        }
    }
    vpcm_log("PASS: V.92 TRN2u PAM loopback feeding the CPu receiver");
    return true;
}

typedef struct {
    v90_state_t *tx;
    int applied;
    int rejected;
} v92_native_apply_t;

static void v92_native_apply_handler(void *user_data,
                                     v92_p4u_kind_t kind,
                                     const v92_cp_diag_t *cp,
                                     const v92_cpus_diag_t *cpus,
                                     const v92_suvu_diag_t *suvu)
{
    v92_native_apply_t *ctx = (v92_native_apply_t *)user_data;
    bool ok = false;

    (void)cpus;
    if (!ctx || !ctx->tx)
        return;
    if (kind == V92_P4U_KIND_SUVU && suvu) {
        ok = v90_set_v92_suvu(ctx->tx, suvu->frame.acknowledge);
    } else if (kind == V92_P4U_KIND_CPU && cp) {
        vpcm_cp_frame_t vp;

        ok = v92_cp_frame_to_vpcm(&cp->frame, &vp)
          && v90_set_v92_cpu(ctx->tx, &vp);
    } else if (kind == V92_P4U_KIND_CPT && cp) {
        vpcm_cp_frame_t vp;

        ok = v92_cp_frame_to_vpcm(&cp->frame, &vp)
          && v90_set_phase4_cp(ctx->tx, &vp)
          && v90_handle_rx_event(ctx->tx, V90_RX_EVENT_CP_VALID);
    }
    if (ok)
        ctx->applied++;
    else
        ctx->rejected++;
}

/* Wire-level demap of the native mapped downstream into a descrambled bit
 * stream, six codewords (one data frame) at a time. */
typedef struct {
    vpcm_cp_frame_t cp;
    int d;
    uint32_t reg;
    int prev_sign;
    uint8_t cwbuf[VPCM_CP_FRAME_INTERVALS];
    int cw_fill;
    /* Holds the production-length 12000T TRN2d (34000 bits at d=17) plus
     * the following SUVd/CPd/Ed observations. */
    uint8_t stream[65536];
    int nbits;
    bool failed;
} v92_demap_stream_t;

static void v92_demap_stream_push(v92_demap_stream_t *ds,
                                  v90_law_t law,
                                  uint8_t codeword)
{
    ds->cwbuf[ds->cw_fill++] = codeword;
    if (ds->cw_fill < VPCM_CP_FRAME_INTERVALS)
        return;
    ds->cw_fill = 0;
    if (ds->nbits + ds->d > (int)sizeof(ds->stream)
        || v90_demap_mapped_frame(law, &ds->cp, ds->d,
                                  &ds->reg, &ds->prev_sign,
                                  ds->cwbuf,
                                  ds->stream + ds->nbits) != ds->d) {
        ds->failed = true;
        return;
    }
    ds->nbits += ds->d;
}

/* Send one upstream frame through the analogue-side TRN2u modulator into
 * the digital-side demodulator (whose sink applies frames to the v90). */
static bool v92_test_upstream_send(v92_trn2u_tx_t *utx,
                                   v92_trn2u_demod_t *udemod,
                                   const uint8_t *bits,
                                   int nbits)
{
    static uint8_t codewords[4096];
    int nsym;

    nsym = v92_test_analogue_bits(utx, bits, nbits,
                             codewords, (int)sizeof(codewords));
    if (nsym <= 0)
        return false;
    return v92_trn2u_demod_feed(udemod, codewords, nsym) == 1;
}

/* 9.6.1.1.3 then 9.6.1.1.4: the analogue modem acknowledges late.  Its
 * first SUVu after our CPd comes more than 100 ms + RTD after the CPd, still
 * without the ack, so CPd repeats instead of SUVd; then CPu (CPd' from there
 * on) and SUVu'.  Ed must follow the CPd' in flight.  Ed used to wait for an
 * SUVd' that the repeat never sends, so CPd' repeated until the B1u
 * deadline (D-Modem's ESS peer, 2026-11-24). */
static bool test_v92_late_ack_reaches_ed(void)
{
    enum { MAX_SYMBOLS = 60000 };
    v90_state_t *tx = v90_init_data_pump(V90_LAW_ULAW);
    v92_cp_frame_t cpt, cpu;
    vpcm_cp_frame_t vp;
    uint8_t codeword = 0;
    int symbols, cpd_symbols = 0;
    bool ok = false;

    vpcm_log("Test: V.92 9.6.1.1.4 Ed after a late acknowledgement (CPd' repeat)");
    if (!tx)
        return false;
    v90_enable_v92_mode(tx);
    v90_enable_v92_native_cpu_rx(tx);
    if (!v90_set_v92_cpd_profile(tx, 10, 1, 0x8000))
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    v90_start_phase3(tx, 66);
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_J))
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    for (symbols = 0; v90_get_tx_phase(tx) != V90_TX_JD && symbols < MAX_SYMBOLS; symbols++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_S))
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    for (symbols = 0; v90_get_tx_phase(tx) != V90_TX_RI && symbols < MAX_SYMBOLS; symbols++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    for (int i = 0; i < 192; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    memset(&cpt, 0, sizeof(cpt));
    cpt.type = V92_CP_TYPE_CPT;
    cpt.drn = 9;
    cpt.constellation_count = 1;
    vpcm_cp_enable_all_ucodes(cpt.masks[0]);
    if (!v92_cp_frame_to_vpcm(&cpt, &vp) || !v90_set_phase4_cp(tx, &vp)
        || !v90_handle_rx_event(tx, V90_RX_EVENT_CP_VALID))
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    for (symbols = 0; v90_get_tx_phase(tx) != V90_TX_SUVD && symbols < MAX_SYMBOLS; symbols++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    /* SUVu: the single CPd, then SUVd. */
    if (v90_get_tx_phase(tx) != V90_TX_SUVD || !v90_set_v92_suvu(tx, false))
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    for (symbols = 0; v90_get_tx_phase(tx) != V90_TX_CP && symbols < 400; symbols++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    for (symbols = 0; v90_get_tx_phase(tx) == V90_TX_CP && symbols < MAX_SYMBOLS; symbols++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    cpd_symbols = symbols;
    /* 100 ms + RTD (here 0) later, an SUVu still without the ack. */
    for (symbols = 0; symbols < 900; symbols++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (!v90_set_v92_suvu(tx, false))
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    v92_test_build_cpu(&cpu, false, false);
    if (!v92_cp_frame_to_vpcm(&cpu, &vp) || !v90_set_v92_cpu(tx, &vp))
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    /* The repeat is a CPd' now: wait for one to start and finish. */
    for (symbols = 0; v90_get_tx_phase(tx) != V90_TX_CP && symbols < 2*cpd_symbols + 400; symbols++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    for (symbols = 0; v90_get_tx_phase(tx) == V90_TX_CP && symbols < MAX_SYMBOLS; symbols++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_CP && v90_get_tx_phase(tx) != V90_TX_SUVD) {
        fprintf(stderr, "V.92 late ack: no CPd' repeat (phase %d)\n",
                (int)v90_get_tx_phase(tx));
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    }
    /* SUVu': Ed after at most the CPd' in flight. */
    if (!v90_set_v92_suvu(tx, true))
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    for (symbols = 0; v90_get_tx_phase(tx) != V90_TX_ED && symbols < 2*cpd_symbols + 400; symbols++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_ED) {
        fprintf(stderr, "V.92 late ack: no Ed %d symbols after SUVu' (phase %d)\n",
                symbols, (int)v90_get_tx_phase(tx));
        { fprintf(stderr, "V.92 late ack: step failed at line %d (phase %d)\n", __LINE__, (int)v90_get_tx_phase(tx)); goto done; }
    }
    ok = true;
    vpcm_log("PASS: V.92 Ed %d symbols after a late SUVu' (CPd %d symbols)",
             symbols, cpd_symbols);
done:
    v90_free(tx);
    return ok;
}

static bool test_v92_native_cpu_phase4(v91_law_t law)
{
    enum { MAX_SYMBOLS = 60000, TRN2D_MAX = 16000, RI_POST_CP = 24 };
    const bool alaw = (law == V91_LAW_ALAW);
    v90_law_t v90_law = alaw ? V90_LAW_ALAW : V90_LAW_ULAW;
    v90_state_t *tx = v90_init_data_pump(v90_law);
    static v92_demap_stream_t ds;
    v92_cp_frame_t cpt;
    v92_cp_frame_t cpu;
    v92_cp_rx_t rx;
    v92_trn2u_tx_t utx;
    v92_trn2u_demod_t udemod;
    v92_native_apply_t apply = { tx, 0, 0 };
    uint8_t frame_bits[V92_CP_RX_MAX_BITS];
    uint8_t seed_cw[24];
    uint8_t codeword = 0;
    int nbits;
    int symbols = 0;
    int trn2d_symbols = 0;
    int trn2d_bits;
    bool failed = true;

    vpcm_log("Test: V.92 native mapped Phase 4 (CPt/SUVu/CPu over TRN2u, %s)",
             alaw ? "alaw" : "ulaw");
    if (!tx)
        return false;
    v90_enable_v92_mode(tx);
    v90_enable_v92_native_cpu_rx(tx);
    if (!v90_set_v92_cpd_profile(tx, 10, 1, 0x8000))
        goto done;
    v92_cp_rx_init(&rx, 4, alaw, v92_native_apply_handler, &apply);
    v92_trn2u_tx_init(&utx, 4, 8000.0, alaw);
    v92_trn2u_tx_start(&utx, 1);
    v92_trn2u_demod_init(&udemod, 4, 8000.0, alaw, &rx);

    /* TRN2u seeds the upstream differential decoder and descrambler. */
    v92_test_analogue_ones(&utx, seed_cw, (int)sizeof(seed_cw));
    v92_trn2u_demod_feed(&udemod, seed_cw, (int)sizeof(seed_cw));

    v90_start_phase3(tx, 66);
    if (!v90_handle_rx_event(tx, V90_RX_EVENT_J))
        goto done;
    symbols = 0;                /* per-stage bounds, not cumulative */
    while (v90_get_tx_phase(tx) != V90_TX_JD && symbols++ < MAX_SYMBOLS)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_JD
        || !v90_handle_rx_event(tx, V90_RX_EVENT_S))
        goto done;
    symbols = 0;                /* per-stage bounds below, not cumulative */
    while (v90_get_tx_phase(tx) != V90_TX_RI && symbols++ < MAX_SYMBOLS)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_RI)
        goto done;
    for (int i = 0; i < 192; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);

    /* A Table 23 CPt over TRN2u configures the TRN2d mapper (d = 17). */
    memset(&cpt, 0, sizeof(cpt));
    cpt.type = V92_CP_TYPE_CPT;
    cpt.drn = 9;
    cpt.codec_alaw = alaw;
    cpt.constellation_count = 1;
    vpcm_cp_enable_all_ucodes(cpt.masks[0]);
    if (!v92_cp_encode(&cpt, 4, frame_bits, (int)sizeof(frame_bits), &nbits)
        || !v92_test_upstream_send(&utx, &udemod, frame_bits, nbits)
        || apply.applied != 1) {
        fprintf(stderr, "V.92 native CPt did not configure the mapper\n");
        goto done;
    }

    /* Demap everything the mapper transmits from here on. */
    memset(&ds, 0, sizeof(ds));
    if (!v92_cp_frame_to_vpcm(&cpt, &ds.cp))
        goto done;
    ds.d = cpt.drn + 8;

    /* 24T barred Ri symbols, then the configured mapped TRN2d sequence.
     * Follow the transmitter phase so the optional extended interop duration
     * is covered without baking a particular TRN2d length into this test. */
    for (int i = 0; i < RI_POST_CP; i++)
        v90_phase3_tx_codewords(tx, &codeword, 1);
    if (v90_get_tx_phase(tx) != V90_TX_TRN2D) {
        fprintf(stderr, "V.92 native CPt did not complete barred Ri\n");
        goto done;
    }
    while (v90_get_tx_phase(tx) == V90_TX_TRN2D
           && trn2d_symbols < TRN2D_MAX) {
        v90_phase3_tx_codewords(tx, &codeword, 1);
        v92_demap_stream_push(&ds, v90_law, codeword);
        trn2d_symbols++;
    }
    trn2d_bits = (trn2d_symbols / VPCM_CP_FRAME_INTERVALS) * ds.d;
    if (ds.failed || ds.nbits != trn2d_bits
        || v90_get_tx_phase(tx) != V90_TX_SUVD) {
        fprintf(stderr,
                "V.92 native mapped TRN2d demap failed: demap=%d bits=%d/%d phase=%d\n",
                ds.failed ? 1 : 0, ds.nbits, trn2d_bits,
                (int)v90_get_tx_phase(tx));
        goto done;
    }
    /* Descrambled TRN2d is binary ones once the descrambler synchronises. */
    for (int i = 23; i < trn2d_bits; i++) {
        if (ds.stream[i] != 1) {
            fprintf(stderr, "V.92 native TRN2d bit %d not one\n", i);
            goto done;
        }
    }

    /* No SUVu/CPu yet: mapped SUVd must repeat without a CPd or Ed. */
    for (int i = 0; i < 4 * 24; i++) {
        v90_phase3_tx_codewords(tx, &codeword, 1);
        v92_demap_stream_push(&ds, v90_law, codeword);
        if (ds.failed || v90_get_tx_phase(tx) != V90_TX_SUVD) {
            fprintf(stderr,
                    "V.92 native Phase 4 left SUVd without receiving SUVu/CPu\n");
            goto done;
        }
    }

    /* SUVu over TRN2u: exactly one native CPd goes out, then SUVd resumes. */
    {
        v92_suvu_frame_t suvu = {
            .wait_for_cpu = false,
            .prefilter_level_q2_2 = 16,
            .silent_period_requested = false,
            .acknowledge = false
        };

        if (!v92_suvu_encode(&suvu, 4, frame_bits, (int)sizeof(frame_bits),
                             &nbits)
            || !v92_test_upstream_send(&utx, &udemod, frame_bits, nbits)
            || apply.applied != 2)
            goto done;
    }
    symbols = 0;
    while (v90_get_tx_phase(tx) != V90_TX_CP && symbols++ < 200) {
        v90_phase3_tx_codewords(tx, &codeword, 1);
        v92_demap_stream_push(&ds, v90_law, codeword);
    }
    if (ds.failed || v90_get_tx_phase(tx) != V90_TX_CP) {
        fprintf(stderr, "V.92 native Phase 4 did not send CPd after SUVu\n");
        goto done;
    }
    symbols = 0;
    while (v90_get_tx_phase(tx) == V90_TX_CP && symbols++ < MAX_SYMBOLS) {
        v90_phase3_tx_codewords(tx, &codeword, 1);
        v92_demap_stream_push(&ds, v90_law, codeword);
    }
    if (ds.failed || v90_get_tx_phase(tx) != V90_TX_SUVD)
        goto done;

    /* Still no CPu: no Ed, no second CPd. */
    for (int i = 0; i < 3 * 24; i++) {
        v90_phase3_tx_codewords(tx, &codeword, 1);
        v92_demap_stream_push(&ds, v90_law, codeword);
        if (ds.failed || v90_get_tx_phase(tx) != V90_TX_SUVD) {
            fprintf(stderr,
                    "V.92 native Phase 4 advanced without a real CPu\n");
            goto done;
        }
    }

    /* CPu over TRN2u configures the negotiated data mapper. */
    v92_test_build_cpu(&cpu, alaw, false);
    if (!v92_cp_encode(&cpu, 4, frame_bits, (int)sizeof(frame_bits), &nbits)
        || !v92_test_upstream_send(&utx, &udemod, frame_bits, nbits)
        || apply.applied != 3
        || v90_data_bits_per_frame(tx) != cpu.drn + 20) {
        fprintf(stderr, "V.92 native CPu did not configure the data mapper\n");
        goto done;
    }
    {
        vpcm_cp_frame_t negotiated;

        if (!v90_get_v92_cpu(tx, &negotiated)
            || negotiated.drn != cpu.drn
            || negotiated.trn1d_gain_q3_13 != cpu.trn1d_gain_q3_13)
            goto done;
    }

    /* Ack goes out in SUVd', but Ed still needs the remote acknowledgement. */
    for (int i = 0; i < 2 * 24; i++) {
        v90_phase3_tx_codewords(tx, &codeword, 1);
        v92_demap_stream_push(&ds, v90_law, codeword);
        if (ds.failed || v90_get_tx_phase(tx) != V90_TX_SUVD) {
            fprintf(stderr,
                    "V.92 native Phase 4 reached Ed without CPu'/SUVu'\n");
            goto done;
        }
    }

    /* A repeated CPu may only change its acknowledge bit. */
    {
        vpcm_cp_frame_t bad;

        v92_cp_frame_to_vpcm(&cpu, &bad);
        bad.drn = 8;
        if (v90_set_v92_cpu(tx, &bad)) {
            fprintf(stderr,
                    "V.92 native Phase 4 accepted a mismatched repeated CPu\n");
            goto done;
        }
    }

    /* CPu' releases Ed (mapped zeros) → B1d over the CPu mapper → data. */
    v92_test_build_cpu(&cpu, alaw, true);
    if (!v92_cp_encode(&cpu, 4, frame_bits, (int)sizeof(frame_bits), &nbits)
        || !v92_test_upstream_send(&utx, &udemod, frame_bits, nbits)
        || apply.applied != 4)
        goto done;
    symbols = 0;
    while (v90_get_tx_phase(tx) != V90_TX_ED && symbols++ < 200) {
        v90_phase3_tx_codewords(tx, &codeword, 1);
        v92_demap_stream_push(&ds, v90_law, codeword);
    }
    if (ds.failed || v90_get_tx_phase(tx) != V90_TX_ED) {
        fprintf(stderr, "V.92 native Phase 4 did not reach Ed after CPu'\n");
        goto done;
    }
    symbols = 0;
    while (v90_get_tx_phase(tx) == V90_TX_ED && symbols++ < MAX_SYMBOLS) {
        v90_phase3_tx_codewords(tx, &codeword, 1);
        v92_demap_stream_push(&ds, v90_law, codeword);
    }
    if (ds.failed || v90_get_tx_phase(tx) != V90_TX_B1D)
        goto done;
    symbols = 0;
    while (v90_get_tx_phase(tx) == V90_TX_B1D && symbols++ < MAX_SYMBOLS) {
        int ucode;
        int constellation;

        v90_phase3_tx_codewords(tx, &codeword, 1);
        ucode = v91_codeword_to_ucode(law, codeword);
        constellation = cpu.dfi[(symbols - 1) % VPCM_CP_FRAME_INTERVALS];
        if (ucode < 0
            || !vpcm_cp_mask_get(cpu.masks[constellation], ucode)) {
            fprintf(stderr,
                    "V.92 native B1d escaped the CPu constellation\n");
            goto done;
        }
    }
    if (v90_get_tx_phase(tx) != V90_TX_DATA || !v90_training_complete(tx))
        goto done;

    /* Wire-level check of the demapped downstream: SUVd frames with a
     * monotonic acknowledge progression, exactly one native Table 30 CPd
     * with the profile parameters, ending in Ed's scrambled zeros. */
    {
        v92_cpd_frame_t expected_cpd;
        int suvd_len = v92_suvd_bit_length(ds.d);
        int cpd_len;
        int pos = trn2d_bits;
        int suvd_count = 0;
        int cpd_count = 0;
        int acked_suvd = 0;
        bool ack_seen = false;
        bool ed_seen = false;

        if (!v90_build_v92_cpd_frame(tx, &expected_cpd))
            goto done;
        expected_cpd.acknowledge = false;   /* CPd went out before CPu */
        cpd_len = v92_cpd_bit_length(&expected_cpd, ds.d);
        if (suvd_len <= 0 || cpd_len <= 0)
            goto done;

        while (pos + 19 <= ds.nbits) {
            bool sync = true;

            for (int i = 0; i < 17; i++)
                sync = sync && ds.stream[pos + i] == 1;
            sync = sync && ds.stream[pos + 17] == 0;
            if (!sync) {
                /* Only Ed's scrambled zeros may follow the frames. */
                for (int i = pos; i < ds.nbits; i++) {
                    if (ds.stream[i] != 0) {
                        fprintf(stderr,
                                "V.92 native stream corrupt at bit %d\n", i);
                        goto done;
                    }
                }
                ed_seen = (ds.nbits - pos) >= 2 * ds.d;
                break;
            }
            if (ds.stream[pos + 18]) {
                v92_suvd_frame_t sf;
                v92_suvd_diag_t sd;

                if (pos + suvd_len > ds.nbits
                    || !v92_suvd_decode_bits(ds.stream + pos, suvd_len,
                                             &sf, &sd)) {
                    fprintf(stderr, "V.92 native mapped SUVd invalid\n");
                    goto done;
                }
                if (sf.acknowledge) {
                    ack_seen = true;
                    acked_suvd++;
                } else if (ack_seen) {
                    fprintf(stderr,
                            "V.92 native SUVd acknowledge regressed\n");
                    goto done;
                }
                suvd_count++;
                pos += suvd_len;
            } else {
                v92_cpd_frame_t cf;
                v92_cpd_diag_t cd;

                if (pos + cpd_len > ds.nbits
                    || !v92_cpd_decode(ds.stream + pos, cpd_len, &cf, &cd)
                    || cf.selected_upstream_drn != 10
                    || cf.trellis_select != 1
                    || cf.gain_q0_16 != 0x8000
                    || !cf.modulus_present
                    || cf.coeffs_present
                    || !cf.constellations_present
                    || cf.acknowledge
                    || cf.set_sizes[0] != expected_cpd.set_sizes[0]
                    || memcmp(cf.points[0], expected_cpd.points[0],
                              sizeof(cf.points[0])) != 0
                    || memcmp(cf.moduli, expected_cpd.moduli,
                              sizeof(cf.moduli)) != 0) {
                    fprintf(stderr, "V.92 native mapped CPd invalid\n");
                    goto done;
                }
                if (ack_seen || cpd_count != 0) {
                    fprintf(stderr,
                            "V.92 native CPd count or ordering wrong\n");
                    goto done;
                }
                cpd_count++;
                pos += cpd_len;
            }
        }
        if (cpd_count != 1 || suvd_count < 3 || acked_suvd < 1 || !ed_seen) {
            fprintf(stderr,
                    "V.92 native stream summary wrong (suvd=%d cpd=%d ack=%d ed=%d)\n",
                    suvd_count, cpd_count, acked_suvd, ed_seen ? 1 : 0);
            goto done;
        }
    }

    failed = false;
done:
    v90_free(tx);
    if (failed) {
        fprintf(stderr, "V.92 native mapped Phase 4 test failed (%s)\n",
                alaw ? "alaw" : "ulaw");
        return false;
    }
    vpcm_log("PASS: V.92 native mapped Phase 4 (CPt/SUVu/CPu over TRN2u, %s)",
             alaw ? "alaw" : "ulaw");
    return true;
}

/* Table 14 ends a CP frame with three zero fill bits.  A Conexant CX93001
 * (6314, 2026-10-21) sends ONE and starts the next frame's 17-one sync
 * straight after it: on its taps the CRC sits at 273:288 (remainder 0), bit
 * 289 is 0 and bits 290:306 are the next sync.  The framer threw every such
 * frame away on its fill bits, and the two ones it had read as fill left
 * the next sync two short, so CP' sat on the line 2.9 s before we accepted
 * one and the peer retrained.  Fill carries nothing the CRC does not cover. */
static bool test_v90_cp_short_fill_back_to_back(void)
{
    vpcm_cp_frame_t cp;
    v90_cp_rx_t rx;
    v90_cp_test_capture_t capture;
    uint8_t bits[VPCM_CP_MAX_BITS];
    int nbits;
    enum { COPIES = 6 };

    vpcm_log("Test: V.90 CP frames with one fill bit, back to back");
    memset(&capture, 0, sizeof(capture));
    vpcm_cp_init(&cp);
    cp.v90_compatibility = false;   /* CPt */
    cp.drn = 9;
    cp.upstream_rate_mask = 0x1FFF;
    cp.constellation_count = 1;
    vpcm_cp_enable_odd_ucodes(cp.masks[0]);
    if (!vpcm_cp_encode_modulated_bits(&cp, 4, bits, &nbits) || nbits != 292
        || bits[289] || bits[290] || bits[291]) {
        fprintf(stderr, "could not build a 292-bit 4-point CPt\n");
        return false;
    }
    v90_cp_rx_init(&rx, 4, false, v90_cp_test_frame_handler, &capture);
    for (int copy = 0;  copy < COPIES;  copy++)
    {
        for (int i = 0;  i < 290;  i++)
            v90_cp_rx_put_bit(&rx, bits[i]);
    }
    /* The last frame's two missing bits are the start of whatever follows. */
    v90_cp_rx_put_bit(&rx, 1);
    v90_cp_rx_put_bit(&rx, 1);
    if (capture.count != COPIES || rx.valid_frames != COPIES
        || !vpcm_cp_frames_equal(&cp, &capture.frame)) {
        fprintf(stderr, "short-fill CP: %d of %d frames accepted (sync %u, "
                "structure rejects %u)\n", capture.count, COPIES,
                (unsigned) rx.sync_candidates,
                (unsigned) rx.structure_rejected_frames);
        return false;
    }
    vpcm_log("  PASS: %d back-to-back one-fill-bit CPt frames accepted", COPIES);
    return true;
}

/* Agere's CPt as it reached us on the D-Modem rig (CT 128, 2026-11-25),
 * decoded independently from the receive tap at 33 dB: one fill bit, and
 * b2 = 0xbf = -65/64, one LSB past V.90 5.4.5.6's |b2| <= 1 (its zeros sit
 * just beyond its poles a1 = +1, a2 = -1).  The CRC is intact.  We rejected
 * every copy on the coefficient, so Ri ran until Agere retrained (9.4.2.2).
 * b1/b2 are the zeros of the shaping metric filter and stay finite at any
 * value; only the poles a1/a2 are held to unity. */
static bool test_v90_cp_agere_shaping_zero(void)
{
    static const char frame[] =
        "11111111111111111000010010000001000011111111111111000000000000000100"
        "00000001000000011011111100111111010000000000000000000000000000000000"
        "00000000000000000000000000000000000100000000000000000000100000000000"
        "01000000100000010000100010010001000101010000000000000000000000000000"
        "010111101110010010";
    v90_cp_rx_t rx;
    v90_cp_test_capture_t capture;
    enum { COPIES = 3 };

    vpcm_log("Test: V.90 CPt with a spectral-shaping zero past unity (Agere)");
    if (sizeof(frame) - 1 != 290) {
        fprintf(stderr, "Agere CPt fixture is %d bits, not 290\n",
                (int) (sizeof(frame) - 1));
        return false;
    }
    memset(&capture, 0, sizeof(capture));
    v90_cp_rx_init(&rx, 4, false, v90_cp_test_frame_handler, &capture);
    for (int copy = 0;  copy < COPIES;  copy++)
    {
        for (int i = 0;  i < 290;  i++)
            v90_cp_rx_put_bit(&rx, frame[i] == '1');
    }
    v90_cp_rx_put_bit(&rx, 1);
    v90_cp_rx_put_bit(&rx, 1);
    if (capture.count != COPIES
        || capture.frame.v90_compatibility
        || capture.frame.drn != 18
        || capture.frame.shaping_redundancy != 1
        || capture.frame.shaping_lookahead != 1
        || capture.frame.shaping_a1_q1_6 != 0x40
        || capture.frame.shaping_a2_q1_6 != 0xc0
        || capture.frame.shaping_b1_q1_6 != 0x3f
        || capture.frame.shaping_b2_q1_6 != 0xbf) {
        fprintf(stderr, "Agere CPt: %d of %d frames accepted (semantic "
                "rejects %u, crc rejects %u)\n", capture.count, COPIES,
                (unsigned) rx.semantic_rejected_frames,
                (unsigned) rx.crc_rejected_frames);
        return false;
    }
    vpcm_log("  PASS: %d Agere CPt copies accepted, b2 = -65/64", COPIES);
    return true;
}

/* The end of Agere's Phase 4 SCR, its one CP and its one CP' (V.90
 * 9.4.2.2-.4), as our CP bit tap demodulated them on the D-Modem rig
 * (CT 128, 2026-11-25; Agere V.92 without PCM upstream, codec constellations
 * differ, so 426-bit frames).  SCR ends in ones then zeros, which reads as a
 * sync 41 bits before the real one; the framer took that false frame's length
 * from noise and swallowed the CP and the CP' with it, and Agere retrained
 * after its data timed out.  Start bits now expose the false sync within 17
 * bits, and the framer hunts again through what it had collected. */
static bool test_v90_cp_false_sync_before_cp(void)
{
    static const char tap[] =
        "11111111111111111111111111111111111111111111111111111111111111111111"
        "11111111111111111111111111111111111100000000000000000000000011111111"
        "11111111100100101000000100001111111111111100000000000000010000000001"
        "00000001101111111111111111111011010110000101000000110000000000000000"
        "00100000000000000000100000000000010000000100000010001000100010001010"
        "10101010100111111111111111101111111111111111011111111111100000000000"
        "00000000000000000000100000000000010000000100000010001000100010001010"
        "10101010100111111111111111101111111111111111011111111111100000000000"
        "00000000000101110001101101101111111111111111100100101000000101001111"
        "11111111110000000000000001000000000100000001101111110011111101000000"
        "00000000000000000000100000000000000000100000000000010000000100000010"
        "00100010001000101010101010100111111111111111101111111111111111011111"
        "11111110000000000000000000000000000000100000000000010000000100000010"
        "00100010001000101010101010100111111111111111101111111111111111011111"
        "1111111000000000000000000000001101100111110000111111111111";
    v90_cp_rx_t rx;
    v90_cp_test_capture_t capture;

    vpcm_log("Test: V.90 CP' behind a false sync at the end of SCR (Agere)");
    memset(&capture, 0, sizeof(capture));
    v90_cp_rx_init(&rx, 4, false, v90_cp_test_frame_handler, &capture);
    for (int i = 0;  tap[i];  i++)
        v90_cp_rx_put_bit(&rx, tap[i] == '1');
    for (int i = 0;  i < 30;  i++)
        v90_cp_rx_put_bit(&rx, 1);
    if (capture.count < 1
        || !capture.frame.v90_compatibility
        || !capture.frame.acknowledge
        || capture.frame.drn != 20
        || !capture.frame.codec_constellations_differ
        || rx.superseded_syncs < 1) {
        fprintf(stderr, "Agere CP': %d frames accepted, %u superseded syncs (structure rejects "
                "%u, crc rejects %u)\n", capture.count,
                (unsigned) rx.superseded_syncs,
                (unsigned) rx.structure_rejected_frames,
                (unsigned) rx.crc_rejected_frames);
        return false;
    }
    vpcm_log("  PASS: Agere CP' (drn 20) accepted behind the false sync");
    return true;
}

static bool test_v90_strict_cp_bitstream_receiver(v91_law_t law)
{
    const bool alaw = (law == V91_LAW_ALAW);
    const char *law_name = alaw ? "alaw" : "ulaw";
    vpcm_cp_frame_t cp;
    v90_cp_rx_t rx;
    v90_cp_test_capture_t capture;
    uint8_t bits[VPCM_CP_MAX_BITS];
    uint8_t damaged[VPCM_CP_MAX_BITS];
    int nbits;

    vpcm_log("Test: V.90 strict CP bitstream receiver (%s)", law_name);
    memset(&capture, 0, sizeof(capture));
    vpcm_cp_init(&cp);
    cp.v90_compatibility = false; /* Table 14 bit 19: CPt */
    cp.drn = 12;
    cp.codec_alaw = alaw;
    cp.upstream_rate_mask = 0x1FFF;
    cp.constellation_count = 2;
    cp.dfi[0] = 0;
    cp.dfi[1] = 1;
    cp.dfi[2] = 0;
    cp.dfi[3] = 1;
    cp.dfi[4] = 0;
    cp.dfi[5] = 1;
    vpcm_cp_enable_odd_ucodes(cp.masks[0]);
    vpcm_cp_enable_all_ucodes(cp.masks[1]);
    if (!vpcm_cp_encode_modulated_bits(&cp, 4, bits, &nbits)
        || nbits != vpcm_cp_modulated_bit_length(&cp, 4)
        || nbits != 428
        || bits[19] != 0) {
        fprintf(stderr, "V.90 strict CP test could not build 4-point CPt\n");
        return false;
    }

    v90_cp_rx_init(&rx, 4, alaw, v90_cp_test_frame_handler, &capture);
    for (int i = 0; i < 23; i++)
        v90_cp_rx_put_bit(&rx, i & 1);

    memcpy(damaged, bits, (size_t)nbits);
    damaged[200] ^= 1;
    for (int i = 0; i < nbits; i++)
        v90_cp_rx_put_bit(&rx, damaged[i]);
    if (capture.count != 0 || rx.rejected_frames != 1
        || rx.crc_rejected_frames != 1
        || rx.semantic_rejected_frames != 0
        || rx.structure_rejected_frames != 0) {
        fprintf(stderr, "V.90 strict CP receiver accepted a CRC-damaged frame\n");
        return false;
    }

    /* Table 14 bit 18 is reserved and NOT interpreted by the digital modem:
     * a CRC-valid CP with it set is accepted (v92_startup_test covers that;
     * BinModem audit finding 6). */

    cp.v90_compatibility = true; /* Data-mode CP is also a valid Table 14 frame. */
    if (!vpcm_cp_encode_modulated_bits(&cp, 4, damaged, &nbits))
        return false;
    if (damaged[19] != 1) {
        fprintf(stderr, "V.90 data-mode CP did not set Table 14 bit 19\n");
        return false;
    }
    for (int i = 0; i < nbits; i++)
        v90_cp_rx_put_bit(&rx, damaged[i]);
    if (capture.count != 1 || rx.valid_frames != 1
        || !vpcm_cp_frames_equal(&cp, &capture.frame)) {
        fprintf(stderr, "V.90 strict CP receiver rejected a valid data-mode CP\n");
        return false;
    }
    cp.v90_compatibility = false;

    cp.drn = 23;
    if (!vpcm_cp_encode_modulated_bits(&cp, 4, damaged, &nbits))
        return false;
    for (int i = 0; i < nbits; i++)
        v90_cp_rx_put_bit(&rx, damaged[i]);
    if (capture.count != 1 || rx.rejected_frames != 2) {
        fprintf(stderr, "V.90 strict CP receiver accepted DRN above 22\n");
        return false;
    }
    cp.drn = 12;

    cp.codec_alaw = !alaw;
    if (!vpcm_cp_encode_modulated_bits(&cp, 4, damaged, &nbits))
        return false;
    for (int i = 0; i < nbits; i++)
        v90_cp_rx_put_bit(&rx, damaged[i]);
    if (capture.count != 1 || rx.rejected_frames != 3) {
        fprintf(stderr, "V.90 strict CP receiver accepted the wrong codec law\n");
        return false;
    }

    cp.codec_alaw = alaw;
    cp.shaping_redundancy = 1;
    if (!vpcm_cp_encode_modulated_bits(&cp, 4, damaged, &nbits))
        return false;
    for (int i = 0; i < nbits; i++)
        v90_cp_rx_put_bit(&rx, damaged[i]);
    if (capture.count != 2 || rx.valid_frames != 2
        || !vpcm_cp_frames_equal(&cp, &capture.frame)) {
        fprintf(stderr, "V.90 strict CP receiver rejected a valid shaped CPt\n");
        return false;
    }
    cp.shaping_redundancy = 0;

    cp.upstream_rate_mask = 0;
    if (!vpcm_cp_encode_modulated_bits(&cp, 4, damaged, &nbits))
        return false;
    for (int i = 0; i < nbits; i++)
        v90_cp_rx_put_bit(&rx, damaged[i]);
    if (capture.count != 2 || rx.rejected_frames != 4) {
        fprintf(stderr, "V.90 strict CP receiver accepted an empty upstream-rate mask\n");
        return false;
    }
    cp.upstream_rate_mask = 0x1FFF;
    cp.shaping_lookahead = 2;
    cp.trn1d_gain_q3_13 = 0x2345;
    cp.shaping_a1_q1_6 = 0x12;
    cp.shaping_a2_q1_6 = 0xE7;
    cp.shaping_b1_q1_6 = 0x09;
    cp.shaping_b2_q1_6 = 0xF4;

    if (!vpcm_cp_encode_modulated_bits(&cp, 4, bits, &nbits))
        return false;
    for (int i = 0; i < nbits; i++)
        v90_cp_rx_put_bit(&rx, bits[i]);
    if (capture.count != 3
        || rx.valid_frames != 3
        || !vpcm_cp_frames_equal(&cp, &capture.frame)) {
        fprintf(stderr, "V.90 strict CP receiver rejected a valid CPt frame\n");
        return false;
    }

    cp.constellation_count = 1;
    memset(cp.dfi, 0, sizeof(cp.dfi));
    cp.codec_constellations_differ = true;
    vpcm_cp_enable_all_ucodes(cp.masks[0]);
    vpcm_cp_enable_odd_ucodes(cp.codec_masks[0]);
    if (!vpcm_cp_encode_modulated_bits(&cp, 4, bits, &nbits)
        || nbits != 428 || bits[128] != 1) {
        fprintf(stderr,
                "V.90 strict CP test could not build bit-128 codec mask\n");
        return false;
    }
    for (int i = 0; i < nbits; i++)
        v90_cp_rx_put_bit(&rx, bits[i]);
    if (capture.count != 4
        || rx.valid_frames != 4
        || !vpcm_cp_frames_equal(&cp, &capture.frame)) {
        fprintf(stderr,
                "V.90 strict CP receiver rejected bit-128 codec mask\n");
        return false;
    }

    /* Table 14 allows six transmitter constellations and, when bit 128 is
     * set, six additional codec-output masks.  This is the longest legal
     * CP/CP' frame and guards the receiver capacity used by live captures. */
    cp.constellation_count = VPCM_CP_MAX_CONSTELLATIONS;
    cp.codec_constellations_differ = true;
    for (int c = 0; c < VPCM_CP_MAX_CONSTELLATIONS; c++) {
        cp.dfi[c] = (uint8_t)c;
        memset(cp.masks[c], 0, sizeof(cp.masks[c]));
        memset(cp.codec_masks[c], 0, sizeof(cp.codec_masks[c]));
        for (int ucode = 0; ucode < VPCM_CP_MASK_BITS; ucode++) {
            vpcm_cp_mask_set(cp.masks[c], ucode,
                             (ucode % VPCM_CP_MAX_CONSTELLATIONS) <= c);
            vpcm_cp_mask_set(cp.codec_masks[c], ucode,
                             (ucode % VPCM_CP_MAX_CONSTELLATIONS) >= c);
        }
    }
    if (!vpcm_cp_encode_modulated_bits(&cp, 4, bits, &nbits)
        || nbits != VPCM_CP_MAX_BITS
        || nbits != 1788
        || bits[128] != 1) {
        fprintf(stderr,
                "V.90 strict CP test could not build maximum Table-14 frame\n");
        return false;
    }
    for (int i = 0; i < nbits; i++)
        v90_cp_rx_put_bit(&rx, bits[i]);
    if (capture.count != 5
        || rx.valid_frames != 5
        || rx.sync_candidates != 9
        || rx.crc_rejected_frames != 1
        || rx.semantic_rejected_frames != 3
        || rx.structure_rejected_frames != 0
        || !vpcm_cp_frames_equal(&cp, &capture.frame)) {
        fprintf(stderr,
                "V.90 strict CP receiver rejected maximum Table-14 frame\n");
        return false;
    }

    vpcm_log("PASS: V.90 strict CP bitstream receiver (%s, bits=%d)",
             law_name, nbits);
    return true;
}

static v90_state_t *v90_test_create_negotiated_mapper(v91_law_t law,
                                                       int drn,
                                                       int shaping_redundancy,
                                                       int lookahead)
{
    v90_law_t v90_law = (law == V91_LAW_ALAW) ? V90_LAW_ALAW : V90_LAW_ULAW;
    v90_state_t *tx;
    vpcm_cp_frame_t cpt;
    vpcm_cp_frame_t cp;

    tx = v90_init_data_pump(v90_law);
    if (!tx)
        return NULL;
    vpcm_cp_init(&cpt);
    cpt.v90_compatibility = false;
    cpt.drn = 4;
    cpt.codec_alaw = (law == V91_LAW_ALAW);
    cpt.upstream_rate_mask = 0x1FFF;
    vpcm_cp_enable_all_ucodes(cpt.masks[0]);
    if (!v90_set_phase4_cp(tx, &cpt)) {
        v90_free(tx);
        return NULL;
    }

    cp = cpt;
    cp.v90_compatibility = true;
    cp.drn = (uint8_t)drn;
    cp.shaping_redundancy = (uint8_t)shaping_redundancy;
    cp.shaping_lookahead = (uint8_t)lookahead;
    cp.shaping_a1_q1_6 = 0x18; /* +0.375 */
    cp.shaping_a2_q1_6 = 0xF0; /* -0.250 */
    cp.shaping_b1_q1_6 = 0x10; /* +0.250 */
    cp.shaping_b2_q1_6 = 0xF8; /* -0.125 */
    if (!v90_set_phase4_cp(tx, &cp)) {
        v90_free(tx);
        return NULL;
    }
    v90_reset_data_mode(tx);
    return tx;
}

static bool test_v90_negotiated_data_rates(v91_law_t law)
{
    enum { FRAMES = 97, INPUT_BYTES = 520 };
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    uint8_t input[INPUT_BYTES];
    uint8_t codewords[6];

    vpcm_log("Test: V.90 negotiated Sr=0 data rates (%s)", law_name);
    fill_pattern(input, INPUT_BYTES, 0x905A0000U ^ (uint32_t)law);
    for (int drn = 1; drn <= 22; drn++) {
        v90_state_t *tx = v90_test_create_negotiated_mapper(law, drn, 0, 0);
        int total_consumed = 0;
        int d = drn + 20;
        int expected_consumed = (FRAMES * d + 7) / 8;

        if (!tx) {
            fprintf(stderr, "V.90 could not configure drn=%d Sr=0\n", drn);
            return false;
        }
        if (v90_data_bits_per_frame(tx) != d) {
            fprintf(stderr, "V.90 drn=%d selected D=%d instead of %d\n",
                    drn, v90_data_bits_per_frame(tx), d);
            v90_free(tx);
            return false;
        }
        for (int frame = 0; frame < FRAMES; frame++) {
            int consumed = 0;

            if (v90_tx_data_frame_codewords(tx,
                                            codewords,
                                            input + total_consumed,
                                            INPUT_BYTES - total_consumed,
                                            &consumed,
                                            false) != 6) {
                fprintf(stderr, "V.90 drn=%d stalled at frame %d\n", drn, frame);
                v90_free(tx);
                return false;
            }
            total_consumed += consumed;
        }
        if (total_consumed != expected_consumed) {
            fprintf(stderr, "V.90 drn=%d consumed %d bytes; expected %d\n",
                    drn, total_consumed, expected_consumed);
            v90_free(tx);
            return false;
        }
        v90_free(tx);
    }
    vpcm_log("PASS: V.90 negotiated Sr=0 data rates (%s, drn=1..22)", law_name);
    return true;
}

static bool test_v90_spectral_shaping(v91_law_t law)
{
    enum { FRAMES = 256, INPUT_BYTES = 1024 };
    static const uint8_t first_frame[2][3][6] = {
        {
            {0x54, 0xEF, 0x2A, 0x00, 0x80, 0x80},
            {0x29, 0xDF, 0x55, 0x00, 0x80, 0x80},
            {0x53, 0xBE, 0x2B, 0x01, 0x80, 0x80}
        },
        {
            {0x77, 0x55, 0x78, 0xAC, 0xAA, 0x2A},
            {0x11, 0x55, 0x0F, 0x27, 0xAA, 0xAA},
            {0x5D, 0x54, 0xE1, 0xB0, 0x2A, 0x2A}
        }
    };
    static const uint8_t first_frame_ld1[2][3][6] = {
        {
            {0x54, 0xEF, 0x2A, 0x00, 0x80, 0x80},
            {0xA9, 0x5F, 0xD5, 0x00, 0x00, 0x80},
            {0xD3, 0x3E, 0x2B, 0x81, 0x80, 0x00}
        },
        {
            {0x77, 0x55, 0x78, 0xAC, 0xAA, 0x2A},
            {0x11, 0x55, 0x0F, 0x27, 0xAA, 0xAA},
            {0x5D, 0x54, 0xE1, 0xB0, 0x2A, 0x2A}
        }
    };
    int law_index = (law == V91_LAW_ALAW) ? 1 : 0;
    const char *law_name = (law == V91_LAW_ALAW) ? "alaw" : "ulaw";
    uint8_t input[INPUT_BYTES];
    uint8_t codewords[6];
    bool vector_mismatch = false;

    vpcm_log("Test: V.90 Sr=1/2/3 spectral shaping ld=0..3 (%s)", law_name);
    fill_pattern(input, INPUT_BYTES, 0x905A5100U ^ (uint32_t)law);
    for (int lookahead = 0; lookahead <= 3; lookahead++) {
        for (int sr = 1; sr <= 3; sr++) {
            v90_state_t *tx = v90_test_create_negotiated_mapper(law, 9, sr, lookahead);
            int total_consumed = 0;
            int output_frames = 0;
            int delay_frames = (lookahead + sr - 1) / sr;
            int submissions = FRAMES + delay_frames;

            if (!tx) {
                fprintf(stderr, "V.90 could not configure Sr=%d ld=%d\n",
                        sr, lookahead);
                return false;
            }
            for (int submission = 0; submission < submissions; submission++) {
                int consumed = 0;
                int produced;

                produced = v90_tx_data_frame_codewords(tx,
                                                        codewords,
                                                        input + total_consumed,
                                                        INPUT_BYTES - total_consumed,
                                                        &consumed,
                                                        false);
                total_consumed += consumed;
                if (submission < delay_frames) {
                    if (produced != 0)
                        goto shaping_failure;
                    continue;
                }
                if (produced != 6) {
shaping_failure:
                    fprintf(stderr,
                            "V.90 Sr=%d ld=%d stalled at submission %d\n",
                            sr, lookahead, submission);
                    v90_free(tx);
                    return false;
                }
                if (output_frames == 0 && lookahead == 0) {
                    if (memcmp(codewords, first_frame[law_index][sr - 1], 6) != 0) {
                        fprintf(stderr,
                                "V.90 Sr=%d ld=0 first-frame vector mismatch (%s): %02X %02X %02X %02X %02X %02X\n",
                                sr, law_name,
                                codewords[0], codewords[1], codewords[2],
                                codewords[3], codewords[4], codewords[5]);
                        vector_mismatch = true;
                    }
                } else if (output_frames == 0 && lookahead == 1
                           && memcmp(codewords,
                                     first_frame_ld1[law_index][sr - 1],
                                     6) != 0) {
                    fprintf(stderr,
                            "V.90 Sr=%d ld=1 first-frame vector mismatch (%s): %02X %02X %02X %02X %02X %02X\n",
                            sr, law_name,
                            codewords[0], codewords[1], codewords[2],
                            codewords[3], codewords[4], codewords[5]);
                    vector_mismatch = true;
                }
                output_frames++;
            }
            if (output_frames != FRAMES
                || total_consumed != (submissions * 29 + 7) / 8) {
                fprintf(stderr,
                        "V.90 Sr=%d ld=%d reservoir drifted (frames=%d bytes=%d)\n",
                        sr, lookahead, output_frames, total_consumed);
                v90_free(tx);
                return false;
            }
            v90_free(tx);
        }
    }
    if (vector_mismatch)
        return false;
    vpcm_log("PASS: V.90 Sr=1/2/3 spectral shaping ld=0..3 (%s)", law_name);
    return true;
}

static bool test_spandsp_v90_info_startup_over_analog_g711(v91_law_t law);
static int run_v91_e2e_mode(v91_law_t law, int data_seconds);
static int run_v92_e2e_mode(v91_law_t law, int data_seconds);
static bool run_v91_single_e2e_call_pjsip(v91_law_t law, int data_seconds, uint32_t seed);
static const char *vpcm_pjsip_role_to_str(vpcm_pjsip_role_t role);
static vpcm_pjsip_role_t vpcm_pjsip_parse_role(const char *role_env);
static bool vpcm_run_pjsip_payload_loop(v91_law_t law, int data_seconds, uint32_t seed);
static void vpcm_pjsip_modem_reset(void);
static void vpcm_pjsip_modem_cleanup(void);
static bool vpcm_pjsip_modem_prepare(v91_law_t law, int data_seconds, uint32_t seed,
                                     int packet_codewords_per_pull);
static void vpcm_pjsip_modem_handle_rtp_rx_payload(const uint8_t *payload, int payload_len);
static void vpcm_pjsip_modem_fill_rtp_tx_payload(uint8_t *payload, int payload_len);
static pj_status_t vpcm_pjsip_passthrough_port_create(const pjmedia_port *source_port,
                                                      unsigned payload_samples_per_frame,
                                                      pjmedia_port **p_port);

static void vpcm_handle_sigint(int sig)
{
    (void) sig;
    g_vpcm_stop_requested = 1;
}

static double vpcm_monotonic_seconds(void)
{
    struct timespec ts;

    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0)
        return 0.0;
    return (double) ts.tv_sec + ((double) ts.tv_nsec / 1000000000.0);
}

static void vpcm_maybe_realtime_pace_samples(int samples)
{
    struct timespec req;
    struct timespec rem;
    long long total_ns;

    if (!g_vpcm_realtime || samples <= 0)
        return;
    total_ns = ((long long) samples * 1000000000LL) / 8000LL;
    if (total_ns <= 0)
        return;
    req.tv_sec = (time_t) (total_ns / 1000000000LL);
    req.tv_nsec = (long) (total_ns % 1000000000LL);
    while (nanosleep(&req, &rem) != 0) {
        if (errno != EINTR)
            break;
        if (g_vpcm_stop_requested)
            break;
        req = rem;
    }
}

static const char *vpcm_law_to_str(v91_law_t law)
{
    return (law == V91_LAW_ALAW) ? "A-law" : "u-law";
}

static const char *vpcm_path_mode_to_str(vpcm_path_mode_t mode)
{
    return (mode == VPCM_PATH_ANALOG_G711) ? "analog-over-G.711" : "raw-G.711";
}

static const char *vpcm_pjsip_role_to_str(vpcm_pjsip_role_t role)
{
    return (role == VPCM_PJSIP_ROLE_ANSWERER) ? "answerer" : "caller";
}

static const char *vpcm_pjsip_inv_state_to_str(pjsip_inv_state state)
{
    switch (state) {
    case PJSIP_INV_STATE_NULL: return "NULL";
    case PJSIP_INV_STATE_CALLING: return "CALLING";
    case PJSIP_INV_STATE_INCOMING: return "INCOMING";
    case PJSIP_INV_STATE_EARLY: return "EARLY";
    case PJSIP_INV_STATE_CONNECTING: return "CONNECTING";
    case PJSIP_INV_STATE_CONFIRMED: return "CONFIRMED";
    case PJSIP_INV_STATE_DISCONNECTED: return "DISCONNECTED";
    default: return "UNKNOWN";
    }
}

static vpcm_pjsip_role_t vpcm_pjsip_parse_role(const char *role_env)
{
    if (role_env && role_env[0] != '\0') {
        if (strcasecmp(role_env, "answerer") == 0)
            return VPCM_PJSIP_ROLE_ANSWERER;
        if (strcasecmp(role_env, "callee") == 0)
            return VPCM_PJSIP_ROLE_ANSWERER;
    }
    return VPCM_PJSIP_ROLE_CALLER;
}

static bool vpcm_str_ieq_prefix_n(const char *s, int slen, const char *prefix)
{
    int i;
    int plen;

    if (!s || !prefix)
        return false;
    plen = (int) strlen(prefix);
    if (slen < plen)
        return false;
    for (i = 0; i < plen; i++) {
        unsigned char a;
        unsigned char b;

        a = (unsigned char) s[i];
        b = (unsigned char) prefix[i];
        if (a >= 'A' && a <= 'Z')
            a = (unsigned char) (a + ('a' - 'A'));
        if (b >= 'A' && b <= 'Z')
            b = (unsigned char) (b + ('a' - 'A'));
        if (a != b)
            return false;
    }
    return true;
}

static const char *vpcm_expected_codec_name(v91_law_t law)
{
    return (law == V91_LAW_ALAW) ? "PCMA" : "PCMU";
}

static bool vpcm_is_expected_law_codec(const pjmedia_codec_info *fmt, v91_law_t law)
{
    if (!fmt || !fmt->encoding_name.ptr || fmt->encoding_name.slen <= 0)
        return false;
    return vpcm_str_ieq_prefix_n(fmt->encoding_name.ptr,
                                 fmt->encoding_name.slen,
                                 (law == V91_LAW_ALAW) ? "PCMA" : "PCMU");
}

static bool vpcm_is_g711_codec(const pjmedia_codec_info *fmt)
{
    if (!fmt || !fmt->encoding_name.ptr || fmt->encoding_name.slen <= 0)
        return false;
    return vpcm_str_ieq_prefix_n(fmt->encoding_name.ptr, fmt->encoding_name.slen, "PCMU")
        || vpcm_str_ieq_prefix_n(fmt->encoding_name.ptr, fmt->encoding_name.slen, "PCMA");
}

static pj_status_t vpcm_pjsip_register_g711_passthrough(v91_law_t law)
{
    pjmedia_codec_passthrough_setting setting;
    pjmedia_format fmts[2];
    unsigned cnt;

#if !PJMEDIA_HAS_PASSTHROUGH_CODECS
    (void) law;
    return PJ_ENOTSUP;
#else
    cnt = 0;
    memset(&setting, 0, sizeof(setting));
    memset(fmts, 0, sizeof(fmts));

    if (law == V91_LAW_ALAW || law == V91_LAW_ULAW) {
        if (law == V91_LAW_ULAW) {
            pjmedia_format_init_audio(&fmts[cnt++],
                                      PJMEDIA_FORMAT_PCMU,
                                      8000,
                                      1,
                                      8,
                                      20000,
                                      64000,
                                      64000);
        } else {
            pjmedia_format_init_audio(&fmts[cnt++],
                                      PJMEDIA_FORMAT_PCMA,
                                      8000,
                                      1,
                                      8,
                                      20000,
                                      64000,
                                      64000);
        }
    }

    setting.fmt_cnt = cnt;
    setting.fmts = fmts;
    setting.ilbc_mode = 20;

    /* Re-register explicitly for null-sound operation where ext fmt list is empty. */
    pjmedia_codec_passthrough_deinit();
    return pjmedia_codec_passthrough_init2(pjsua_get_pjmedia_endpt(), &setting);
#endif
}

static void vpcm_pjsip_on_call_state(pjsua_call_id call_id, pjsip_event *e)
{
    pjsua_call_info ci;
    pj_status_t st;

    (void) e;
    st = pjsua_call_get_info(call_id, &ci);
    if (st != PJ_SUCCESS)
        return;
    vpcm_log("PJSIP call state: call_id=%d state=%s status=%d",
             call_id,
             vpcm_pjsip_inv_state_to_str(ci.state),
             ci.last_status);
    if (ci.state == PJSIP_INV_STATE_CONFIRMED)
        g_vpcm_pjsip_runtime.call_confirmed = true;
    if (ci.state == PJSIP_INV_STATE_DISCONNECTED) {
        g_vpcm_pjsip_runtime.call_disconnected = true;
        g_vpcm_pjsip_runtime.disconnect_code = ci.last_status;
    }
}

static void vpcm_pjsip_on_incoming_call(pjsua_acc_id acc_id,
                                        pjsua_call_id call_id,
                                        pjsip_rx_data *rdata)
{
    pj_status_t st;
    pjsua_call_info ci;

    (void) acc_id;
    (void) rdata;

    st = pjsua_call_get_info(call_id, &ci);
    if (st == PJ_SUCCESS) {
        vpcm_log("PJSIP incoming INVITE: from=%.*s to=%.*s role=%s",
                 (int) ci.remote_info.slen,
                 ci.remote_info.ptr ? ci.remote_info.ptr : "",
                 (int) ci.local_info.slen,
                 ci.local_info.ptr ? ci.local_info.ptr : "",
                 vpcm_pjsip_role_to_str(g_vpcm_pjsip_runtime.role));
    } else {
        vpcm_log("PJSIP incoming INVITE: call_id=%d role=%s",
                 call_id,
                 vpcm_pjsip_role_to_str(g_vpcm_pjsip_runtime.role));
    }

    if (g_vpcm_pjsip_runtime.role == VPCM_PJSIP_ROLE_ANSWERER
        && g_vpcm_pjsip_runtime.call_id == PJSUA_INVALID_ID) {
        g_vpcm_pjsip_runtime.call_id = call_id;
        st = pjsua_call_answer(call_id, 200, NULL, NULL);
        if (st != PJ_SUCCESS) {
            vpcm_log("PJSIP answer failed: status=%d", st);
            pjsua_call_hangup(call_id, 500, NULL, NULL);
        } else {
            vpcm_log("PJSIP answerer accepted call_id=%d", call_id);
        }
    } else {
        pjsua_call_answer(call_id, 486, NULL, NULL);
        vpcm_log("PJSIP incoming call rejected (busy): active_call=%d role=%s",
                 g_vpcm_pjsip_runtime.call_id,
                 vpcm_pjsip_role_to_str(g_vpcm_pjsip_runtime.role));
    }
}

static pj_status_t vpcm_pjsip_passthrough_put_frame(pjmedia_port *this_port,
                                                    pjmedia_frame *frame)
{
    vpcm_pjsip_passthrough_port_t *port = (vpcm_pjsip_passthrough_port_t *) this_port;
    pjmedia_frame_ext *tx_ext;

    PJ_UNUSED_ARG(frame);
    if (!port || !port->downstream_port)
        return PJ_EINVAL;

    vpcm_pjsip_modem_fill_rtp_tx_payload(port->tx_payload, (int) port->payload_samples_per_frame);

    /* Build the frame_ext directly in tx_ext_buf.  codec_encode() casts
     * the pjmedia_frame* argument straight to pjmedia_frame_ext* and
     * reads subframe_cnt / appends subframes from that address, so we must
     * pass the frame_ext buffer itself as the frame pointer. */
    memset(port->tx_ext_buf, 0, sizeof(port->tx_ext_buf));
    tx_ext = (pjmedia_frame_ext *) port->tx_ext_buf;
    tx_ext->base.type = PJMEDIA_FRAME_TYPE_EXTENDED;
    pjmedia_frame_ext_append_subframe(tx_ext,
                                      port->tx_payload,
                                      port->payload_samples_per_frame * 8U,
                                      port->payload_samples_per_frame);

    return pjmedia_port_put_frame(port->downstream_port, (pjmedia_frame *) tx_ext);
}

static pj_status_t vpcm_pjsip_passthrough_get_frame(pjmedia_port *this_port,
                                                    pjmedia_frame *frame)
{
    vpcm_pjsip_passthrough_port_t *port = (vpcm_pjsip_passthrough_port_t *) this_port;
    pj_status_t st;
    pjmedia_frame_ext *rx_ext;

    if (!port || !frame)
        return PJ_EINVAL;
    if (!port->downstream_port)
        return PJ_EINVAL;

    /* get_frame_ext() casts the pjmedia_frame* argument to pjmedia_frame_ext*
     * and appends subframes starting at that address + sizeof(pjmedia_frame_ext).
     * We must pass the rx_ext_buf buffer itself as the frame pointer so that
     * subframe data lands inside rx_ext_buf rather than past the end of a
     * stack-local pjmedia_frame. */
    rx_ext = (pjmedia_frame_ext *) port->rx_ext_buf;
    pj_bzero(rx_ext, sizeof(pjmedia_frame_ext));

    st = pjmedia_port_get_frame(port->downstream_port, (pjmedia_frame *) rx_ext);
    if (st == PJ_SUCCESS && rx_ext->base.type == PJMEDIA_FRAME_TYPE_EXTENDED) {
        unsigned i;
        for (i = 0; i < rx_ext->subframe_cnt; i++) {
            pjmedia_frame_ext_subframe *sf = pjmedia_frame_ext_get_subframe(rx_ext, i);
            unsigned sf_bytes;
            if (!sf)
                continue;
            sf_bytes = ((unsigned) sf->bitlen + 7U) >> 3;
            if (sf_bytes > 0)
                vpcm_pjsip_modem_handle_rtp_rx_payload((const uint8_t *) sf->data, (int) sf_bytes);
        }
    } else if (st == PJ_SUCCESS && rx_ext->base.type == PJMEDIA_FRAME_TYPE_AUDIO
               && rx_ext->base.buf && rx_ext->base.size > 0) {
        vpcm_pjsip_modem_handle_rtp_rx_payload((const uint8_t *) rx_ext->base.buf,
                                               (int) rx_ext->base.size);
    }

    frame->type = PJMEDIA_FRAME_TYPE_NONE;
    frame->size = 0;
    return PJ_SUCCESS;
}

static pj_status_t vpcm_pjsip_passthrough_on_destroy(pjmedia_port *this_port)
{
    vpcm_pjsip_passthrough_port_t *port = (vpcm_pjsip_passthrough_port_t *) this_port;
    if (port && port->pool)
        pj_pool_release(port->pool);
    return PJ_SUCCESS;
}

static pj_status_t vpcm_pjsip_passthrough_port_create(const pjmedia_port *source_port,
                                                      unsigned payload_samples_per_frame,
                                                      pjmedia_port **p_port)
{
    pjmedia_endpt *endpt = pjsua_get_pjmedia_endpt();
    pj_pool_t *pool;
    vpcm_pjsip_passthrough_port_t *port;

    if (!source_port || !p_port || !endpt)
        return PJ_EINVAL;
    if (source_port->port_data.pdata == &g_vpcm_passthrough_port_marker) {
        *p_port = (pjmedia_port *) source_port;
        return PJ_SUCCESS;
    }
    if (payload_samples_per_frame == 0 || payload_samples_per_frame > 320)
        return PJ_EINVAL;

    pool = pjmedia_endpt_create_pool(endpt, "vpcm-pass-port", 1024, 1024);
    if (!pool)
        return PJ_ENOMEM;

    port = PJ_POOL_ZALLOC_T(pool, vpcm_pjsip_passthrough_port_t);
    port->pool = pool;
    port->downstream_port = (pjmedia_port *) source_port;
    port->payload_samples_per_frame = payload_samples_per_frame;
    port->base.info = source_port->info;
    port->base.port_data.pdata = &g_vpcm_passthrough_port_marker;
    port->base.put_frame = &vpcm_pjsip_passthrough_put_frame;
    port->base.get_frame = &vpcm_pjsip_passthrough_get_frame;
    port->base.on_destroy = &vpcm_pjsip_passthrough_on_destroy;
    *p_port = &port->base;
    return PJ_SUCCESS;
}

static void vpcm_pjsip_on_stream_created2(pjsua_call_id call_id,
                                          pjsua_on_stream_created_param *param)
{
    pjmedia_port *pass_port = NULL;
    unsigned payload_samples_per_frame = 160;

    if (!param)
        return;
    if (call_id != g_vpcm_pjsip_runtime.call_id)
        return;
    if (param->stream_idx != 0)
        return;

    if (param->port
        && param->port->info.fmt.type == PJMEDIA_TYPE_AUDIO
        && param->port->info.fmt.detail_type == PJMEDIA_FORMAT_DETAIL_AUDIO
        && PJMEDIA_PIA_SPF(&param->port->info) > 0
        && PJMEDIA_PIA_SPF(&param->port->info) <= 320) {
        payload_samples_per_frame = PJMEDIA_PIA_SPF(&param->port->info);
    }

    if (param->port
        && param->port->port_data.pdata != &g_vpcm_passthrough_port_marker
        && vpcm_pjsip_passthrough_port_create(param->port,
                                              payload_samples_per_frame,
                                              &pass_port) == PJ_SUCCESS) {
        param->port = pass_port;
        param->destroy_port = PJ_TRUE;
    }

    g_vpcm_pjsip_runtime.stream_port = param->port;
    g_vpcm_pjsip_runtime.stream_ready = (param->port != NULL);
    if (param->stream) {
        g_vpcm_pjsip_runtime.media_tp = pjmedia_stream_get_transport(param->stream);
        g_vpcm_pjsip_runtime.media_tp_ready = (g_vpcm_pjsip_runtime.media_tp != NULL);
    }
    vpcm_log("PJSIP stream created: call_id=%d stream_idx=%u stream_port=%s",
             call_id,
             param->stream_idx,
             param->port ? "ready" : "none");
}

static void vpcm_pjsip_on_call_media_state(pjsua_call_id call_id)
{
    pjsua_call_info ci;
    unsigned i;

    if (pjsua_call_get_info(call_id, &ci) != PJ_SUCCESS)
        return;

    for (i = 0; i < ci.media_cnt; i++) {
        pjsua_stream_info si;
        char codec_name[32];
        int n;

        if (ci.media[i].type != PJMEDIA_TYPE_AUDIO)
            continue;
        if (ci.media[i].status != PJSUA_CALL_MEDIA_ACTIVE
            && ci.media[i].status != PJSUA_CALL_MEDIA_REMOTE_HOLD) {
            continue;
        }
        if (pjsua_call_get_stream_info(call_id, i, &si) != PJ_SUCCESS)
            continue;
        if (si.type != PJMEDIA_TYPE_AUDIO)
            continue;

        n = si.info.aud.fmt.encoding_name.slen;
        if (n < 0)
            n = 0;
        if (n >= (int) sizeof(codec_name))
            n = (int) sizeof(codec_name) - 1;
        memcpy(codec_name, si.info.aud.fmt.encoding_name.ptr, (size_t) n);
        codec_name[n] = '\0';

        g_vpcm_pjsip_runtime.media_codec_checked = true;
        if (!vpcm_is_g711_codec(&si.info.aud.fmt)
            || !vpcm_is_expected_law_codec(&si.info.aud.fmt, g_vpcm_pjsip_runtime.expected_law)) {
            g_vpcm_pjsip_runtime.media_codec_ok = false;
            vpcm_log("PJSIP media reject: negotiated codec=%s pt=%u (expected %s passthrough)",
                     codec_name,
                     si.info.aud.fmt.pt,
                     vpcm_expected_codec_name(g_vpcm_pjsip_runtime.expected_law));
            pjsua_call_hangup(call_id, 488, NULL, NULL);
            return;
        }

        g_vpcm_pjsip_runtime.media_codec_ok = true;
        g_vpcm_pjsip_runtime.media_ready = true;
        g_vpcm_pjsip_runtime.call_conf_port = pjsua_call_get_conf_port(call_id);
        if (!g_vpcm_pjsip_runtime.media_clock_wired
            && g_vpcm_pjsip_runtime.call_conf_port != PJSUA_INVALID_ID) {
            pj_status_t st_a;
            pj_status_t st_b;

            st_a = pjsua_conf_connect(g_vpcm_pjsip_runtime.call_conf_port, 0);
            st_b = pjsua_conf_connect(0, g_vpcm_pjsip_runtime.call_conf_port);
            if (st_a == PJ_SUCCESS && st_b == PJ_SUCCESS) {
                g_vpcm_pjsip_runtime.media_clock_wired = true;
                vpcm_log("PJSIP media clock wired: conf %d <-> 0",
                         g_vpcm_pjsip_runtime.call_conf_port);
            } else {
                vpcm_log("PJSIP media clock wiring failed: conf=%d st_a=%d st_b=%d",
                         g_vpcm_pjsip_runtime.call_conf_port, st_a, st_b);
            }
        }
        vpcm_log("PJSIP media active: codec=%s pt=%u (G.711 passthrough)",
                 codec_name,
                 si.info.aud.fmt.pt);
        return;
    }
}

static pj_status_t vpcm_pjsip_set_g711_only_priorities(v91_law_t law)
{
    pjsua_codec_info codecs[64];
    unsigned count;
    unsigned i;
    bool matched = false;

    count = (unsigned) PJ_ARRAY_SIZE(codecs);
    if (pjsua_enum_codecs(codecs, &count) != PJ_SUCCESS)
        return PJ_EUNKNOWN;
    if (g_vpcm_verbose || g_vpcm_session_diag)
        vpcm_log("PJSIP codec enum count=%u", count);
    for (i = 0; i < count; i++) {
        pj_str_t cid;
        bool wanted;

        cid = codecs[i].codec_id;
        if (g_vpcm_verbose || g_vpcm_session_diag)
            vpcm_log("PJSIP codec[%u]=%.*s", i, cid.slen, cid.ptr ? cid.ptr : "");
        wanted = (cid.ptr != NULL
                  && cid.slen > 0
                  && vpcm_str_ieq_prefix_n(cid.ptr, cid.slen, vpcm_expected_codec_name(law)));
        if (wanted)
            matched = true;
        if (pjsua_codec_set_priority(&cid, wanted ? 255 : 0) != PJ_SUCCESS)
            return PJ_EUNKNOWN;
    }
    if (!matched) {
        vpcm_log("PJSIP codec policy could not find expected codec prefix %s",
                 vpcm_expected_codec_name(law));
    }
    return matched ? PJ_SUCCESS : PJ_ENOTFOUND;
}

static const char *vpcm_v34_rx_stage_to_str(int stage)
{
    switch (stage)
    {
    case V34_RX_STAGE_INFO0: return "INFO0";
    case V34_RX_STAGE_TONE_A: return "TONE_A";
    case V34_RX_STAGE_TONE_B: return "TONE_B";
    case V34_RX_STAGE_L1_L2: return "L1_L2";
    case V34_RX_STAGE_INFO1C: return "INFO1C";
    case V34_RX_STAGE_INFO1A: return "INFO1A";
    case V34_RX_STAGE_PHASE3_WAIT_S: return "PHASE3_WAIT_S";
    case V34_RX_STAGE_PHASE3_TRAINING: return "PHASE3_TRAINING";
    case V34_RX_STAGE_PHASE4_S: return "PHASE4_S";
    case V34_RX_STAGE_PHASE4_S_BAR: return "PHASE4_S_BAR";
    case V34_RX_STAGE_PHASE4_TRN: return "PHASE4_TRN";
    case V34_RX_STAGE_PHASE4_MP: return "PHASE4_MP";
    case V34_RX_STAGE_DATA: return "DATA";
    case V34_RX_STAGE_V90_CP: return "V90_CP";
    default: return "other";
    }
}

static const char *vpcm_v34_event_to_str(int event)
{
    switch (event)
    {
    case V34_EVENT_NONE: return "NONE";
    case V34_EVENT_INFO0_OK: return "INFO0_OK";
    case V34_EVENT_INFO1_OK: return "INFO1_OK";
    case V34_EVENT_S: return "S";
    case V34_EVENT_J: return "J";
    case V34_EVENT_J_DASHED: return "J_DASHED";
    case V34_EVENT_TRAINING_FAILED: return "TRAINING_FAILED";
    default: return "other";
    }
}

static const char *vpcm_v34_trn16_hint_to_str(int value)
{
    if (value < 0)
        return "unknown";
    return value ? "16-point" : "4-point";
}

static const char *vpcm_v34_tx_stage_to_str(int stage)
{
    switch (stage)
    {
    case V34_TX_STAGE_INITIAL_PREAMBLE: return "INITIAL_PREAMBLE";
    case V34_TX_STAGE_INFO0: return "INFO0";
    case V34_TX_STAGE_INITIAL_A: return "INITIAL_A";
    case V34_TX_STAGE_FIRST_A: return "FIRST_A";
    case V34_TX_STAGE_FIRST_NOT_A: return "FIRST_NOT_A";
    case V34_TX_STAGE_FIRST_NOT_A_REVERSAL_SEEN: return "FIRST_NOT_A_REV_SEEN";
    case V34_TX_STAGE_SECOND_A: return "SECOND_A";
    case V34_TX_STAGE_L1: return "L1";
    case V34_TX_STAGE_L2: return "L2";
    case V34_TX_STAGE_POST_L2_A: return "POST_L2_A";
    case V34_TX_STAGE_POST_L2_NOT_A: return "POST_L2_NOT_A";
    case V34_TX_STAGE_A_SILENCE: return "A_SILENCE";
    case V34_TX_STAGE_PRE_INFO1_A: return "PRE_INFO1_A";
    case V34_TX_STAGE_INFOMARKSA: return "INFOMARKSA";
    case V34_TX_STAGE_V90_WAIT_RX_L2: return "V90_WAIT_RX_L2";
    case V34_TX_STAGE_V90_WAIT_TONE_A: return "V90_WAIT_TONE_A";
    case V34_TX_STAGE_V90_WAIT_TONE_A_REV: return "V90_WAIT_TONE_A_REV";
    case V34_TX_STAGE_V90_B_REV_DELAY: return "V90_B_REV_DELAY";
    case V34_TX_STAGE_V90_B_REV_10MS: return "V90_B_REV_10MS";
    case V34_TX_STAGE_V90_WAIT_INFO1A: return "V90_WAIT_INFO1A";
    case V34_TX_STAGE_V90_PHASE2_B: return "V90_PHASE2_B";
    case V34_TX_STAGE_V90_PHASE2_B_INFO0_SEEN: return "V90_PHASE2_B_INFO0_SEEN";
    case V34_TX_STAGE_V90_RETRAIN_SILENCE: return "V90_RETRAIN_SILENCE";
    case V34_TX_STAGE_INFO1: return "INFO1";
    case V34_TX_STAGE_FIRST_B: return "FIRST_B";
    case V34_TX_STAGE_FIRST_B_INFO_SEEN: return "FIRST_B_INFO_SEEN";
    case V34_TX_STAGE_FIRST_NOT_B_WAIT: return "FIRST_NOT_B_WAIT";
    case V34_TX_STAGE_FIRST_NOT_B: return "FIRST_NOT_B";
    case V34_TX_STAGE_FIRST_B_SILENCE: return "FIRST_B_SILENCE";
    case V34_TX_STAGE_FIRST_B_POST_REVERSAL_SILENCE: return "FIRST_B_POST_REV_SILENCE";
    case V34_TX_STAGE_SECOND_B: return "SECOND_B";
    case V34_TX_STAGE_SECOND_B_WAIT: return "SECOND_B_WAIT";
    case V34_TX_STAGE_SECOND_NOT_B: return "SECOND_NOT_B";
    case V34_TX_STAGE_INFO0_RETRY: return "INFO0_RETRY";
    case V34_TX_STAGE_FIRST_S: return "FIRST_S";
    case V34_TX_STAGE_FIRST_NOT_S: return "FIRST_NOT_S";
    case V34_TX_STAGE_MD: return "MD";
    case V34_TX_STAGE_SECOND_S: return "SECOND_S";
    case V34_TX_STAGE_SECOND_NOT_S: return "SECOND_NOT_S";
    case V34_TX_STAGE_TRN: return "TRN";
    case V34_TX_STAGE_J: return "J";
    case V34_TX_STAGE_J_DASHED: return "J_DASHED";
    case V34_TX_STAGE_PHASE4_WAIT: return "PHASE4_WAIT";
    case V34_TX_STAGE_PHASE4_S: return "PHASE4_S";
    case V34_TX_STAGE_PHASE4_NOT_S: return "PHASE4_NOT_S";
    case V34_TX_STAGE_PHASE4_TRN: return "PHASE4_TRN";
    case V34_TX_STAGE_MP: return "MP";
    default: {
        static char buf[32];
        snprintf(buf, sizeof(buf), "stage_%d", stage);
        return buf;
    }
    }
}

static int vpcm_v34_dummy_get_bit(void *user_data)
{
    (void) user_data;
    return 1;
}

static void vpcm_v34_dummy_put_bit(void *user_data, int bit)
{
    (void) user_data;
    (void) bit;
}

static bool test_v90_v34_rx_stage_isolation(void)
{
    v34_state_t *answerer;
    int ordinary_stage;

    vpcm_log("Test: dedicated V.90-over-V.34 CP receive stage");
    answerer = v34_init(NULL, 3200, 21600, false, true,
                        vpcm_v34_dummy_get_bit, NULL,
                        vpcm_v34_dummy_put_bit, NULL);
    if (answerer == NULL)
    {
        fprintf(stderr, "V.90/V.34 RX stage test could not initialize answerer\n");
        return false;
    }

    v34_set_put_phase4_bit(answerer, vpcm_v34_dummy_put_bit, NULL);
    ordinary_stage = v34_get_rx_stage(answerer);
    v34_force_v90_phase4_cp_rx(answerer);
    if (v34_get_rx_stage(answerer) != ordinary_stage)
    {
        fprintf(stderr,
                "V.90/V.34 RX stage test let the V.90 force API alter ordinary V.34 (stage %d -> %d)\n",
                ordinary_stage, v34_get_rx_stage(answerer));
        v34_free(answerer);
        return false;
    }

    v34_set_v90_mode(answerer, V91_LAW_ULAW);
    v34_force_v90_phase4_cp_rx(answerer);
    if (v34_get_rx_stage(answerer) != V34_RX_STAGE_V90_CP)
    {
        fprintf(stderr,
                "V.90/V.34 RX stage test entered %s instead of dedicated V90_CP\n",
                vpcm_v34_rx_stage_to_str(v34_get_rx_stage(answerer)));
        v34_free(answerer);
        return false;
    }

    /* A strict Table-14 rejection is local CP acquisition state. It must not
       fall into the V.34 MP state machine (V.90 9.4.1.1 and 8.5.2). */
    v34_reject_v90_phase4_hypothesis(answerer);
    if (v34_get_rx_stage(answerer) != V34_RX_STAGE_V90_CP)
    {
        fprintf(stderr,
                "V.90/V.34 RX stage test leaked CP rejection into stage %s\n",
                vpcm_v34_rx_stage_to_str(v34_get_rx_stage(answerer)));
        v34_free(answerer);
        return false;
    }

    if (v34_begin_rx_data(answerer) != 0
        || v34_get_rx_stage(answerer) != V34_RX_STAGE_DATA)
    {
        fprintf(stderr,
                "V.90/V.34 RX stage test did not make the explicit E handoff to DATA\n");
        v34_free(answerer);
        return false;
    }

    v34_free(answerer);
    vpcm_log("PASS: V.90 CP acquisition is isolated from V.34 MP framing");
    return true;
}

/* The dedicated V90_CP stage acquires CPt/CP at the 2400-baud control-channel
   rate, then hands to DATA.  V.90 skips the ordinary V.34 MP exchange that
   would reconfigure the receiver for the upstream data baud, so
   v34_v90_prepare_upstream_data() must restore INFO1a's selected 3000/3200
   rate and INFO1d carrier at the seam (V.90 §6.2, §8.2.3.2), without resetting
   the trained equalizer.  Regression for the dead-upstream-RX bug (live
   2026-07-26: DATA entered at baud_rate=0/1800 Hz, zero mapping frames, while
   downstream TX was healthy). */
static bool test_v90_v90cp_upstream_data_reconfiguration(void)
{
    static const struct {
        int code;
        int baud;
        int max_bps;
    } cases[] = {
        {3, 3000, 28800},
        {4, 3200, 31200}
    };

    vpcm_log("Test: V.90 V90_CP -> DATA upstream reconfiguration");
    for (unsigned c = 0; c < sizeof(cases)/sizeof(cases[0]); c++) {
        v34_state_t *answerer = v34_init(
            NULL, 3200, 21600, false, true,
            vpcm_v34_dummy_get_bit, NULL,
            vpcm_v34_dummy_put_bit, NULL);
        int cp_baud;

        if (!answerer) {
            fprintf(stderr, "V.90 upstream reconfiguration init failed\n");
            return false;
        }
        v34_set_put_phase4_bit(answerer, vpcm_v34_dummy_put_bit, NULL);
        v34_set_v90_mode(answerer, V91_LAW_ULAW);
        v34_force_v90_phase4_cp_rx(answerer);
        cp_baud = v34_get_rx_baud_rate(answerer);
        /* §6.2: 3000 tops out at 28800 while 3200 permits 31200. */
        if (cases[c].code == 3
            && v34_v90_prepare_upstream_data(answerer, 3, 1, 31200, 0) == 0) {
            fprintf(stderr, "V.90 accepted illegal 3000/31200 upstream\n");
            v34_free(answerer);
            return false;
        }
        if (v34_v90_prepare_upstream_data(answerer, cases[c].code, 1,
                                           cases[c].max_bps, 0) != 0
            || v34_get_rx_baud_rate(answerer) != cases[c].code
            || v34_get_current_bit_rate(answerer) != cases[c].max_bps
            || v34_get_rx_stage(answerer) != V34_RX_STAGE_V90_CP) {
            fprintf(stderr,
                    "V.90 upstream prepare failed: CP=%d wanted=%d/%d got=%d/%d stage=%s\n",
                    cp_baud, cases[c].baud, cases[c].max_bps,
                    v34_get_rx_baud_rate(answerer),
                    v34_get_current_bit_rate(answerer),
                    vpcm_v34_rx_stage_to_str(v34_get_rx_stage(answerer)));
            v34_free(answerer);
            return false;
        }
        if (v34_begin_rx_data(answerer) != 0
            || v34_get_rx_stage(answerer) != V34_RX_STAGE_DATA
            || v34_get_rx_baud_rate(answerer) != cases[c].code) {
            fprintf(stderr, "V.90 E/DATA handoff lost %d-baud selection\n",
                    cases[c].baud);
            v34_free(answerer);
            return false;
        }
        v34_free(answerer);
    }
    vpcm_log("PASS: V.90 V90_CP -> DATA preserves 3000/3200 and rate ceilings");
    return true;
}

enum { V90_T3_TEST_MAX_BITS = 65536 };

typedef struct {
    uint32_t state;
    uint8_t bits[V90_T3_TEST_MAX_BITS/8];
    int bit_pos;
} v90_t3_test_bits_t;

static int v90_t3_test_get_bit(void *user_data)
{
    v90_t3_test_bits_t *s = user_data;
    int bit;

    s->state = s->state*1664525U + 1013904223U;
    bit = (int)(s->state >> 31);
    if (s->bit_pos < V90_T3_TEST_MAX_BITS) {
        if (bit)
            s->bits[s->bit_pos >> 3] |= (uint8_t)(1U << (s->bit_pos & 7));
        s->bit_pos++;
    }
    return bit;
}

static void v90_t3_test_put_bit(void *user_data, int bit)
{
    v90_t3_test_bits_t *s = user_data;

    if (bit < 0 || s->bit_pos >= V90_T3_TEST_MAX_BITS)
        return;
    if (bit)
        s->bits[s->bit_pos >> 3] |= (uint8_t)(1U << (s->bit_pos & 7));
    s->bit_pos++;
}

static bool test_v90_upstream_t3_case(int baud_code, bool high_carrier,
                                      v91_law_t law)
{
    v90_t3_test_bits_t sent = {.state = 0x90B1D47AU};
    v90_t3_test_bits_t received = {0};
    v34_state_t *tx = NULL;
    v34_state_t *rx = NULL;
    int16_t linear[160];
    int16_t wire[160];
    int64_t input_8k = 0;
    int64_t output_t3 = 0;
    int alignment = -1;
    int checked_bits;
    int baud = baud_code == 3 ? 3000 : 3200;
    int internal_rate = 3*baud;
    bool tx_calling = high_carrier;
    bool ok = false;

    vpcm_log("Test: V.90 upstream T/3 %d-%s DATA over %s",
             baud, high_carrier ? "high" : "low", vpcm_law_to_str(law));
    /* Ordinary V.34 assigns caller TX/answerer RX to high and answerer TX/
       caller RX to low.  Choose roles solely to exercise the requested
       carrier; the forced V.90 DATA seam does not depend on call direction. */
    tx = v34_init(NULL, baud, 21600, tx_calling, true,
                  v90_t3_test_get_bit, &sent,
                  vpcm_v34_dummy_put_bit, NULL);
    rx = v34_init(NULL, baud, 21600, false, true,
                  vpcm_v34_dummy_get_bit, NULL,
                  v90_t3_test_put_bit, &received);
    if (!tx || !rx)
        goto done;
    v34_set_v90_mode(tx, law == V91_LAW_ALAW ? 1 : 0);
    v34_set_v90_mode(rx, law == V91_LAW_ALAW ? 1 : 0);
    v34_set_put_phase4_bit(rx, vpcm_v34_dummy_put_bit, NULL);
    v34_force_v90_phase4_cp_rx(rx);
    {
        int prepare_rc = v34_v90_prepare_upstream_data(rx, baud_code,
                                                           high_carrier ? 1 : 0,
                                                           21600, 0);
        int rx_rc = prepare_rc == 0 ? v34_begin_rx_data(rx) : -2;
        int tx_rc = v34_v90_begin_tx_data(tx, 9, 0, 0, 0, NULL);

        if (prepare_rc != 0 || rx_rc != 0 || tx_rc != 0) {
            fprintf(stderr,
                    "V.90 T/3 setup failed (%d-%s %s prepare=%d rx=%d tx=%d)\n",
                    baud, high_carrier ? "high" : "low", vpcm_law_to_str(law),
                    prepare_rc, rx_rc, tx_rc);
            goto done;
        }
    }
    for (int block = 0; block < 100; block++) {
        int produced = v34_tx(tx, linear, 160);

        if (produced < 0)
            goto done;
        for (int i = produced; i < 160; i++)
            linear[i] = 0;
        for (int i = 0; i < 160; i++) {
            wire[i] = law == V91_LAW_ALAW
                    ? alaw_to_linear(linear_to_alaw(linear[i]))
                    : ulaw_to_linear(linear_to_ulaw(linear[i]));
        }
        if (v34_rx(rx, wire, 160) != 0)
            goto done;
    }
    v34_v90_upstream_sample_counts(rx, &input_8k, &output_t3);
    if (!v34_v90_upstream_rx_acquired(rx)
        || input_8k != 16000 || output_t3 <= input_8k
        || output_t3 > (input_8k*internal_rate)/8000
        || output_t3 < (input_8k*internal_rate)/8000 - 100) {
        fprintf(stderr,
                "V.90 T/3 B1 acquisition failed (%d-%s %s acquired=%d, 8k=%lld, T/3=%lld)\n",
                baud, high_carrier ? "high" : "low", vpcm_law_to_str(law),
                v34_v90_upstream_rx_acquired(rx),
                (long long)input_8k, (long long)output_t3);
        goto done;
    }
    for (int shift = 0; shift + 128 <= received.bit_pos && shift < 4096;
         shift++) {
        int errors = 0;

        for (int bit = 0; bit < 128; bit++) {
            int got = (received.bits[(shift + bit) >> 3]
                       >> ((shift + bit) & 7)) & 1;
            int want = (sent.bits[bit >> 3] >> (bit & 7)) & 1;
            errors += got != want;
        }
        if (errors == 0) {
            alignment = shift;
            break;
        }
    }
    checked_bits = received.bit_pos - alignment;
    if (alignment < 0 || checked_bits > sent.bit_pos)
        goto payload_fail;
    if (checked_bits > 16000)
        checked_bits = 16000;
    if (checked_bits < 8000)
        goto payload_fail;
    for (int bit = 0; bit < checked_bits; bit++) {
        int got = (received.bits[(alignment + bit) >> 3]
                   >> ((alignment + bit) & 7)) & 1;
        int want = (sent.bits[bit >> 3] >> (bit & 7)) & 1;
        if (got != want)
            goto payload_fail;
    }
    ok = true;
    vpcm_log("PASS: V.90 native upstream %d-%s %s DATA, %d bits zero-error "
             "(%lld 8k -> %lld T/3 samples)",
             baud, high_carrier ? "high" : "low", vpcm_law_to_str(law),
             checked_bits, (long long)input_8k, (long long)output_t3);
    goto done;
payload_fail:
    fprintf(stderr,
            "V.90 T/3 DATA payload failed (sent=%d received=%d alignment=%d checked=%d)\n",
            sent.bit_pos, received.bit_pos, alignment, checked_bits);
done:
    if (tx)
        v34_free(tx);
    if (rx)
        v34_free(rx);
    return ok;
}

static bool test_v90_adaptive_ja_acceptance(void)
{
    p3_segment_t segment;

    vpcm_log("Test: adaptive V.90 Ja acquisition policy");
    memset(&segment, 0, sizeof(segment));
    segment.type = P3_SIGNAL_J;

    /* Clean Table 18 evidence remains the low-latency path. */
    segment.length = 48;
    segment.j_table_match_pct = 85;
    segment.j_periodic_match_pct = 70;
    if (!p3_is_adaptive_ja_candidate(&segment, 3200))
        return false;

    /* Captured false TRN candidates: plausible Table score, only 15 ms. */
    segment.j_table_match_pct = 71;
    segment.j_periodic_match_pct = 95;
    if (p3_is_adaptive_ja_candidate(&segment, 3200)) {
        fprintf(stderr, "adaptive Ja policy accepted short TRN coincidence\n");
        return false;
    }

    /* Captured d-modem 3200-low Ja: weak absolute convention, long periodic run. */
    segment.length = 512;  /* 160 ms at 3200; live runs exceed 600 ms. */
    segment.j_table_match_pct = 63;
    segment.j_periodic_match_pct = 85;
    if (!p3_is_adaptive_ja_candidate(&segment, 3200)) {
        fprintf(stderr, "adaptive Ja policy rejected sustained foreign Ja\n");
        return false;
    }

    /* Duration is measured in time, so 3000 receives the same policy. */
    segment.length = 480;
    if (!p3_is_adaptive_ja_candidate(&segment, 3000))
        return false;

    /* Some foreign conventions have no usable absolute Table label at all;
       a 300 ms, highly periodic J run remains structurally unambiguous. */
    segment.length = 960;
    segment.j_table_match_pct = 0;
    segment.j_periodic_match_pct = 95;
    if (!p3_is_adaptive_ja_candidate(&segment, 3200))
        return false;

    segment.type = P3_SIGNAL_TRN;
    if (p3_is_adaptive_ja_candidate(&segment, 3000))
        return false;
    vpcm_log("PASS: adaptive Ja separates short TRN from sustained periodic J");
    return true;
}

static bool test_v90_upstream_t3_b1_acquisition(void)
{
    static const int bauds[] = {3, 4};
    static const v91_law_t laws[] = {V91_LAW_ULAW, V91_LAW_ALAW};

    for (unsigned b = 0; b < sizeof(bauds)/sizeof(bauds[0]); b++) {
        for (int carrier = 0; carrier < 2; carrier++) {
            for (unsigned l = 0; l < sizeof(laws)/sizeof(laws[0]); l++) {
                if (!test_v90_upstream_t3_case(bauds[b], carrier != 0,
                                               laws[l]))
                    return false;
            }
        }
    }
    return true;
}

/* V.90 §9.6 / V.34 §11.6 do not define resynchronization as a private
   receiver-state nudge.  They define a training exchange ending in E/B1 and
   a new superframe.  Prove that an established T/3 receiver reports an
   abrupt, locally irreparable discontinuity early enough for the engine to
   open that exchange, rather than waiting for the one-second carrier-loss
   fallback. */
static bool test_v90_upstream_t3_resync_request(void)
{
    v90_t3_test_bits_t sent = {.state = 0x90B1D47AU};
    v90_t3_test_bits_t received = {0};
    v34_state_t *tx = NULL;
    v34_state_t *rx = NULL;
    int16_t linear[160];
    int16_t wire[160];
    int signalled_block = -1;
    bool ok = false;

    vpcm_log("Test: V.90 §9.6 early upstream resynchronization request");
    tx = v34_init(NULL, 3200, 21600, false, true,
                  v90_t3_test_get_bit, &sent,
                  vpcm_v34_dummy_put_bit, NULL);
    rx = v34_init(NULL, 3200, 21600, false, true,
                  vpcm_v34_dummy_get_bit, NULL,
                  v90_t3_test_put_bit, &received);
    if (!tx || !rx)
        goto done;
    v34_set_v90_mode(tx, 0);
    v34_set_v90_mode(rx, 0);
    v34_set_put_phase4_bit(rx, vpcm_v34_dummy_put_bit, NULL);
    v34_force_v90_phase4_cp_rx(rx);
    if (v34_v90_prepare_upstream_data(rx, 4, 0, 21600, 0) != 0
        || v34_begin_rx_data(rx) != 0
        || v34_v90_begin_tx_data(tx, 9, 0, 0, 0, NULL) != 0)
    {
        fprintf(stderr, "V.90 resync-request setup failed\n");
        goto done;
    }

    /* Four seconds beyond B1 is enough to establish the receiver's own
       3200-symbol clean baseline. */
    for (int block = 0; block < 240; block++) {
        int produced = v34_tx(tx, linear, 160);

        if (produced < 0)
            goto done;
        for (int i = produced; i < 160; i++)
            linear[i] = 0;
        for (int i = 0; i < 160; i++)
            wire[i] = ulaw_to_linear(linear_to_ulaw(linear[i]));
        if (v34_rx(rx, wire, 160) != 0)
            goto done;
    }
    if (!v34_v90_upstream_rx_acquired(rx)
        || v34_v90_upstream_resync_required(rx)
        || v34_v90_upstream_carrier_lost(rx))
    {
        fprintf(stderr, "V.90 resync-request clean baseline was not healthy\n");
        goto done;
    }

    /* Samples with no continuation under any local timing offset.  The event
       must precede carrier_lost, proving the protocol exchange can start
       while the peer may still hear Rd. */
    memset(wire, 0, sizeof(wire));
    for (int block = 0; block < 20; block++) {
        if (v34_rx(rx, wire, 160) != 0)
            goto done;
        if (v34_v90_upstream_resync_required(rx)) {
            signalled_block = block;
            break;
        }
    }
    if (signalled_block < 0 || v34_v90_upstream_carrier_lost(rx)) {
        fprintf(stderr,
                "V.90 resync request was not early (block=%d carrier_lost=%d)\n",
                signalled_block, v34_v90_upstream_carrier_lost(rx));
        goto done;
    }
    v34_v90_upstream_clear_resync_required(rx);
    if (v34_v90_upstream_resync_required(rx)) {
        fprintf(stderr, "V.90 resync request did not clear\n");
        goto done;
    }
    ok = true;
    vpcm_log("PASS: V.90 resync requested after %d ms, before carrier loss",
             (signalled_block + 1)*20);
done:
    if (tx)
        v34_free(tx);
    if (rx)
        v34_free(rx);
    return ok;
}

static void vpcm_packed_bits_to_str(const uint8_t *buf, int bit_count, char *out, size_t out_size)
{
    int i;
    size_t pos;

    pos = 0;
    if (out_size == 0)
        return;
    for (i = 0; i < bit_count && pos + 1 < out_size; i++)
        out[pos++] = (buf[i >> 3] & (1U << (i & 7))) ? '1' : '0';
    out[pos] = '\0';
}

static void vpcm_log(const char *fmt, ...)
{
    va_list ap;

    fprintf(stderr, "[VPCM] ");
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}

static void vpcm_log_e2e_phase(const char *phase, const char *fmt, ...)
{
    va_list ap;

    if (!g_vpcm_compact_e2e && !g_vpcm_session_diag && !g_vpcm_verbose)
        return;

    fprintf(stderr, "[VPCM] [E2E:%s] ", phase);
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}

static bool vpcm_info_frames_equal(const v91_info_frame_t *a, const v91_info_frame_t *b)
{
    return a->reserved_12_25 == b->reserved_12_25
        && a->request_default_dil == b->request_default_dil
        && a->request_control_channel == b->request_control_channel
        && a->acknowledge_info_frame == b->acknowledge_info_frame
        && a->reserved_29_32 == b->reserved_29_32
        && a->max_tx_power == b->max_tx_power
        && a->power_measured_after_digital_impairments == b->power_measured_after_digital_impairments
        && a->tx_uses_alaw == b->tx_uses_alaw
        && a->request_transparent_mode == b->request_transparent_mode
        && a->cleardown_if_transparent_denied == b->cleardown_if_transparent_denied;
}

static bool test_vpcm_cp_robbed_bit_safe_profile(void)
{
    vpcm_cp_frame_t tx;
    vpcm_cp_frame_t rx;
    uint8_t bits[VPCM_CP_MAX_BITS];
    int nbits;
    int idx;

    vpcm_log("Test: VPCM robbed-bit-safe CP profile");

    vpcm_cp_init_robbed_bit_safe_profile(&tx, vpcm_cp_recommended_robbed_bit_drn(), false);
    if (!vpcm_cp_validate(&tx, NULL, 0)) {
        fprintf(stderr, "robbed-bit-safe CP profile validation failed\n");
        return false;
    }
    if (tx.constellation_count != 2 || tx.dfi[VPCM_CP_FRAME_INTERVALS - 1] != 1) {
        fprintf(stderr, "robbed-bit-safe CP profile shape mismatch\n");
        return false;
    }
    if (vpcm_cp_mask_population(tx.masks[0]) != 128 || vpcm_cp_mask_population(tx.masks[1]) != 64) {
        fprintf(stderr, "robbed-bit-safe CP profile population mismatch\n");
        return false;
    }
    for (idx = 0; idx < VPCM_CP_MASK_BITS; idx++) {
        bool expected;

        expected = ((idx & 1) != 0);
        if (vpcm_cp_mask_get(tx.masks[1], idx) != expected) {
            fprintf(stderr, "robbed-bit-safe CP profile odd-Ucode mask mismatch at %d\n", idx);
            return false;
        }
    }
    if (!vpcm_cp_encode_bits(&tx, bits, &nbits) || !vpcm_cp_decode_bits(bits, nbits, &rx)) {
        fprintf(stderr, "robbed-bit-safe CP profile encode/decode failed\n");
        return false;
    }
    if (!vpcm_cp_frames_equal(&tx, &rx)) {
        fprintf(stderr, "robbed-bit-safe CP profile did not round-trip\n");
        return false;
    }

    vpcm_log("PASS: VPCM robbed-bit-safe CP profile (drn=%u, rate=%.0f bps, robbed slot population=%d)",
             tx.drn,
             vpcm_cp_drn_to_bps(tx.drn),
             vpcm_cp_mask_population(tx.masks[1]));
    return true;
}

static void vpcm_bits_to_str(char *out, size_t out_len, const uint8_t *bits, int nbits)
{
    int i;
    size_t pos;

    if (out_len == 0)
        return;
    pos = 0;
    for (i = 0; i < nbits && pos + 1 < out_len; i++)
        out[pos++] = bits[i] ? '1' : '0';
    out[pos] = '\0';
}

static const char *vpcm_info_law_to_str(bool tx_uses_alaw)
{
    return tx_uses_alaw ? "A-law" : "u-law";
}

static void vpcm_log_info_compare_row(const char *field, const char *tx, const char *rx)
{
    vpcm_log("| %-10s | %-18s | %-18s |", field, tx, rx);
}

static void vpcm_format_info_status(char *buf, size_t len, bool ok)
{
    snprintf(buf, len, "%s", ok ? "correct" : "incorrect");
}

static void vpcm_format_info_reserved14(char *buf, size_t len, uint16_t value)
{
    snprintf(buf, len, "0x%04x", value);
}

static void vpcm_format_info_reserved4(char *buf, size_t len, uint8_t value)
{
    snprintf(buf, len, "0x%x", value & 0x0F);
}

static void vpcm_format_info_dil(char *buf, size_t len, bool request_default_dil)
{
    snprintf(buf, len, "%s", request_default_dil ? "default" : "non-default");
}

static void vpcm_format_info_request(char *buf, size_t len, bool requested, const char *true_value, const char *false_value)
{
    snprintf(buf, len, "%s", requested ? true_value : false_value);
}

static void vpcm_format_info_power(char *buf, size_t len, uint8_t max_tx_power)
{
    if (max_tx_power == 0) {
        snprintf(buf, len, "unspecified");
    } else {
        snprintf(buf, len, "%u (%.1f dBm0)", max_tx_power, -0.5 * (double) (max_tx_power + 1));
    }
}

static void vpcm_log_info_diag_compare(const v91_info_diag_t *tx, const v91_info_diag_t *rx)
{
    char tx_bits[V91_INFO_SYMBOLS + 1];
    char rx_bits[V91_INFO_SYMBOLS + 1];
    char tx_buf[64];
    char rx_buf[64];

    vpcm_bits_to_str(tx_bits, sizeof(tx_bits), tx->bits, V91_INFO_SYMBOLS);
    vpcm_bits_to_str(rx_bits, sizeof(rx_bits), rx->bits, V91_INFO_SYMBOLS);

    vpcm_log("+------------+--------------------+--------------------+");
    vpcm_log("| Field      | TX                 | RX                 |");
    vpcm_log("+------------+--------------------+--------------------+");
    vpcm_format_info_status(tx_buf, sizeof(tx_buf), tx->fill_ok);
    vpcm_format_info_status(rx_buf, sizeof(rx_buf), rx->fill_ok);
    vpcm_log_info_compare_row("Fill", tx_buf, rx_buf);
    vpcm_format_info_status(tx_buf, sizeof(tx_buf), tx->sync_ok);
    vpcm_format_info_status(rx_buf, sizeof(rx_buf), rx->sync_ok);
    vpcm_log_info_compare_row("FS", tx_buf, rx_buf);
    vpcm_format_info_reserved14(tx_buf, sizeof(tx_buf), tx->frame.reserved_12_25);
    vpcm_format_info_reserved14(rx_buf, sizeof(rx_buf), rx->frame.reserved_12_25);
    vpcm_log_info_compare_row("RSVD12:25", tx_buf, rx_buf);
    vpcm_format_info_dil(tx_buf, sizeof(tx_buf), tx->frame.request_default_dil);
    vpcm_format_info_dil(rx_buf, sizeof(rx_buf), rx->frame.request_default_dil);
    vpcm_log_info_compare_row("DIL", tx_buf, rx_buf);
    vpcm_format_info_request(tx_buf, sizeof(tx_buf), tx->frame.request_control_channel, "request", "none");
    vpcm_format_info_request(rx_buf, sizeof(rx_buf), rx->frame.request_control_channel, "request", "none");
    vpcm_log_info_compare_row("CC", tx_buf, rx_buf);
    vpcm_format_info_request(tx_buf, sizeof(tx_buf), tx->frame.acknowledge_info_frame, "yes", "no");
    vpcm_format_info_request(rx_buf, sizeof(rx_buf), rx->frame.acknowledge_info_frame, "yes", "no");
    vpcm_log_info_compare_row("ACK", tx_buf, rx_buf);
    vpcm_format_info_reserved4(tx_buf, sizeof(tx_buf), tx->frame.reserved_29_32);
    vpcm_format_info_reserved4(rx_buf, sizeof(rx_buf), rx->frame.reserved_29_32);
    vpcm_log_info_compare_row("RSVD29:32", tx_buf, rx_buf);
    vpcm_format_info_power(tx_buf, sizeof(tx_buf), tx->frame.max_tx_power);
    vpcm_format_info_power(rx_buf, sizeof(rx_buf), rx->frame.max_tx_power);
    vpcm_log_info_compare_row("MaxPwr", tx_buf, rx_buf);
    vpcm_format_info_request(tx_buf, sizeof(tx_buf), tx->frame.power_measured_after_digital_impairments, "receiver", "terminals");
    vpcm_format_info_request(rx_buf, sizeof(rx_buf), rx->frame.power_measured_after_digital_impairments, "receiver", "terminals");
    vpcm_log_info_compare_row("PwrRef", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "%s", vpcm_info_law_to_str(tx->frame.tx_uses_alaw));
    snprintf(rx_buf, sizeof(rx_buf), "%s", vpcm_info_law_to_str(rx->frame.tx_uses_alaw));
    vpcm_log_info_compare_row("PCM", tx_buf, rx_buf);
    vpcm_format_info_request(tx_buf, sizeof(tx_buf), tx->frame.request_transparent_mode, "transparent", "normal");
    vpcm_format_info_request(rx_buf, sizeof(rx_buf), rx->frame.request_transparent_mode, "transparent", "normal");
    vpcm_log_info_compare_row("Mode", tx_buf, rx_buf);
    vpcm_format_info_request(tx_buf, sizeof(tx_buf), tx->frame.cleardown_if_transparent_denied, "cleardown", "continue");
    vpcm_format_info_request(rx_buf, sizeof(rx_buf), rx->frame.cleardown_if_transparent_denied, "cleardown", "continue");
    vpcm_log_info_compare_row("Deny", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "0x%04x", tx->crc_field);
    snprintf(rx_buf, sizeof(rx_buf), "0x%04x", rx->crc_field);
    vpcm_log_info_compare_row("CRC", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "0x%04x", tx->crc_remainder);
    snprintf(rx_buf, sizeof(rx_buf), "0x%04x", rx->crc_remainder);
    vpcm_log_info_compare_row("CRC rem", tx_buf, rx_buf);
    vpcm_format_info_status(tx_buf, sizeof(tx_buf), tx->valid);
    vpcm_format_info_status(rx_buf, sizeof(rx_buf), rx->valid);
    vpcm_log_info_compare_row("INFO", tx_buf, rx_buf);
    vpcm_log("+------------+--------------------+--------------------+");
    vpcm_log("INFO bits TX: %s", tx_bits);
    vpcm_log("INFO bits RX: %s", rx_bits);
    if (g_vpcm_verbose)
        vpcm_log("INFO codeword[0..7] TX/RX: %02x %02x %02x %02x %02x %02x %02x %02x / %02x %02x %02x %02x %02x %02x %02x %02x",
                 tx->codewords[0], tx->codewords[1], tx->codewords[2], tx->codewords[3],
                 tx->codewords[4], tx->codewords[5], tx->codewords[6], tx->codewords[7],
                 rx->codewords[0], rx->codewords[1], rx->codewords[2], rx->codewords[3],
                 rx->codewords[4], rx->codewords[5], rx->codewords[6], rx->codewords[7]);
}

static void vpcm_trace(const char *fmt, ...)
{
    va_list ap;

    if (!g_vpcm_verbose)
        return;
    fprintf(stderr, "[VPCM:trace] ");
    va_start(ap, fmt);
    vfprintf(stderr, fmt, ap);
    va_end(ap);
    fputc('\n', stderr);
}

static void vpcm_log_v8_result(const char *side, const v8_parms_t *result)
{
    char mods[128];

    mods[0] = '\0';
    if (result->jm_cm.modulations & V8_MOD_V22)
        strncat(mods, mods[0] ? "|V22" : "V22", sizeof(mods) - strlen(mods) - 1);
    if (result->jm_cm.modulations & V8_MOD_V34)
        strncat(mods, mods[0] ? "|V34" : "V34", sizeof(mods) - strlen(mods) - 1);
    if (result->jm_cm.modulations & V8_MOD_V90)
        strncat(mods, mods[0] ? "|V90" : "V90", sizeof(mods) - strlen(mods) - 1);
    if (result->jm_cm.modulations & V8_MOD_V92)
        strncat(mods, mods[0] ? "|V92" : "V92", sizeof(mods) - strlen(mods) - 1);
    if (mods[0] == '\0')
        snprintf(mods, sizeof(mods), "none");   /* no strlcpy before glibc 2.38 */

    vpcm_log("V.8 %s result: status=%s (%d) call=%s mods=%s pcm=0x%X pstn=0x%X",
             side,
             v8_status_to_str(result->status), result->status,
             v8_call_function_to_str(result->jm_cm.call_function),
             mods,
             result->jm_cm.pcm_modem_availability,
             result->jm_cm.pstn_access);
}

static uint32_t prng_next(uint32_t *state)
{
    uint32_t x;

    x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

static bool run_v91_info_roundtrip_case(v91_state_t *tx,
                                        v91_state_t *rx,
                                        const char *label,
                                        const v91_info_frame_t *expected_info,
                                        bool require_ack)
{
    uint8_t info_buf[V91_INFO_SYMBOLS];
    v91_info_frame_t info_rx;
    v91_info_diag_t tx_diag;
    v91_info_diag_t rx_diag;
    char validate_reason[128];

    vpcm_log("Case: %s", label);
    if (!v91_info_frame_validate(expected_info, validate_reason, sizeof(validate_reason))) {
        fprintf(stderr, "V.91 INFO validation failed for %s: %s\n", label, validate_reason);
        return false;
    }
    if (!v91_info_build_diag(tx, expected_info, &tx_diag)) {
        fprintf(stderr, "V.91 INFO TX diag build failed for %s\n", label);
        return false;
    }
    if (v91_tx_info_codewords(tx, info_buf, (int) sizeof(info_buf), expected_info) != V91_INFO_SYMBOLS) {
        fprintf(stderr, "V.91 INFO encode length mismatch for %s\n", label);
        return false;
    }
    if (!tx->last_tx_info_valid || !vpcm_info_frames_equal(expected_info, &tx->last_tx_info)) {
        fprintf(stderr, "V.91 TX tracking mismatch for %s\n", label);
        return false;
    }
    if (!v91_info_decode_diag(rx, info_buf, (int) sizeof(info_buf), &rx_diag)) {
        vpcm_log_info_diag_compare(&tx_diag, &rx_diag);
        fprintf(stderr, "V.91 INFO decode failed for %s\n", label);
        return false;
    }
    /* Table 6/V.91 lists the sync bits in time order. A round trip alone
     * would also pass with a transmitter and receiver that reverse them. */
    static const uint8_t preamble[] = {1, 1, 1, 1, 0, 1, 1, 1, 0, 0, 1, 0};
    if (memcmp(rx_diag.bits, preamble, sizeof(preamble)) != 0) {
        fprintf(stderr, "V.91 INFO preamble differs from Table 6 for %s\n", label);
        return false;
    }
    info_rx = rx_diag.frame;
    if (!rx->last_rx_info_valid || !vpcm_info_frames_equal(expected_info, &rx->last_rx_info)) {
        vpcm_log_info_diag_compare(&tx_diag, &rx_diag);
        fprintf(stderr, "V.91 RX tracking mismatch for %s\n", label);
        return false;
    }
    if (!vpcm_info_frames_equal(expected_info, &info_rx)) {
        vpcm_log_info_diag_compare(&tx_diag, &rx_diag);
        fprintf(stderr, "V.91 INFO round-trip mismatch for %s\n", label);
        return false;
    }
    if (require_ack && !info_rx.acknowledge_info_frame) {
        vpcm_log_info_diag_compare(&tx_diag, &rx_diag);
        fprintf(stderr, "V.91 INFO acknowledgement bit missing for %s\n", label);
        return false;
    }
    vpcm_log_info_diag_compare(&tx_diag, &rx_diag);
    return true;
}

static bool vpcm_dil_desc_equal(const v91_dil_desc_t *a, const v91_dil_desc_t *b)
{
    return a->n == b->n
        && a->lsp == b->lsp
        && a->ltp == b->ltp
        && memcmp(a->sp, b->sp, sizeof(a->sp)) == 0
        && memcmp(a->tp, b->tp, sizeof(a->tp)) == 0
        && memcmp(a->h, b->h, sizeof(a->h)) == 0
        && memcmp(a->ref, b->ref, sizeof(a->ref)) == 0
        && memcmp(a->train_u, b->train_u, sizeof(a->train_u)) == 0;
}

static int vpcm_v91_gpc_scramble_bit(uint32_t *reg, int in_bit)
{
    int out_bit;

    out_bit = (in_bit ^ (int) (*reg >> 17) ^ (int) (*reg >> (23 - 1))) & 1;
    *reg = (*reg << 1) | (uint32_t) out_bit;
    return out_bit;
}

static int vpcm_v91_gpc_descramble_bit(uint32_t *reg, int in_bit)
{
    int out_bit;

    out_bit = (in_bit ^ (int) (*reg >> 17) ^ (int) (*reg >> (23 - 1))) & 1;
    *reg = (*reg << 1) | (uint32_t) in_bit;
    return out_bit;
}

static bool vpcm_v91_decode_scrambled_codewords_to_bits(const uint8_t *codewords,
                                                        int ncodewords,
                                                        uint8_t *bits_out)
{
    uint8_t scrambled_bits[VPCM_CP_MAX_BITS];
    uint32_t scramble_reg;
    int sign;
    int prev_sign;
    int i;

    if (ncodewords <= 0 || ncodewords > VPCM_CP_MAX_BITS)
        return false;
    prev_sign = 0;
    for (i = 0; i < ncodewords; i++) {
        sign = (codewords[i] & 0x80) ? 1 : 0;
        scrambled_bits[i] = (uint8_t) (sign ^ prev_sign);
        prev_sign = sign;
    }
    scramble_reg = 0;
    for (i = 0; i < ncodewords; i++)
        bits_out[i] = (uint8_t) vpcm_v91_gpc_descramble_bit(&scramble_reg, scrambled_bits[i] & 1U);
    return true;
}

static bool vpcm_expect_scrambled_ones_sequence(v91_law_t law,
                                                const uint8_t *actual,
                                                int nsymbols,
                                                uint32_t initial_scramble_reg,
                                                int initial_diff_sign,
                                                uint32_t *scramble_reg_out,
                                                int *diff_sign_out)
{
    uint32_t scramble_reg;
    int diff_sign;
    int i;

    scramble_reg = initial_scramble_reg;
    diff_sign = initial_diff_sign;
    for (i = 0; i < nsymbols; i++) {
        diff_sign ^= vpcm_v91_gpc_scramble_bit(&scramble_reg, 1);
        if (actual[i] != v91_ucode_to_codeword(law, 66, diff_sign != 0))
            return false;
    }
    if (scramble_reg_out)
        *scramble_reg_out = scramble_reg;
    if (diff_sign_out)
        *diff_sign_out = diff_sign;
    return true;
}

static bool test_v91_default_dil(v91_law_t law)
{
    v91_state_t tx;
    v91_dil_desc_t dil;
    uint8_t codewords[V91_DEFAULT_DIL_SYMBOLS];
    int count;
    int i;
    int first_seg_start;
    int second_seg_start;
    int last_seg_start;

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    v91_default_dil_init(&dil);
    vpcm_log("Test: V.91 default DIL over raw-G.711 (%s)", vpcm_law_to_str(law));

    if (dil.n != V91_DEFAULT_DIL_SEGMENTS
        || dil.lsp != 12
        || dil.ltp != 12) {
        fprintf(stderr, "V.91 default DIL descriptor header mismatch\n");
        return false;
    }
    for (i = 0; i < 8; i++) {
        if (dil.h[i] != 1 || dil.ref[i] != 0) {
            fprintf(stderr, "V.91 default DIL H/REF mismatch at uchord %d\n", i);
            return false;
        }
    }
    if (dil.train_u[0] != 124 || dil.train_u[1] != 0 || dil.train_u[2] != 123 || dil.train_u[124] != 62) {
        fprintf(stderr, "V.91 default DIL training-Ucode sequence mismatch\n");
        return false;
    }
    if (v91_dil_symbol_count(&dil) != V91_DEFAULT_DIL_SYMBOLS) {
        fprintf(stderr, "V.91 default DIL symbol count mismatch\n");
        return false;
    }

    count = v91_tx_dil_codewords(&tx, codewords, (int) sizeof(codewords), &dil);
    if (count != V91_DEFAULT_DIL_SYMBOLS) {
        fprintf(stderr, "V.91 default DIL encode length mismatch: %d\n", count);
        return false;
    }
    if (!tx.last_tx_dil_valid || !vpcm_dil_desc_equal(&dil, &tx.last_tx_dil)) {
        fprintf(stderr, "V.91 default DIL TX tracking mismatch\n");
        return false;
    }

    first_seg_start = 0;
    second_seg_start = V91_DEFAULT_DIL_SEGMENT_SYMBOLS;
    last_seg_start = V91_DEFAULT_DIL_SYMBOLS - V91_DEFAULT_DIL_SEGMENT_SYMBOLS;
    for (i = 0; i < 6; i++) {
        if (codewords[first_seg_start + i] != v91_ucode_to_codeword(law, 124, false)) {
            fprintf(stderr, "V.91 default DIL first segment negative half mismatch at %d\n", i);
            return false;
        }
        if (codewords[first_seg_start + 6 + i] != v91_ucode_to_codeword(law, 124, true)) {
            fprintf(stderr, "V.91 default DIL first segment positive half mismatch at %d\n", i);
            return false;
        }
        if (codewords[second_seg_start + i] != v91_ucode_to_codeword(law, 0, false)) {
            fprintf(stderr, "V.91 default DIL second segment negative half mismatch at %d\n", i);
            return false;
        }
        if (codewords[second_seg_start + 6 + i] != v91_ucode_to_codeword(law, 0, true)) {
            fprintf(stderr, "V.91 default DIL second segment positive half mismatch at %d\n", i);
            return false;
        }
        if (codewords[last_seg_start + i] != v91_ucode_to_codeword(law, 62, false)) {
            fprintf(stderr, "V.91 default DIL last segment negative half mismatch at %d\n", i);
            return false;
        }
        if (codewords[last_seg_start + 6 + i] != v91_ucode_to_codeword(law, 62, true)) {
            fprintf(stderr, "V.91 default DIL last segment positive half mismatch at %d\n", i);
            return false;
        }
    }

    for (i = 0; i < 6; i++)
        codewords[second_seg_start + i] ^= 0x80;
    if (v91_rx_dil_codewords(&tx, codewords, count, &dil) != (law == V91_LAW_ULAW)
        || tx.rx_dil_ulaw_zero_sign_changed != (law == V91_LAW_ULAW)
        || tx.rx_robbed_bit_detected) {
        fprintf(stderr, "V.91 DIL signed-zero detection mismatch\n");
        return false;
    }

    vpcm_log("PASS: V.91 default DIL over raw-G.711 (%s), segments=%u symbols=%d",
             vpcm_law_to_str(law), dil.n, count);
    return true;
}

static bool test_v91_eu_and_frame_alignment(v91_law_t law)
{
    v91_state_t tx;
    v91_info_frame_t info;
    uint8_t info_buf[V91_INFO_SYMBOLS];
    uint8_t eu[V91_EU_SYMBOLS];
    uint8_t dil[V91_DEFAULT_DIL_SYMBOLS];
    uint8_t expected_eu_symbol;
    int i;

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    vpcm_log("Test: V.91 Eu and frame alignment (%s)", vpcm_law_to_str(law));

    memset(&info, 0, sizeof(info));
    info.request_default_dil = true;
    info.power_measured_after_digital_impairments = true;
    info.tx_uses_alaw = (law == V91_LAW_ALAW);
    info.request_transparent_mode = true;
    info.cleardown_if_transparent_denied = true;

    if (v91_tx_info_codewords(&tx, info_buf, (int) sizeof(info_buf), &info) != V91_INFO_SYMBOLS) {
        fprintf(stderr, "V.91 INFO encode failed before Eu\n");
        return false;
    }
    expected_eu_symbol = v91_ucode_to_codeword(law, 66, tx.diff_sign != 0);
    if (v91_tx_eu_codewords(&tx, eu, (int) sizeof(eu)) != V91_EU_SYMBOLS) {
        fprintf(stderr, "V.91 Eu encode length mismatch\n");
        return false;
    }
    for (i = 0; i < V91_EU_SYMBOLS; i++) {
        if (eu[i] != expected_eu_symbol) {
            fprintf(stderr, "V.91 Eu symbol mismatch at %d: %02X != %02X\n",
                    i, eu[i], expected_eu_symbol);
            return false;
        }
    }
    if (!tx.frame_aligned || tx.retrain_requested || tx.next_frame_interval != 0) {
        fprintf(stderr, "V.91 Eu did not establish frame alignment correctly\n");
        return false;
    }
    if (!tx.circuit_107_on) {
        fprintf(stderr, "V.91 Eu did not raise circuit 107\n");
        return false;
    }

    if (v91_tx_default_dil_codewords(&tx, dil, (int) sizeof(dil)) != V91_DEFAULT_DIL_SYMBOLS) {
        fprintf(stderr, "V.91 default DIL encode failed after Eu\n");
        return false;
    }
    if (!tx.frame_aligned || tx.next_frame_interval != 0) {
        fprintf(stderr, "V.91 frame alignment did not persist across DIL\n");
        return false;
    }

    v91_note_frame_sync_loss(&tx);
    if (tx.frame_aligned || !tx.retrain_requested || tx.next_frame_interval != -1) {
        fprintf(stderr, "V.91 frame sync loss did not request retrain\n");
        return false;
    }

    vpcm_log("PASS: V.91 Eu and frame alignment (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v91_em_and_startup_sequence(v91_law_t law)
{
    v91_state_t tx;
    v91_info_frame_t local_info;
    v91_info_frame_t peer_info;
    v91_dil_desc_t dil;
    uint8_t em[V91_EM_SYMBOLS];
    uint8_t seq[V91_EM_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
    v91_align_signal_t align_signal;
    uint32_t expected_scramble_reg;
    int expected_sign;
    int i;
    int seq_len;

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    vpcm_log("Test: V.91 Em and startup DIL sequence (%s)", vpcm_law_to_str(law));

    memset(&local_info, 0, sizeof(local_info));
    local_info.request_default_dil = false;
    local_info.tx_uses_alaw = (law == V91_LAW_ALAW);
    local_info.power_measured_after_digital_impairments = true;
    memset(&peer_info, 0, sizeof(peer_info));
    peer_info.request_default_dil = false;
    peer_info.tx_uses_alaw = (law == V91_LAW_ALAW);
    peer_info.power_measured_after_digital_impairments = true;

    tx.last_tx_info = local_info;
    tx.last_tx_info_valid = true;
    tx.last_rx_info = peer_info;
    tx.last_rx_info_valid = true;
    tx.scramble_reg = 0x0055AA55U;
    tx.diff_sign = 1;

    expected_scramble_reg = tx.scramble_reg;
    expected_sign = tx.diff_sign;
    if (v91_tx_em_codewords(&tx, em, (int) sizeof(em)) != V91_EM_SYMBOLS) {
        fprintf(stderr, "V.91 Em encode length mismatch\n");
        return false;
    }
    for (i = 0; i < V91_EM_SYMBOLS; i++) {
        expected_sign ^= vpcm_v91_gpc_scramble_bit(&expected_scramble_reg, 0);
        if (em[i] != v91_ucode_to_codeword(law, 66, expected_sign != 0)) {
            fprintf(stderr, "V.91 Em symbol mismatch at %d\n", i);
            return false;
        }
    }
    if (tx.scramble_reg != expected_scramble_reg || tx.diff_sign != expected_sign) {
        fprintf(stderr, "V.91 Em did not preserve scrambler/differential state\n");
        return false;
    }
    if (!tx.frame_aligned || !tx.circuit_107_on || tx.next_frame_interval != 0) {
        fprintf(stderr, "V.91 Em did not establish frame alignment correctly\n");
        return false;
    }

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    tx.last_tx_info = local_info;
    tx.last_tx_info_valid = true;
    tx.last_rx_info = peer_info;
    tx.last_rx_info_valid = true;
    tx.scramble_reg = 0x00123456U;
    tx.diff_sign = 1;
    v91_default_dil_init(&dil);
    seq_len = v91_tx_startup_dil_sequence_codewords(&tx,
                                                    seq,
                                                    (int) sizeof(seq),
                                                    &dil,
                                                    &align_signal);
    if (seq_len != V91_EM_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS) {
        fprintf(stderr, "V.91 startup Em+DIL sequence length mismatch: %d\n", seq_len);
        return false;
    }
    if (align_signal != V91_ALIGN_EM) {
        fprintf(stderr, "V.91 startup helper chose Eu instead of Em\n");
        return false;
    }
    if (!tx.frame_aligned || !tx.circuit_107_on || tx.next_frame_interval != 0) {
        fprintf(stderr, "V.91 startup Em+DIL sequence did not keep alignment\n");
        return false;
    }

    vpcm_log("PASS: V.91 Em and startup DIL sequence (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v91_phil_and_scr_sequences(v91_law_t law)
{
    v91_state_t tx;
    uint8_t phil[V91_INFO_SYMBOLS];
    uint8_t scr[18];
    uint8_t em[V91_EM_SYMBOLS];
    uint32_t expected_scramble_reg;
    int expected_sign;

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    vpcm_log("Test: V.91 PHIL/SCR primitives (%s)", vpcm_law_to_str(law));

    if (v91_tx_phil_codewords(&tx, phil, (int) sizeof(phil), V91_INFO_SYMBOLS, false) != V91_INFO_SYMBOLS) {
        fprintf(stderr, "V.91 PHIL encode length mismatch\n");
        return false;
    }
    if (!vpcm_expect_scrambled_ones_sequence(law,
                                             phil,
                                             V91_INFO_SYMBOLS,
                                             0,
                                             0,
                                             &expected_scramble_reg,
                                             &expected_sign)) {
        fprintf(stderr, "V.91 PHIL sequence mismatch\n");
        return false;
    }
    if (tx.scramble_reg != expected_scramble_reg || tx.diff_sign != expected_sign) {
        fprintf(stderr, "V.91 PHIL coder state mismatch\n");
        return false;
    }
    if (tx.frame_aligned || tx.circuit_107_on) {
        fprintf(stderr, "V.91 PHIL should not establish frame alignment\n");
        return false;
    }

    if (v91_tx_em_codewords(&tx, em, (int) sizeof(em)) != V91_EM_SYMBOLS) {
        fprintf(stderr, "V.91 Em-after-PHIL encode length mismatch\n");
        return false;
    }
    if (!tx.frame_aligned || !tx.circuit_107_on || tx.next_frame_interval != 0) {
        fprintf(stderr, "V.91 Em after PHIL did not establish frame alignment\n");
        return false;
    }

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    if (v91_tx_scr_codewords(&tx, scr, (int) sizeof(scr), 18) != 18) {
        fprintf(stderr, "V.91 SCR encode length mismatch\n");
        return false;
    }
    if (!vpcm_expect_scrambled_ones_sequence(law,
                                             scr,
                                             18,
                                             0,
                                             0,
                                             &expected_scramble_reg,
                                             &expected_sign)) {
        fprintf(stderr, "V.91 SCR sequence mismatch\n");
        return false;
    }
    if (tx.scramble_reg != expected_scramble_reg || tx.diff_sign != expected_sign) {
        fprintf(stderr, "V.91 SCR coder state mismatch\n");
        return false;
    }
    if (v91_tx_scr_codewords(&tx, scr, (int) sizeof(scr), 10) != 0) {
        fprintf(stderr, "V.91 SCR accepted a non-multiple-of-6 length\n");
        return false;
    }

    vpcm_log("PASS: V.91 PHIL/SCR primitives (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v91_j_phil_recovery_sequences(v91_law_t law)
{
    v91_state_t tx;
    v91_state_t rx;
    v91_info_frame_t info;
    v91_info_frame_t info_rx;
    v91_dil_desc_t dil;
    v91_dil_desc_t dil_rx;
    vpcm_cp_frame_t cp;
    uint8_t info_cw[V91_INFO_SYMBOLS];
    uint8_t j_cw[V91_J_MAX_BITS];
    uint8_t phil_cw[18];
    uint8_t em_cw[V91_EM_SYMBOLS];
    int j_len;

    vpcm_log("Test: V.91 J/PHIL/recovery (%s)", vpcm_law_to_str(law));
    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    v91_init(&rx, law, V91_MODE_TRANSPARENT);
    memset(&info, 0, sizeof(info));
    info.request_default_dil = false;
    info.tx_uses_alaw = (law == V91_LAW_ALAW);
    v91_default_dil_init(&dil);

    if (v91_tx_info_codewords(&tx, info_cw, sizeof(info_cw), &info) != V91_INFO_SYMBOLS
        || !v91_rx_info_codewords(&rx, info_cw, sizeof(info_cw), &info_rx)) {
        fprintf(stderr, "V.91 J test INFO setup failed\n");
        return false;
    }
    j_len = v91_tx_j_codewords(&tx, j_cw, sizeof(j_cw), &dil);
    if (j_len != v91_j_descriptor_bit_len(&dil) || j_len <= 0) {
        fprintf(stderr, "V.91 J descriptor encode failed (len=%d)\n", j_len);
        return false;
    }
    {
        /* V.91 7.9, Table 12/V.90: the live receiver must find J's
         * boundary incrementally, without consuming PHIL or Em. Keep the
         * final INFO differential state and reset only GPC at J onset. */
        v91_state_t streaming = rx;
        uint8_t bits[V91_J_MAX_BITS];

        streaming.rx_scramble_reg = 0;
        for (int i = 0; i < j_len; i++) {
            bits[i] = (uint8_t)v91_rx_diff_scrambled_bit(&streaming, j_cw[i]);
            if (v91_j_length_from_prefix(bits, i + 1) != (i < 50 ? 0 : j_len)) {
                fprintf(stderr, "V.91 streaming J length mismatch at bit %d\n", i);
                return false;
            }
        }
        bits[0] = 0;
        if (v91_j_length_from_prefix(bits, 1) != -1) {
            fprintf(stderr, "V.91 J prefix accepted invalid synchronization\n");
            return false;
        }
        /* Exercise Table 12's 16-bit pattern blocks, paired training
         * Ucodes, and Figure 3/V.91's zero-length DIL request. */
        static const uint8_t shapes[][3] = {
            {0, 1, 1}, {1, 16, 17}, {2, 17, 16}, {255, 128, 128}
        };
        for (unsigned k = 0; k < sizeof(shapes) / sizeof(shapes[0]); k++) {
            v91_dil_desc_t varied = dil;
            v91_state_t encoder;
            uint8_t codewords[V91_J_MAX_BITS];

            varied.n = shapes[k][0];
            varied.lsp = shapes[k][1];
            varied.ltp = shapes[k][2];
            v91_init(&encoder, law, V91_MODE_TRANSPARENT);
            v91_init(&streaming, law, V91_MODE_TRANSPARENT);
            int count = v91_tx_j_codewords(&encoder, codewords, sizeof(codewords), &varied);
            if (count <= 0)
                return false;
            for (int i = 0; i < 51; i++)
                bits[i] = (uint8_t)v91_rx_diff_scrambled_bit(&streaming, codewords[i]);
            if (v91_j_length_from_prefix(bits, 50) != 0
                || v91_j_length_from_prefix(bits, 51) != count) {
                fprintf(stderr, "V.91 J prefix length mismatch for shape %u\n", k);
                return false;
            }
        }
    }
    if (!v91_rx_j_codewords(&rx, j_cw, j_len, &dil_rx)) {
        fprintf(stderr, "V.91 J descriptor decode failed (len=%d)\n", j_len);
        return false;
    }
    if (memcmp(&dil, &dil_rx, sizeof(dil)) != 0) {
        fprintf(stderr, "V.91 J descriptor mismatch (len=%d, N=%u/%u LSP=%u/%u LTP=%u/%u)\n",
                j_len, dil.n, dil_rx.n, dil.lsp, dil_rx.lsp, dil.ltp, dil_rx.ltp);
        return false;
    }
    if (v91_tx_phil_codewords(&tx, phil_cw, sizeof(phil_cw), sizeof(phil_cw), true)
            != (int) sizeof(phil_cw)
        || !v91_rx_phil_codewords(&rx, phil_cw, sizeof(phil_cw), true)) {
        fprintf(stderr, "V.91 J-to-PHIL coder continuation failed\n");
        return false;
    }
    if (v91_tx_em_codewords(&tx, em_cw, sizeof(em_cw)) != V91_EM_SYMBOLS
        || !v91_rx_em_codewords(&rx, em_cw, sizeof(em_cw))
        || !tx.frame_aligned || !rx.frame_aligned
        || tx.next_frame_interval != 0 || rx.next_frame_interval != 0) {
        fprintf(stderr, "V.91 J/PHIL-to-Em alignment failed\n");
        return false;
    }

    vpcm_cp_init_robbed_bit_safe_profile(&cp, vpcm_cp_recommended_robbed_bit_drn(), false);
    cp.acknowledge = true;
    if (!v91_activate_data_mode(&rx, &cp)) {
        fprintf(stderr, "V.91 recovery test data activation failed\n");
        return false;
    }
    v91_note_frame_sync_loss(&rx);
    if (!rx.rx_data_clamped || !rx.retrain_timer_active || !rx.retrain_requested
        || rx.data_mode_active || rx.connection_terminated
        || !v91_note_frame_sync_reacquired(&rx) || !rx.data_mode_active) {
        fprintf(stderr, "V.91 frame-sync reacquisition state transition failed\n");
        return false;
    }
    v91_request_retrain(&rx);
    if (!rx.retrain_requested || !rx.retrain_timer_active || rx.circuit_106_on
        || !rx.circuit_107_on || !rx.circuit_109_on) {
        fprintf(stderr, "V.91 retrain initiation state transition failed\n");
        return false;
    }
    v91_note_retrain_complete(&rx);
    if (rx.retrain_requested || rx.retrain_timer_active || !rx.rx_data_clamped) {
        fprintf(stderr, "V.91 retrain completion state transition failed\n");
        return false;
    }
    v91_request_cleardown(&rx);
    if (!rx.cleardown_requested || !rx.connection_terminated
        || rx.circuit_106_on || rx.circuit_107_on || rx.circuit_109_on) {
        fprintf(stderr, "V.91 cleardown state transition failed\n");
        return false;
    }

    vpcm_log("PASS: V.91 J/PHIL/recovery (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v91_eu_startup_sequence(v91_law_t law)
{
    v91_state_t tx;
    v91_info_frame_t local_info;
    v91_info_frame_t peer_info;
    uint8_t seq[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
    v91_align_signal_t align_signal;
    int seq_len;

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    vpcm_log("Test: V.91 Eu startup DIL sequence (%s)", vpcm_law_to_str(law));

    memset(&local_info, 0, sizeof(local_info));
    local_info.request_default_dil = true;
    local_info.tx_uses_alaw = (law == V91_LAW_ALAW);
    local_info.power_measured_after_digital_impairments = true;
    local_info.request_transparent_mode = true;
    local_info.cleardown_if_transparent_denied = true;
    peer_info = local_info;

    tx.last_tx_info = local_info;
    tx.last_tx_info_valid = true;
    tx.last_rx_info = peer_info;
    tx.last_rx_info_valid = true;

    seq_len = v91_tx_startup_dil_sequence_codewords(&tx,
                                                    seq,
                                                    (int) sizeof(seq),
                                                    NULL,
                                                    &align_signal);
    if (seq_len != V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS) {
        fprintf(stderr, "V.91 startup Eu+DIL sequence length mismatch: %d\n", seq_len);
        return false;
    }
    if (align_signal != V91_ALIGN_EU) {
        fprintf(stderr, "V.91 startup helper chose Em instead of Eu\n");
        return false;
    }
    if (!tx.frame_aligned || !tx.circuit_107_on || tx.next_frame_interval != 0) {
        fprintf(stderr, "V.91 startup Eu+DIL sequence did not keep alignment\n");
        return false;
    }

    vpcm_log("PASS: V.91 Eu startup DIL sequence (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v91_bilateral_info_tracking(v91_law_t law_a, v91_law_t law_b)
{
    v91_state_t side_a;
    v91_state_t side_b;
    v91_info_frame_t info_a;
    v91_info_frame_t info_b;

    v91_init(&side_a, law_a, V91_MODE_TRANSPARENT);
    v91_init(&side_b, law_b, V91_MODE_TRANSPARENT);
    vpcm_log("Test: V.91 bilateral INFO tracking (%s -> %s)",
             vpcm_law_to_str(law_a), vpcm_law_to_str(law_b));

    memset(&info_a, 0, sizeof(info_a));
    info_a.reserved_12_25 = 0x0155;
    info_a.request_default_dil = true;
    info_a.request_control_channel = false;
    info_a.acknowledge_info_frame = false;
    info_a.reserved_29_32 = 0x3;
    info_a.max_tx_power = 7;
    info_a.power_measured_after_digital_impairments = true;
    info_a.tx_uses_alaw = (law_a == V91_LAW_ALAW);
    info_a.request_transparent_mode = true;
    info_a.cleardown_if_transparent_denied = true;

    memset(&info_b, 0, sizeof(info_b));
    info_b.reserved_12_25 = 0x02aa;
    info_b.request_default_dil = false;
    info_b.request_control_channel = true;
    info_b.acknowledge_info_frame = true;
    info_b.reserved_29_32 = 0xc;
    info_b.max_tx_power = 21;
    info_b.power_measured_after_digital_impairments = false;
    info_b.tx_uses_alaw = (law_b == V91_LAW_ALAW);
    info_b.request_transparent_mode = false;
    info_b.cleardown_if_transparent_denied = false;

    if (!run_v91_info_roundtrip_case(&side_a, &side_b, "A -> B INFO", &info_a, false))
        return false;
    if (!run_v91_info_roundtrip_case(&side_b, &side_a, "B -> A INFO", &info_b, true))
        return false;

    if (!side_a.last_tx_info_valid
        || !side_a.last_rx_info_valid
        || !vpcm_info_frames_equal(&info_a, &side_a.last_tx_info)
        || !vpcm_info_frames_equal(&info_b, &side_a.last_rx_info)) {
        fprintf(stderr, "V.91 bilateral tracking mismatch on side A\n");
        return false;
    }
    if (!side_b.last_tx_info_valid
        || !side_b.last_rx_info_valid
        || !vpcm_info_frames_equal(&info_b, &side_b.last_tx_info)
        || !vpcm_info_frames_equal(&info_a, &side_b.last_rx_info)) {
        fprintf(stderr, "V.91 bilateral tracking mismatch on side B\n");
        return false;
    }

    vpcm_log("PASS: V.91 bilateral INFO tracking (%s -> %s)",
             vpcm_law_to_str(law_a), vpcm_law_to_str(law_b));
    return true;
}

static void vpcm_log_cp_compare_row(const char *field, const char *tx, const char *rx)
{
    vpcm_log("| %-10s | %-18s | %-18s |", field, tx, rx);
}

static void vpcm_log_cp_diag_compare(const vpcm_cp_diag_t *tx, const vpcm_cp_diag_t *rx)
{
    char tx_buf[64];
    char rx_buf[64];
    int i;

    vpcm_log("+------------+--------------------+--------------------+");
    vpcm_log("| Field      | TX                 | RX                 |");
    vpcm_log("+------------+--------------------+--------------------+");
    snprintf(tx_buf, sizeof(tx_buf), "%s", tx->frame_sync_ok ? "correct" : "incorrect");
    snprintf(rx_buf, sizeof(rx_buf), "%s", rx->frame_sync_ok ? "correct" : "incorrect");
    vpcm_log_cp_compare_row("FS", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "%s", tx->start_bits_ok ? "correct" : "incorrect");
    snprintf(rx_buf, sizeof(rx_buf), "%s", rx->start_bits_ok ? "correct" : "incorrect");
    vpcm_log_cp_compare_row("Starts", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "%s", tx->frame.transparent_mode_granted ? "granted" : "not granted");
    snprintf(rx_buf, sizeof(rx_buf), "%s", rx->frame.transparent_mode_granted ? "granted" : "not granted");
    vpcm_log_cp_compare_row("Mode", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "%s", tx->frame.v90_compatibility ? "compatible" : "non-v90");
    snprintf(rx_buf, sizeof(rx_buf), "%s", rx->frame.v90_compatibility ? "compatible" : "non-v90");
    vpcm_log_cp_compare_row("Compat", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "%u", tx->frame.drn);
    snprintf(rx_buf, sizeof(rx_buf), "%u", rx->frame.drn);
    vpcm_log_cp_compare_row("DRN", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "%s", tx->frame.acknowledge ? "yes" : "no");
    snprintf(rx_buf, sizeof(rx_buf), "%s", rx->frame.acknowledge ? "yes" : "no");
    vpcm_log_cp_compare_row("ACK", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "%u", tx->frame.constellation_count);
    snprintf(rx_buf, sizeof(rx_buf), "%u", rx->frame.constellation_count);
    vpcm_log_cp_compare_row("Consts", tx_buf, rx_buf);
    for (i = 0; i < VPCM_CP_FRAME_INTERVALS; i++) {
        snprintf(tx_buf, sizeof(tx_buf), "%u", tx->frame.dfi[i]);
        snprintf(rx_buf, sizeof(rx_buf), "%u", rx->frame.dfi[i]);
        if (i == 0)
            vpcm_log_cp_compare_row("DFI0", tx_buf, rx_buf);
        else if (i == 1)
            vpcm_log_cp_compare_row("DFI1", tx_buf, rx_buf);
        else if (i == 2)
            vpcm_log_cp_compare_row("DFI2", tx_buf, rx_buf);
        else if (i == 3)
            vpcm_log_cp_compare_row("DFI3", tx_buf, rx_buf);
        else if (i == 4)
            vpcm_log_cp_compare_row("DFI4", tx_buf, rx_buf);
        else
            vpcm_log_cp_compare_row("DFI5", tx_buf, rx_buf);
    }
    for (i = 0; i < tx->frame.constellation_count && i < VPCM_CP_MAX_CONSTELLATIONS; i++) {
        snprintf(tx_buf, sizeof(tx_buf), "%d set", vpcm_cp_mask_population(tx->frame.masks[i]));
        snprintf(rx_buf, sizeof(rx_buf), "%d set", vpcm_cp_mask_population(rx->frame.masks[i]));
        if (i == 0)
            vpcm_log_cp_compare_row("Mask0", tx_buf, rx_buf);
        else if (i == 1)
            vpcm_log_cp_compare_row("Mask1", tx_buf, rx_buf);
        else if (i == 2)
            vpcm_log_cp_compare_row("Mask2", tx_buf, rx_buf);
        else if (i == 3)
            vpcm_log_cp_compare_row("Mask3", tx_buf, rx_buf);
        else if (i == 4)
            vpcm_log_cp_compare_row("Mask4", tx_buf, rx_buf);
        else
            vpcm_log_cp_compare_row("Mask5", tx_buf, rx_buf);
    }
    snprintf(tx_buf, sizeof(tx_buf), "0x%04x", tx->crc_field);
    snprintf(rx_buf, sizeof(rx_buf), "0x%04x", rx->crc_field);
    vpcm_log_cp_compare_row("CRC", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "0x%04x", tx->crc_remainder);
    snprintf(rx_buf, sizeof(rx_buf), "0x%04x", rx->crc_remainder);
    vpcm_log_cp_compare_row("CRC rem", tx_buf, rx_buf);
    snprintf(tx_buf, sizeof(tx_buf), "%s", tx->valid ? "correct" : "incorrect");
    snprintf(rx_buf, sizeof(rx_buf), "%s", rx->valid ? "correct" : "incorrect");
    vpcm_log_cp_compare_row("CP", tx_buf, rx_buf);
    vpcm_log("+------------+--------------------+--------------------+");
}

static void vpcm_maybe_log_info_session_diag(v91_state_t *tx_state,
                                             const v91_info_frame_t *tx_info,
                                             const uint8_t *rx_codewords,
                                             int rx_len,
                                             const char *label)
{
    v91_info_diag_t tx_diag;
    v91_info_diag_t rx_diag;

    if (!g_vpcm_session_diag)
        return;
    if (!v91_info_build_diag(tx_state, tx_info, &tx_diag))
        return;
    if (!v91_info_decode_diag(tx_state, rx_codewords, rx_len, &rx_diag))
        return;
    vpcm_log("%s INFO", label);
    vpcm_log_info_diag_compare(&tx_diag, &rx_diag);
}

static void vpcm_maybe_log_cp_session_diag(const vpcm_cp_frame_t *tx_cp,
                                           const uint8_t *bits,
                                           int nbits,
                                           const char *label)
{
    vpcm_cp_diag_t tx_diag;
    vpcm_cp_diag_t rx_diag;

    if (!g_vpcm_session_diag)
        return;
    if (!vpcm_cp_build_diag(tx_cp, &tx_diag))
        return;
    if (!vpcm_cp_decode_diag(bits, nbits, &rx_diag))
        return;
    vpcm_log("%s CP", label);
    vpcm_log_cp_diag_compare(&tx_diag, &rx_diag);
}

static void vpcm_log_session_sequence_header(const char *side1_label,
                                             const char *side2_label)
{
    if (!g_vpcm_session_diag)
        return;
    vpcm_log("Sequence: %s <-> %s", side1_label, side2_label);
    vpcm_log("+----------------------+----------------------+----------------------+----------------------+");
    vpcm_log("| %-20s | %-20s | %-20s | %-20s |",
             "Side 1 TX",
             "Side 1 RX",
             "Side 2 RX",
             "Side 2 TX");
    vpcm_log("+----------------------+----------------------+----------------------+----------------------+");
}

static void vpcm_log_session_sequence_row(const char *side1_tx,
                                          const char *side1_rx,
                                          const char *side2_rx,
                                          const char *side2_tx)
{
    if (!g_vpcm_session_diag)
        return;
    vpcm_log("| %-20.20s | %-20.20s | %-20.20s | %-20.20s |",
             side1_tx,
             side1_rx,
             side2_rx,
             side2_tx);
}

static void vpcm_log_session_sequence_footer(void)
{
    if (!g_vpcm_session_diag)
        return;
    vpcm_log("+----------------------+----------------------+----------------------+----------------------+");
}

static void vpcm_format_rate(char *buf, size_t len, uint8_t drn)
{
    double bps;

    bps = vpcm_cp_drn_to_bps(drn);
    if (drn == 0)
        snprintf(buf, len, "cleardown");
    else if (((int) (bps + 0.5)) == (int) bps)
        snprintf(buf, len, "%.0f bps", bps);
    else
        snprintf(buf, len, "%.2f bps", bps);
}

static void vpcm_init_robbed_bit_dil_profile(v91_dil_desc_t *desc)
{
    int i;

    v91_default_dil_init(desc);
    desc->ltp = 6;
    for (i = 0; i < desc->ltp; i++)
        desc->tp[i] = 1;
}

static void vpcm_log_dil_analysis(const char *label, const v91_dil_analysis_t *analysis)
{
    char down_rate_buf[64];
    char up_rate_buf[64];

    if (!analysis)
        return;

    vpcm_format_rate(down_rate_buf, sizeof(down_rate_buf), analysis->recommended_downstream_drn);
    vpcm_format_rate(up_rate_buf, sizeof(up_rate_buf), analysis->recommended_upstream_drn);
    vpcm_log("%s DIL analysis: N=%u LSP=%u LTP=%u unique=%u refs=%u score=%u requested downstream=%s upstream=%s%s",
             label,
             analysis->n,
             analysis->lsp,
             analysis->ltp,
             analysis->unique_train_u,
             analysis->non_default_refs,
             analysis->impairment_score,
             down_rate_buf,
             up_rate_buf,
             analysis->robbed_bit_limited ? ", robbed-bit-limited"
             : (analysis->echo_limited ? ", echo-limited" : ""));
}

static bool test_v91_cp_exchange(v91_law_t law)
{
    v91_state_t tx;
    v91_state_t rx;
    vpcm_cp_frame_t cp_tx;
    vpcm_cp_frame_t cp_rx;
    vpcm_cp_diag_t tx_diag;
    vpcm_cp_diag_t rx_diag;
    uint8_t codewords[VPCM_CP_MAX_BITS];
    uint8_t bits[VPCM_CP_MAX_BITS];
    int nbits;

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    v91_init(&rx, law, V91_MODE_TRANSPARENT);
    vpcm_cp_init(&cp_tx);
    cp_tx.transparent_mode_granted = true;
    cp_tx.v90_compatibility = true;
    cp_tx.drn = 9;
    cp_tx.acknowledge = true;
    cp_tx.constellation_count = 3;
    cp_tx.dfi[0] = 0;
    cp_tx.dfi[1] = 1;
    cp_tx.dfi[2] = 2;
    cp_tx.dfi[3] = 0;
    cp_tx.dfi[4] = 1;
    cp_tx.dfi[5] = 2;
    vpcm_cp_mask_set(cp_tx.masks[0], 0, true);
    vpcm_cp_mask_set(cp_tx.masks[0], 1, true);
    vpcm_cp_mask_set(cp_tx.masks[0], 15, true);
    vpcm_cp_mask_set(cp_tx.masks[1], 16, true);
    vpcm_cp_mask_set(cp_tx.masks[1], 31, true);
    vpcm_cp_mask_set(cp_tx.masks[1], 64, true);
    vpcm_cp_mask_set(cp_tx.masks[2], 32, true);
    vpcm_cp_mask_set(cp_tx.masks[2], 48, true);
    vpcm_cp_mask_set(cp_tx.masks[2], 127, true);

    vpcm_log("Test: V.91 CP exchange over raw-G.711 (%s)", vpcm_law_to_str(law));
    if (!vpcm_cp_build_diag(&cp_tx, &tx_diag)) {
        fprintf(stderr, "V.91 CP TX diag build failed\n");
        return false;
    }
    nbits = vpcm_cp_v91_bit_length(&cp_tx);
    if (v91_tx_cp_codewords(&tx, codewords, (int) sizeof(codewords), &cp_tx, false) != nbits) {
        fprintf(stderr, "V.91 CP encode length mismatch\n");
        return false;
    }
    if (!tx.last_tx_cp_valid || !vpcm_cp_frames_equal(&cp_tx, &tx.last_tx_cp)) {
        fprintf(stderr, "V.91 CP TX tracking mismatch\n");
        return false;
    }
    if (!v91_rx_cp_codewords(&rx, codewords, nbits, &cp_rx, false)) {
        fprintf(stderr, "V.91 CP RX decode failed\n");
        return false;
    }
    if (!vpcm_v91_decode_scrambled_codewords_to_bits(codewords, nbits, bits)
        || !vpcm_cp_decode_diag(bits, nbits, &rx_diag)) {
        fprintf(stderr, "V.91 CP RX diag decode failed\n");
        return false;
    }
    vpcm_log_cp_diag_compare(&tx_diag, &rx_diag);
    if (!rx.last_rx_cp_valid || !vpcm_cp_frames_equal(&cp_tx, &rx.last_rx_cp) || !vpcm_cp_frames_equal(&cp_tx, &cp_rx)) {
        fprintf(stderr, "V.91 CP RX tracking mismatch\n");
        return false;
    }

    vpcm_log("PASS: V.91 CP exchange over raw-G.711 (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v91_startup_to_b1_multirate(v91_law_t law)
{
    static const uint8_t drn_cases[] = {1, 4, 9, 16, 24, 28};
    v91_state_t caller;
    v91_state_t answerer;
    v91_info_frame_t caller_info;
    v91_info_frame_t answerer_info;
    v91_info_frame_t rx_info;
    v91_dil_desc_t default_dil;
    uint8_t info_buf[V91_INFO_SYMBOLS];
    uint8_t startup_buf[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
    uint8_t ez_buf[V91_EZ_SYMBOLS];
    uint8_t scr_buf[18];
    uint8_t cp_buf[VPCM_CP_MAX_BITS];
    uint8_t es_buf[V91_ES_SYMBOLS];
    uint8_t b1_buf[V91_B1_SYMBOLS];
    uint8_t first_b1[V91_B1_SYMBOLS];
    vpcm_cp_frame_t cp_offer;
    vpcm_cp_frame_t cp_ack;
    vpcm_cp_frame_t cp_rx;
    char rate_buf[64];
    bool first_b1_valid;
    bool saw_rate_sensitive_b1;
    int i;
    int startup_len;
    int cp_len;

    vpcm_log("Test: V.91 startup to Es/B1 multirate (%s)", vpcm_law_to_str(law));
    v91_default_dil_init(&default_dil);
    first_b1_valid = false;
    saw_rate_sensitive_b1 = false;

    for (i = 0; i < (int) (sizeof(drn_cases)/sizeof(drn_cases[0])); i++) {
        uint8_t drn;

        drn = drn_cases[i];
        v91_init(&caller, law, V91_MODE_TRANSPARENT);
        v91_init(&answerer, law, V91_MODE_TRANSPARENT);

        memset(&caller_info, 0, sizeof(caller_info));
        caller_info.request_default_dil = true;
        caller_info.tx_uses_alaw = (law == V91_LAW_ALAW);
        caller_info.power_measured_after_digital_impairments = true;
        memset(&answerer_info, 0, sizeof(answerer_info));
        answerer_info.request_default_dil = true;
        answerer_info.tx_uses_alaw = (law == V91_LAW_ALAW);
        answerer_info.power_measured_after_digital_impairments = true;

        if (v91_tx_phase1_silence_codewords(&caller, startup_buf, (int) sizeof(startup_buf)) != V91_PHASE1_SILENCE_SYMBOLS
            || v91_tx_phase1_silence_codewords(&answerer, startup_buf, (int) sizeof(startup_buf)) != V91_PHASE1_SILENCE_SYMBOLS) {
            fprintf(stderr, "V.91 phase1 silence failed\n");
            return false;
        }
        if (v91_tx_ez_codewords(&caller, ez_buf, (int) sizeof(ez_buf)) != V91_EZ_SYMBOLS
            || v91_tx_ez_codewords(&answerer, ez_buf, (int) sizeof(ez_buf)) != V91_EZ_SYMBOLS) {
            fprintf(stderr, "V.91 Ez failed\n");
            return false;
        }

        if (v91_tx_info_codewords(&caller, info_buf, (int) sizeof(info_buf), &caller_info) != V91_INFO_SYMBOLS
            || !v91_rx_info_codewords(&answerer, info_buf, V91_INFO_SYMBOLS, &rx_info)) {
            fprintf(stderr, "V.91 INFO caller->answerer failed\n");
            return false;
        }
        if (v91_tx_info_codewords(&answerer, info_buf, (int) sizeof(info_buf), &answerer_info) != V91_INFO_SYMBOLS
            || !v91_rx_info_codewords(&caller, info_buf, V91_INFO_SYMBOLS, &rx_info)) {
            fprintf(stderr, "V.91 INFO answerer->caller failed\n");
            return false;
        }

        startup_len = v91_tx_startup_dil_sequence_codewords(&caller,
                                                            startup_buf,
                                                            (int) sizeof(startup_buf),
                                                            &default_dil,
                                                            NULL);
        if (startup_len <= 0) {
            fprintf(stderr, "V.91 caller startup DIL sequence failed\n");
            return false;
        }
        startup_len = v91_tx_startup_dil_sequence_codewords(&answerer,
                                                            startup_buf,
                                                            (int) sizeof(startup_buf),
                                                            &default_dil,
                                                            NULL);
        if (startup_len <= 0) {
            fprintf(stderr, "V.91 answerer startup DIL sequence failed\n");
            return false;
        }

        if (v91_tx_scr_codewords(&caller, scr_buf, (int) sizeof(scr_buf), 18) != 18
            || !v91_rx_scr_codewords(&answerer, scr_buf, 18, false)) {
            fprintf(stderr, "V.91 caller SCR failed\n");
            return false;
        }
        if (v91_tx_scr_codewords(&answerer, scr_buf, (int) sizeof(scr_buf), 18) != 18
            || !v91_rx_scr_codewords(&caller, scr_buf, 18, false)) {
            fprintf(stderr, "V.91 answerer SCR failed\n");
            return false;
        }

        vpcm_cp_init(&cp_offer);
        cp_offer.transparent_mode_granted = false;
        cp_offer.v90_compatibility = true;
        cp_offer.drn = drn;
        cp_offer.acknowledge = false;
        cp_offer.constellation_count = 2;
        cp_offer.dfi[0] = 0;
        cp_offer.dfi[1] = 1;
        cp_offer.dfi[2] = 0;
        cp_offer.dfi[3] = 1;
        cp_offer.dfi[4] = 0;
        cp_offer.dfi[5] = 1;
        /* V.90 5.4.3 needs 2^K <= product of the six constellation sizes, so
           size both constellations for this rate (K = drn + 14). */
        {
            int m = 2;
            int u;

            while (m < 128 && (double) m * (double) m * (double) m * (double) m
                              * (double) m * (double) m < (double) (1ULL << (drn + 14)))
                m++;
            for (u = 0; u < m; u++) {
                vpcm_cp_mask_set(cp_offer.masks[0], u, true);
                vpcm_cp_mask_set(cp_offer.masks[1], 127 - u, true);
            }
        }

        cp_len = v91_tx_cp_codewords(&caller, cp_buf, (int) sizeof(cp_buf), &cp_offer, true);
        if (cp_len <= 0 || !v91_rx_cp_codewords(&answerer, cp_buf, cp_len, &cp_rx, true) || !vpcm_cp_frames_equal(&cp_offer, &cp_rx)) {
            fprintf(stderr, "V.91 CP offer failed for drn=%u\n", drn);
            return false;
        }

        cp_ack = cp_offer;
        cp_ack.acknowledge = true;
        cp_len = v91_tx_cp_codewords(&answerer, cp_buf, (int) sizeof(cp_buf), &cp_ack, true);
        if (cp_len <= 0 || !v91_rx_cp_codewords(&caller, cp_buf, cp_len, &cp_rx, true) || !vpcm_cp_frames_equal(&cp_ack, &cp_rx)) {
            fprintf(stderr, "V.91 CP acknowledge failed for drn=%u\n", drn);
            return false;
        }

        if (v91_tx_es_codewords(&caller, es_buf, (int) sizeof(es_buf)) != V91_ES_SYMBOLS
            || !v91_rx_es_codewords(&answerer, es_buf, V91_ES_SYMBOLS, true)) {
            fprintf(stderr, "V.91 Es caller->answerer failed for drn=%u\n", drn);
            return false;
        }
        if (v91_tx_b1_codewords(&caller, b1_buf, (int) sizeof(b1_buf), &cp_ack) != V91_B1_SYMBOLS
            || !v91_rx_b1_codewords(&answerer, b1_buf, V91_B1_SYMBOLS, &cp_ack)) {
            fprintf(stderr, "V.91 B1 caller->answerer failed for drn=%u\n", drn);
            return false;
        }

        if (!first_b1_valid) {
            memcpy(first_b1, b1_buf, sizeof(first_b1));
            first_b1_valid = true;
        } else if (memcmp(first_b1, b1_buf, sizeof(first_b1)) != 0) {
            saw_rate_sensitive_b1 = true;
        }

        if (v91_tx_es_codewords(&answerer, es_buf, (int) sizeof(es_buf)) != V91_ES_SYMBOLS
            || !v91_rx_es_codewords(&caller, es_buf, V91_ES_SYMBOLS, true)) {
            fprintf(stderr, "V.91 Es answerer->caller failed for drn=%u\n", drn);
            return false;
        }
        {
            v91_state_t reset_tx;
            v91_state_t reset_rx = caller;

            v91_init(&reset_tx, law, V91_MODE_TRANSPARENT);
            if (v91_tx_b1_codewords(&reset_tx, b1_buf, (int) sizeof(b1_buf), &cp_ack) != V91_B1_SYMBOLS
                || !v91_rx_b1_codewords(&reset_rx, b1_buf, V91_B1_SYMBOLS, &cp_ack)
                || (reset_rx.rx_scramble_reg & 0x7FFFFFU) != reset_tx.scramble_reg
                || reset_rx.rx_prev_sign != reset_tx.diff_sign) {
                fprintf(stderr, "V.91 reset-state B1 failed for drn=%u\n", drn);
                return false;
            }
        }
        if (v91_tx_b1_codewords(&answerer, b1_buf, (int) sizeof(b1_buf), &cp_ack) != V91_B1_SYMBOLS
            || !v91_rx_b1_codewords(&caller, b1_buf, V91_B1_SYMBOLS, &cp_ack)) {
            fprintf(stderr, "V.91 B1 answerer->caller failed for drn=%u\n", drn);
            return false;
        }

        vpcm_format_rate(rate_buf, sizeof(rate_buf), drn);
        vpcm_log("PASS: startup -> CP/CP' -> Es -> B1 (%s, drn=%u, rate=%s)",
                 vpcm_law_to_str(law), drn, rate_buf);
    }

    if (!saw_rate_sensitive_b1) {
        fprintf(stderr, "V.91 multirate B1 patterns did not vary across DRN cases\n");
        return false;
    }

    vpcm_log("PASS: V.91 startup to Es/B1 multirate (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v91_mapped_data_multirate(v91_law_t law)
{
    static const struct {
        uint8_t drn;
        bool transparent;
        const char *mode_label;
    } cases[] = {
        {1,  false, "non-transparent"},
        {4,  false, "non-transparent"},
        {9,  false, "non-transparent"},
        {16, false, "non-transparent"},
        {24, false, "non-transparent"},
        {28, false, "non-transparent"},
        {28, true,  "transparent"},
    };
    enum { NOMINAL_10S_FRAMES = 13328 };
    v91_state_t caller_tx;
    v91_state_t answerer_rx;
    vpcm_cp_frame_t cp;
    char rate_buf[64];
    int i;

    vpcm_log("Test: V.91 mapped data multirate (%s)", vpcm_law_to_str(law));
    for (i = 0; i < (int) (sizeof(cases)/sizeof(cases[0])); i++) {
        uint8_t *data_in;
        uint8_t *data_out;
        uint8_t *pcm_tx;
        uint8_t drn;
        bool transparent;
        const char *mode_label;
        int total_bits;
        int total_bytes;
        int total_codewords;
        int produced;
        int consumed;
        int sample_data_len;
        int sample_pcm_len;

        drn = cases[i].drn;
        transparent = cases[i].transparent;
        mode_label = cases[i].mode_label;
        total_bits = NOMINAL_10S_FRAMES * ((int) drn + 20);
        total_bytes = total_bits / 8;
        total_codewords = NOMINAL_10S_FRAMES * VPCM_CP_FRAME_INTERVALS;

        data_in = (uint8_t *) malloc((size_t) total_bytes);
        data_out = (uint8_t *) malloc((size_t) total_bytes);
        pcm_tx = (uint8_t *) malloc((size_t) total_codewords);
        if (!data_in || !data_out || !pcm_tx) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            fprintf(stderr, "allocation failure in mapped data test\n");
            return false;
        }

        v91_init(&caller_tx, law, V91_MODE_TRANSPARENT);
        v91_init(&answerer_rx, law, V91_MODE_TRANSPARENT);
        vpcm_cp_init(&cp);
        cp.transparent_mode_granted = transparent;
        cp.v90_compatibility = true;
        cp.drn = drn;
        cp.acknowledge = true;
        cp.constellation_count = 1;
        memset(cp.dfi, 0, sizeof(cp.dfi));
        vpcm_cp_enable_all_ucodes(cp.masks[0]);

        if (!v91_activate_data_mode(&caller_tx, &cp) || !v91_activate_data_mode(&answerer_rx, &cp)) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            fprintf(stderr, "failed to activate mapped data mode for drn=%u\n", drn);
            return false;
        }

        fill_pattern(data_in, total_bytes, 0x91000000U ^ ((uint32_t) law << 8) ^ (uint32_t) drn);
        produced = v91_tx_codewords(&caller_tx, pcm_tx, total_codewords, data_in, total_bytes);
        consumed = v91_rx_codewords(&answerer_rx, data_out, total_bytes, pcm_tx, produced);
        if (produced != total_codewords || consumed != total_bytes) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            fprintf(stderr,
                    "mapped data length mismatch for drn=%u: pcm=%d/%d data=%d/%d\n",
                    drn, produced, total_codewords, consumed, total_bytes);
            return false;
        }
        if (!expect_equal("V.91 mapped data", data_in, data_out, total_bytes)) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            return false;
        }

        sample_pcm_len = (produced < 6) ? produced : 6;
        if (cp.transparent_mode_granted) {
            sample_data_len = sample_pcm_len;
        } else {
            sample_data_len = (sample_pcm_len * ((int) drn + 20)) / 48;
        }
        if (sample_data_len < 1)
            sample_data_len = 1;
        if (sample_data_len > total_bytes)
            sample_data_len = total_bytes;
        vpcm_log_data_sample(data_in,
                             sample_data_len,
                             pcm_tx,
                             sample_pcm_len,
                             pcm_tx,
                             sample_pcm_len,
                             data_out,
                             (consumed < sample_data_len) ? consumed : sample_data_len);
        vpcm_format_rate(rate_buf, sizeof(rate_buf), drn);
        vpcm_log("PASS: mapped data (%s, drn=%u, mode=%s, rate=%s, bytes=%d, codewords=%d)",
                 vpcm_law_to_str(law), drn, mode_label, rate_buf, total_bytes, produced);

        free(data_in);
        free(data_out);
        free(pcm_tx);
    }

    vpcm_log("PASS: V.91 mapped data multirate (%s)", vpcm_law_to_str(law));
    return true;
}

static int first_mismatch_index(const uint8_t *expected, const uint8_t *actual, int len)
{
    int i;

    for (i = 0; i < len; i++) {
        if (expected[i] != actual[i])
            return i;
    }
    return -1;
}

static bool test_v91_robbed_bit_signalling(v91_law_t law)
{
    static const struct {
        bool transparent;
        const char *mode_label;
    } cases[] = {
        {false, "non-transparent"},
        {true,  "transparent"},
    };
    enum { NOMINAL_10S_FRAMES = 13328 };
    vpcm_cp_frame_t cp;
    int i;

    vpcm_log("Test: V.91 robbed-bit signalling degradation (%s)", vpcm_law_to_str(law));
    for (i = 0; i < (int) (sizeof(cases)/sizeof(cases[0])); i++) {
        v91_state_t caller_tx;
        v91_state_t answerer_rx;
        uint8_t *data_in;
        uint8_t *data_out;
        uint8_t *pcm_tx;
        uint8_t *pcm_rx;
        int total_bits;
        int total_bytes;
        int total_codewords;
        int produced;
        int consumed;
        int mismatch_at;
        int sample_data_len;
        double effective_bps;

        total_bits = NOMINAL_10S_FRAMES * (28 + 20);
        total_bytes = total_bits / 8;
        total_codewords = NOMINAL_10S_FRAMES * VPCM_CP_FRAME_INTERVALS;
        effective_bps = 8000.0 * (8.0 - (1.0 / 6.0));

        data_in = (uint8_t *) malloc((size_t) total_bytes);
        data_out = (uint8_t *) malloc((size_t) total_bytes);
        pcm_tx = (uint8_t *) malloc((size_t) total_codewords);
        pcm_rx = (uint8_t *) malloc((size_t) total_codewords);
        if (!data_in || !data_out || !pcm_tx || !pcm_rx) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            free(pcm_rx);
            fprintf(stderr, "allocation failure in robbed-bit signalling test\n");
            return false;
        }

        v91_init(&caller_tx, law, V91_MODE_TRANSPARENT);
        v91_init(&answerer_rx, law, V91_MODE_TRANSPARENT);
        vpcm_cp_init(&cp);
        cp.transparent_mode_granted = cases[i].transparent;
        cp.v90_compatibility = true;
        cp.drn = 28;
        cp.acknowledge = true;
        cp.constellation_count = 1;
        memset(cp.dfi, 0, sizeof(cp.dfi));
        vpcm_cp_enable_all_ucodes(cp.masks[0]);

        if (!v91_activate_data_mode(&caller_tx, &cp) || !v91_activate_data_mode(&answerer_rx, &cp)) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            free(pcm_rx);
            fprintf(stderr, "failed to activate robbed-bit signalling test mode\n");
            return false;
        }

        fill_pattern(data_in, total_bytes, 0x91B00000U ^ ((uint32_t) law << 8) ^ (uint32_t) i);
        memset(data_out, 0, (size_t) total_bytes);

        produced = v91_tx_codewords(&caller_tx, pcm_tx, total_codewords, data_in, total_bytes);
        if (produced != total_codewords) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            free(pcm_rx);
            fprintf(stderr, "robbed-bit test failed to produce full PCM stream\n");
            return false;
        }

        memcpy(pcm_rx, pcm_tx, (size_t) produced);
        vpcm_v91_rob_codewords(pcm_rx, produced);

        consumed = v91_rx_codewords(&answerer_rx, data_out, total_bytes, pcm_rx, produced);
        mismatch_at = (consumed < total_bytes) ? consumed : first_mismatch_index(data_in, data_out, total_bytes);
        if (mismatch_at < 0) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            free(pcm_rx);
            fprintf(stderr,
                    "robbed-bit signalling unexpectedly preserved drn=28 %s payload\n",
                    cases[i].mode_label);
            return false;
        }

        sample_data_len = 6;
        if (sample_data_len > total_bytes)
            sample_data_len = total_bytes;
        vpcm_log_data_sample(data_in,
                             sample_data_len,
                             pcm_tx,
                             6,
                             pcm_rx,
                             6,
                             data_out,
                             (consumed < sample_data_len) ? consumed : sample_data_len);
        vpcm_log("PASS: robbed-bit signalling degrades %s drn=28 as expected (%s, first mismatch at byte %d, effective ceiling %.2f bps)",
                 cases[i].mode_label,
                 vpcm_law_to_str(law),
                 mismatch_at,
                 effective_bps);

        free(data_in);
        free(data_out);
        free(pcm_tx);
        free(pcm_rx);
    }

    vpcm_log("PASS: V.91 robbed-bit signalling degradation (%s)", vpcm_law_to_str(law));
    return true;
}

static size_t vpcm_link_copy_transform(uint8_t *dst,
                                       size_t dst_cap,
                                       const uint8_t *src,
                                       size_t src_len,
                                       void *user_data)
{
    (void) user_data;

    if (!dst || !src || dst_cap < src_len)
        return 0;
    if (dst != src)
        memcpy(dst, src, src_len);
    vpcm_maybe_realtime_pace_samples((int) src_len);
    return src_len;
}

static size_t vpcm_link_robbed_bit_transform(uint8_t *dst,
                                             size_t dst_cap,
                                             const uint8_t *src,
                                             size_t src_len,
                                             void *user_data)
{
    (void) user_data;

    if (!dst || !src || dst_cap < src_len)
        return 0;
    vpcm_transport_robbed_bit_codewords(dst, src, (int) src_len);
    return src_len;
}

static bool vpcm_call_transfer_codewords(vpcm_call_t *src_call,
                                         vpcm_call_t *dst_call,
                                         const uint8_t *tx_codewords,
                                         int codeword_len,
                                         bool robbed_bit,
                                         uint8_t *rx_codewords,
                                         size_t scratch_cap)
{
    size_t written;
    size_t moved;
    size_t read_len;
    vpcm_link_transform_fn transform;

    if (!src_call || !dst_call || !tx_codewords || !rx_codewords || codeword_len <= 0)
        return false;

    written = vpcm_g711_stream_write(&src_call->tx_stream, tx_codewords, (size_t) codeword_len);
    if (written != (size_t) codeword_len)
        return false;

    transform = robbed_bit ? vpcm_link_robbed_bit_transform : vpcm_link_copy_transform;
    moved = vpcm_link_transfer(src_call,
                               dst_call,
                               rx_codewords,
                               scratch_cap,
                               (size_t) codeword_len,
                               transform,
                               NULL);
    if (moved != (size_t) codeword_len)
        return false;

    read_len = vpcm_g711_stream_read(&dst_call->rx_stream, rx_codewords, (size_t) codeword_len);
    return read_len == (size_t) codeword_len;
}

static void vpcm_log_call_pair_state(const vpcm_call_pair_t *pair)
{
    if (!pair || !pair->caller || !pair->answerer)
        return;
    vpcm_log_e2e_phase("CALL",
                       "Call lifecycle: caller=%s answerer=%s",
                       vpcm_call_state_to_str(pair->caller->state),
                       vpcm_call_state_to_str(pair->answerer->state));
}

static void vpcm_log_call_pair_mode(const vpcm_call_pair_t *pair)
{
    if (!pair || !pair->caller || !pair->answerer)
        return;
    vpcm_log_e2e_phase("CALL",
                       "Call lifecycle: caller=%s/%s answerer=%s/%s",
                       vpcm_call_state_to_str(pair->caller->state),
                       vpcm_call_run_mode_to_str(pair->caller->run_mode),
                       vpcm_call_state_to_str(pair->answerer->state),
                       vpcm_call_run_mode_to_str(pair->answerer->run_mode));
}

static void vpcm_log_call_pair_v91_state(const vpcm_call_pair_t *pair)
{
    if (!pair || !pair->caller || !pair->answerer)
        return;
    vpcm_log_e2e_phase("MODEM",
                       "Call modem state: caller=%s/%s/%s answerer=%s/%s/%s",
                       vpcm_call_state_to_str(pair->caller->state),
                       vpcm_call_run_mode_to_str(pair->caller->run_mode),
                       vpcm_v91_modem_state_to_str(pair->caller->v91_session.state),
                       vpcm_call_state_to_str(pair->answerer->state),
                       vpcm_call_run_mode_to_str(pair->answerer->run_mode),
                       vpcm_v91_modem_state_to_str(pair->answerer->v91_session.state));
}

static void vpcm_log_call_pair_v91_chunk(const vpcm_call_pair_v91_chunk_t *chunk,
                                         void *user_data)
{
    char caller_tx_frame[64];
    char answerer_tx_frame[64];
    char caller_tx_data_hex[64];
    char answerer_rx_data_hex[64];
    char answerer_tx_data_hex[64];
    char caller_rx_data_hex[64];
    double c2a_ber;
    double a2c_ber;
    int frame_cw;
    int frame_data;

    (void) user_data;

    if (!chunk)
        return;

    frame_cw = (chunk->chunk_codewords < VPCM_CP_FRAME_INTERVALS)
                 ? chunk->chunk_codewords : VPCM_CP_FRAME_INTERVALS;
    frame_data = (chunk->chunk_bytes < 5) ? chunk->chunk_bytes : 5;
    vpcm_bytes_to_hex(caller_tx_frame, sizeof(caller_tx_frame), chunk->caller_pcm_tx, frame_cw);
    vpcm_bytes_to_hex(answerer_tx_frame, sizeof(answerer_tx_frame), chunk->answerer_pcm_tx, frame_cw);
    vpcm_bytes_to_hex(caller_tx_data_hex, sizeof(caller_tx_data_hex), chunk->caller_data_in, frame_data);
    vpcm_bytes_to_hex(answerer_rx_data_hex, sizeof(answerer_rx_data_hex), chunk->answerer_data_out, frame_data);
    vpcm_bytes_to_hex(answerer_tx_data_hex, sizeof(answerer_tx_data_hex), chunk->answerer_data_in, frame_data);
    vpcm_bytes_to_hex(caller_rx_data_hex, sizeof(caller_rx_data_hex), chunk->caller_data_out, frame_data);
    c2a_ber = (chunk->c2a_bits_checked == 0) ? 0.0 : ((double) chunk->c2a_bit_errors / (double) chunk->c2a_bits_checked);
    a2c_ber = (chunk->a2c_bits_checked == 0) ? 0.0 : ((double) chunk->a2c_bit_errors / (double) chunk->a2c_bits_checked);
    vpcm_log_e2e_phase("DATA",
                       "frame=%d codeword=%d caller_tx=[%s] answerer_tx=[%s]",
                       chunk->frame_index,
                       chunk->codeword_offset,
                       caller_tx_frame,
                       answerer_tx_frame);
    vpcm_log_e2e_phase("DATA",
                       "decode frame=%d caller->answerer tx=[%s] rx=[%s] %s, answerer->caller tx=[%s] rx=[%s] %s",
                       chunk->frame_index,
                       caller_tx_data_hex,
                       answerer_rx_data_hex,
                       chunk->caller_to_answerer_ok ? "OK" : "MISMATCH",
                       answerer_tx_data_hex,
                       caller_rx_data_hex,
                       chunk->answerer_to_caller_ok ? "OK" : "MISMATCH");
    vpcm_log_e2e_phase("DATA",
                       "stats frame=%d c2a chunks=%d mismatches=%d bits=%llu bit_errors=%llu ber=%.3e, a2c chunks=%d mismatches=%d bits=%llu bit_errors=%llu ber=%.3e",
                       chunk->frame_index,
                       chunk->c2a_chunks_checked,
                       chunk->c2a_mismatch_chunks,
                       (unsigned long long) chunk->c2a_bits_checked,
                       (unsigned long long) chunk->c2a_bit_errors,
                       c2a_ber,
                       chunk->a2c_chunks_checked,
                       chunk->a2c_mismatch_chunks,
                       (unsigned long long) chunk->a2c_bits_checked,
                       (unsigned long long) chunk->a2c_bit_errors,
                       a2c_ber);
}

static bool __attribute__((unused)) run_vpcm_full_phase_session(v91_law_t law,
                                                                const char *family_label,
                                                                const char *path_label,
                                                                const v8_parms_t *caller_v8_parms,
                                                                const v8_parms_t *answer_v8_parms,
                                                                const vpcm_cp_frame_t *cp_offer_template,
                                                                bool robbed_bit,
                                                                const v91_dil_desc_t *dil_override,
                                                                uint32_t data_seed,
                                                                int data_seconds,
                                                                vpcm_v91_startup_report_t *report_out)
{
    enum { VPCM_SESSION_STREAM_CAPACITY = 8192 };
    v91_dil_desc_t default_dil;
    v91_state_t caller;
    v91_state_t answerer;
    v91_state_t caller_tx;
    v91_state_t caller_rx;
    v91_state_t answerer_tx;
    v91_state_t answerer_rx;
    vpcm_call_t caller_call;
    vpcm_call_t answerer_call;
    vpcm_call_pair_t call_pair;
    vpcm_call_params_t call_params;
    vpcm_v91_startup_report_t startup_report;
    vpcm_cp_frame_t cp_offer;
    vpcm_cp_frame_t cp_ack;
    vpcm_v8_result_t caller_result;
    vpcm_v8_result_t answer_result;
    uint8_t transport_buf[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
    uint8_t startup_buf[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
    uint8_t scr_buf[18];
    uint8_t cp_buf[VPCM_CP_MAX_BITS];
    uint8_t es_buf[V91_ES_SYMBOLS];
    uint8_t b1_buf[V91_B1_SYMBOLS];
    uint8_t *caller_tx_storage = NULL;
    uint8_t *caller_rx_storage = NULL;
    uint8_t *answerer_tx_storage = NULL;
    uint8_t *answerer_rx_storage = NULL;
    char rate_buf[64];
    vpcm_v91_loopback_run_t loopback_run;
    vpcm_call_pair_v91_data_report_t data_report;

    if (dil_override)
        default_dil = *dil_override;
    else if (robbed_bit)
        vpcm_init_robbed_bit_dil_profile(&default_dil);
    else
        v91_default_dil_init(&default_dil);
    v91_init(&caller, law, V91_MODE_TRANSPARENT);
    v91_init(&answerer, law, V91_MODE_TRANSPARENT);
    cp_offer = *cp_offer_template;
    memset(&data_report, 0, sizeof(data_report));
    memset(&loopback_run, 0, sizeof(loopback_run));
    memset(&call_params, 0, sizeof(call_params));
    call_params.law = law;
    call_params.sample_rate = 8000;
    call_params.frame_samples = 64;
    call_params.caller_id = "caller";
    call_params.callee_id = "answerer";
    call_params.label = family_label;
    caller_tx_storage = (uint8_t *) malloc(VPCM_SESSION_STREAM_CAPACITY);
    caller_rx_storage = (uint8_t *) malloc(VPCM_SESSION_STREAM_CAPACITY);
    answerer_tx_storage = (uint8_t *) malloc(VPCM_SESSION_STREAM_CAPACITY);
    answerer_rx_storage = (uint8_t *) malloc(VPCM_SESSION_STREAM_CAPACITY);
    if (!caller_tx_storage || !caller_rx_storage || !answerer_tx_storage || !answerer_rx_storage
        || !vpcm_call_init(&caller_call,
                           &call_params,
                           caller_tx_storage,
                           VPCM_SESSION_STREAM_CAPACITY,
                           caller_rx_storage,
                           VPCM_SESSION_STREAM_CAPACITY)
        || !vpcm_call_init(&answerer_call,
                           &call_params,
                           answerer_tx_storage,
                           VPCM_SESSION_STREAM_CAPACITY,
                           answerer_rx_storage,
                           VPCM_SESSION_STREAM_CAPACITY)) {
        free(caller_tx_storage);
        free(caller_rx_storage);
        free(answerer_tx_storage);
        free(answerer_rx_storage);
        fprintf(stderr, "%s call object init failed\n", family_label);
        return false;
    }
    if (!vpcm_call_pair_init(&call_pair, &caller_call, &answerer_call, family_label)) {
        free(caller_tx_storage);
        free(caller_rx_storage);
        free(answerer_tx_storage);
        free(answerer_rx_storage);
        fprintf(stderr, "%s call pair init failed\n", family_label);
        return false;
    }
    if (!vpcm_call_pair_attach_taps(&call_pair, getenv("VPCM_G711_TAP_DIR"))) {
        free(caller_tx_storage);
        free(caller_rx_storage);
        free(answerer_tx_storage);
        free(answerer_rx_storage);
        fprintf(stderr, "%s tap setup failed\n", family_label);
        return false;
    }
    if (getenv("VPCM_G711_TAP_DIR"))
        vpcm_log_e2e_phase("CALL", "G.711 tap capture enabled in %s", getenv("VPCM_G711_TAP_DIR"));
    if (!vpcm_call_pair_drive_to_run(&call_pair, VPCM_CALL_RUN_V91_MODEM)) {
        vpcm_call_pair_detach_taps(&call_pair);
        free(caller_tx_storage);
        free(caller_rx_storage);
        free(answerer_tx_storage);
        free(answerer_rx_storage);
        fprintf(stderr, "%s call lifecycle progression failed\n", family_label);
        return false;
    }
    vpcm_log_call_pair_mode(&call_pair);
    if (caller_v8_parms && answer_v8_parms) {
        vpcm_call_pair_set_v91_state(&call_pair, VPCM_V91_MODEM_V8);
        vpcm_log_call_pair_v91_state(&call_pair);
        if (!run_v8_exchange(law,
                             caller_v8_parms,
                             answer_v8_parms,
                             &caller_result,
                             &answer_result,
                             &call_pair)) {
            vpcm_call_pair_detach_taps(&call_pair);
            free(caller_tx_storage);
            free(caller_rx_storage);
            free(answerer_tx_storage);
            free(answerer_rx_storage);
            fprintf(stderr, "%s V.8 call bring-up failed\n", family_label);
            return false;
        }
    }
    vpcm_call_pair_set_v91_state(&call_pair, VPCM_V91_MODEM_PHASE1);
    vpcm_log_call_pair_v91_state(&call_pair);

    vpcm_log_e2e_phase("MODEL",
                       "V.91 startup/data path begins after successful V.8 capability signalling");

    if (g_vpcm_session_diag) {
        vpcm_log("Phase model: Phase 1 = V.8/V.8bis, Phase 2 ~= INFO0 -> A/B -> L1/L2 -> INFO1");
        vpcm_log("Phase model note: current harness still approximates Phase 2 transport with shared PCM startup primitives.");
    }

    if (!vpcm_v91_session_run_startup(&caller_call.v91_session,
                                      &caller,
                                      &answerer,
                                      &default_dil,
                                      &cp_offer,
                                      robbed_bit,
                                      startup_buf,
                                      (int) sizeof(startup_buf),
                                      transport_buf,
                                      (int) sizeof(transport_buf),
                                      scr_buf,
                                      (int) sizeof(scr_buf),
                                      cp_buf,
                                      (int) sizeof(cp_buf),
                                      es_buf,
                                      (int) sizeof(es_buf),
                                      b1_buf,
                                      (int) sizeof(b1_buf),
                                      &startup_report,
                                      &caller_tx,
                                      &caller_rx,
                                      &answerer_tx,
                                      &answerer_rx)) {
        fprintf(stderr, "%s startup/data activation failed\n", family_label);
        return false;
    }
    if (report_out)
        *report_out = startup_report;
    vpcm_log_e2e_phase("PHASE1", "Silence complete (%d symbols)", V91_PHASE1_SILENCE_SYMBOLS);
    vpcm_log_e2e_phase("PHASE1", "Ez exchanged (%d symbols)", V91_EZ_SYMBOLS);
    vpcm_log_e2e_phase("INFO",
                       "INFO/INFO' exchanged (caller alaw=%d transparent=%d, answerer alaw=%d transparent=%d)",
                       startup_report.caller_info.tx_uses_alaw ? 1 : 0,
                       startup_report.caller_info.request_transparent_mode ? 1 : 0,
                       startup_report.answerer_info.tx_uses_alaw ? 1 : 0,
                       startup_report.answerer_info.request_transparent_mode ? 1 : 0);
    vpcm_log_e2e_phase("DIL", "Startup DIL sequence exchanged (caller=%d symbols, answerer=%d symbols)",
                       startup_report.caller_startup_len,
                       startup_report.answerer_startup_len);
    vpcm_log_e2e_phase("SCR", "SCR/SCR' exchanged");
    vpcm_format_rate(rate_buf, sizeof(rate_buf), startup_report.adapted_drn);
    vpcm_log_e2e_phase("RATE",
                       "DIL-driven rate adaptation: ceiling drn=%u -> negotiated drn=%u (%s)%s",
                       startup_report.template_drn,
                       startup_report.adapted_drn,
                       rate_buf,
                       startup_report.robbed_bit_detected ? ", robbed-bit detected on path" : "");
    cp_ack = startup_report.cp_ack;
    vpcm_log_e2e_phase("CP",
                       "CP/CP' complete (transparent=%d drn=%u rate=%.0f bps)",
                       cp_ack.transparent_mode_granted ? 1 : 0,
                       cp_ack.drn,
                       vpcm_cp_drn_to_bps(cp_ack.drn));
    vpcm_log_e2e_phase("B1", "Es/B1 exchanged");
    vpcm_call_pair_set_v91_state(&call_pair, VPCM_V91_MODEM_DATA);
    vpcm_log_call_pair_v91_state(&call_pair);
    vpcm_log_e2e_phase("DATA", "Data mode active");

    if (!vpcm_v91_loopback_run_data(&loopback_run,
                                    &call_pair,
                                    &caller_call.v91_session,
                                    &caller_tx,
                                    &caller_rx,
                                    &answerer_tx,
                                    &answerer_rx,
                                    &cp_ack,
                                    data_seed,
                                    data_seconds,
                                    robbed_bit,
                                    g_vpcm_realtime ? vpcm_log_call_pair_v91_chunk : NULL,
                                    NULL)) {
        free(caller_tx_storage);
        free(caller_rx_storage);
        free(answerer_tx_storage);
        free(answerer_rx_storage);
        fprintf(stderr, "%s loopback data run failed\n", family_label);
        return false;
    }
    data_report = loopback_run.data_report;
    vpcm_log_e2e_phase("DATA",
                       "Transmit plan: seconds=%d frames=%d bytes=%d codewords=%d",
                       data_seconds > 0 ? data_seconds : 10,
                       loopback_run.data_frames,
                       loopback_run.total_bytes,
                       loopback_run.total_codewords);

    if (!vpcm_v91_loopback_verify(family_label, &loopback_run)) {
        vpcm_v91_loopback_cleanup(&loopback_run);
        free(caller_tx_storage);
        free(caller_rx_storage);
        free(answerer_tx_storage);
        free(answerer_rx_storage);
        return false;
    }
    if (!g_vpcm_compact_e2e || g_vpcm_session_diag) {
        vpcm_log_data_sample_named("Caller Data TX",
                                   "Caller PCM TX",
                                   "Answerer PCM RX",
                                   "Answerer Data RX",
                                   loopback_run.caller_data_in,
                                   loopback_run.sample_data_len,
                                   loopback_run.caller_pcm_tx,
                                   loopback_run.sample_pcm_len,
                                   loopback_run.answerer_pcm_rx,
                                   loopback_run.sample_pcm_len,
                                   loopback_run.answerer_data_out,
                                   loopback_run.sample_data_len);
        vpcm_log_data_sample_named("Answerer Data TX",
                                   "Answerer PCM TX",
                                   "Caller PCM RX",
                                   "Caller Data RX",
                                   loopback_run.answerer_data_in,
                                   loopback_run.sample_data_len,
                                   loopback_run.answerer_pcm_tx,
                                   loopback_run.sample_pcm_len,
                                   loopback_run.caller_pcm_rx,
                                   loopback_run.sample_pcm_len,
                                   loopback_run.caller_data_out,
                                   loopback_run.sample_data_len);
    }
    vpcm_log("E2E data stats: c2a chunks=%d mismatches=%d bits=%llu bit_errors=%llu ber=%.3e, a2c chunks=%d mismatches=%d bits=%llu bit_errors=%llu ber=%.3e",
             data_report.c2a_chunks_checked,
             data_report.c2a_mismatch_chunks,
             (unsigned long long) data_report.c2a_bits_checked,
             (unsigned long long) data_report.c2a_bit_errors,
             (data_report.c2a_bits_checked == 0) ? 0.0 : ((double) data_report.c2a_bit_errors / (double) data_report.c2a_bits_checked),
             data_report.a2c_chunks_checked,
             data_report.a2c_mismatch_chunks,
             (unsigned long long) data_report.a2c_bits_checked,
             (unsigned long long) data_report.a2c_bit_errors,
             (data_report.a2c_bits_checked == 0) ? 0.0 : ((double) data_report.a2c_bit_errors / (double) data_report.a2c_bits_checked));
    vpcm_format_rate(rate_buf, sizeof(rate_buf), cp_ack.drn);
    vpcm_log("PASS: %s (%s, %s, drn=%u, rate=%s, data_seconds=%d, bytes=%d, codewords=%d)",
             family_label,
             vpcm_law_to_str(law),
             path_label,
             cp_ack.drn,
             rate_buf,
             data_seconds > 0 ? data_seconds : 10,
             loopback_run.total_bytes,
             loopback_run.total_codewords);

    vpcm_v91_loopback_cleanup(&loopback_run);
    vpcm_call_pair_set_v91_state(&call_pair, VPCM_V91_MODEM_CLEARDOWN);
    vpcm_log_call_pair_v91_state(&call_pair);
    if (!vpcm_call_pair_drive_to_done(&call_pair)) {
        free(caller_tx_storage);
        free(caller_rx_storage);
        free(answerer_tx_storage);
        free(answerer_rx_storage);
        fprintf(stderr, "%s call hangup progression failed\n", family_label);
        return false;
    }
    vpcm_log_call_pair_state(&call_pair);
    free(caller_tx_storage);
    free(caller_rx_storage);
    free(answerer_tx_storage);
    free(answerer_rx_storage);
    return true;
}

/*
 * Temporary V.90/V.92 startup contract path.
 *
 * Phase 1 capability exchange is exercised via the real SpanDSP V.8 path.
 * After that, this helper only approximates the startup contract using the
 * existing shared PCM/V.91-style transport primitives so the vpcm harness
 * can keep exercising end-to-end negotiation/adaptation and payload flow.
 *
 * A real V.90/V.92 implementation should replace this with explicit
 * INFO0 -> A/B -> L1/L2 -> INFO1 timing and later native Phase 3/4 flow.
 */
static bool run_v90_v92_startup_contract_session(v91_law_t law,
                                                 const char *path_label,
                                                 bool echo_limited,
                                                 uint32_t seed_base,
                                                 vpcm_call_pair_t *call_pair,
                                                 int data_seconds)
{
    vpcm_v90_session_t session;
    vpcm_v90_startup_contract_params_t params;
    vpcm_v90_startup_contract_io_t io;
    vpcm_v90_startup_contract_report_t report;
    char down_rate_buf[64];
    char up_rate_buf[64];

    vpcm_log_session_sequence_header("Digital", "Analogue");
    if (g_vpcm_session_diag) {
        vpcm_log("Phase model: Phase 1 = V.8/V.8bis (real SpanDSP path)");
        vpcm_log("Phase model: Phase 2 = real SpanDSP V.90 INFO transport plus shared INFO0a/INFO1a validation");
        vpcm_log("Phase model: Phase 3 = native digital PCM TX/RX coupled directly to the analogue Phase 3 engine over byte-exact G.711 downstream and quantised V.34 upstream.");
        vpcm_log("Phase model: Phase 4 = native analogue CPt/CP and digital Ri/TRN2d/MP/Ed/B1d; clean-line sessions require both roles to reach data mode.");
        vpcm_log("Harness note: startup/data contract now runs through vpcm_v90_session rather than inline harness logic.");
    }

    memset(&params, 0, sizeof(params));
    params.law = law;
    params.echo_limited = echo_limited;
    params.v92_mode = true;
    params.seed_base = seed_base;
    params.data_seconds = data_seconds;

    memset(&io, 0, sizeof(io));
    io.record_simplex_g711 = vpcm_v90_record_call_simplex_g711;
    io.record_duplex_g711 = vpcm_v90_record_call_duplex_g711;
    io.user_data = call_pair;

    memset(&report, 0, sizeof(report));
    if (!vpcm_v90_session_run_startup_contract(&session, &params, &io, &report)) {
        fprintf(stderr, "V.90/V.92 startup contract session failed in vpcm_v90_session\n");
        return false;
    }
    /* A clean bearer is the interoperability truth test: compatibility
     * payload coverage must never turn a failed native Phase 3/4 into PASS. */
    if (!echo_limited
        && (!report.phase3_native_analogue_completed
            || !report.phase4_native_analogue_completed
            || !report.phase4_native_caller_tx_data_mode
            || !report.phase4_native_answerer_tx_data_mode)) {
        fprintf(stderr,
                "V.90 clean-line session did not complete native Phase 3/4 "
                "(phase3=%d phase4=%d analogue_data=%d digital_data=%d)\n",
                report.phase3_native_analogue_completed ? 1 : 0,
                report.phase4_native_analogue_completed ? 1 : 0,
                report.phase4_native_caller_tx_data_mode ? 1 : 0,
                report.phase4_native_answerer_tx_data_mode ? 1 : 0);
        return false;
    }

    if (g_vpcm_session_diag && report.phase2_contract_valid) {
        char info0a_str[V90_INFO0A_BITS + 1];
        char info1a_str[V90_INFO1A_BITS + 1];

        vpcm_packed_bits_to_str(report.analogue_info0a_bits, V90_INFO0A_BITS, info0a_str, sizeof(info0a_str));
        vpcm_packed_bits_to_str(report.analogue_info1a_bits, V90_INFO1A_BITS, info1a_str, sizeof(info1a_str));
        vpcm_log("Shared V.90 INFO0a contract bits: %s", info0a_str);
        vpcm_log("Shared V.90 INFO1a contract bits: %s", info1a_str);
        vpcm_log("Shared V.90 INFO1a fields: md=%u u_info=%u up_rate_code=%u down_rate_code=%u freq_offset=%d",
                 report.analogue_info1a.md,
                 report.analogue_info1a.u_info,
                 report.analogue_info1a.upstream_symbol_rate_code,
                 report.analogue_info1a.downstream_rate_code,
                 report.analogue_info1a.freq_offset);
        vpcm_log("Shared V.90 Phase 2 probe: completed=%s phase3_seen=%s u_info=%d",
                 report.phase2_completed ? "yes" : "no",
                 report.phase2_phase3_seen ? "yes" : "no",
                 report.phase2_u_info);
        vpcm_log("Shared V.90 Phase 2 caller handoff: info1d_seen=%s caller_phase3_tx=%s caller_tx=%s caller_rx=%s answerer_tx=%s answerer_rx=%s",
                 report.phase2_caller_saw_info1 ? "yes" : "no",
                 report.phase2_caller_phase3_tx_ready ? "yes" : "no",
                 vpcm_v34_tx_stage_to_str(report.phase2_caller_tx_stage),
                 vpcm_v34_rx_stage_to_str(report.phase2_caller_rx_stage),
                 vpcm_v34_tx_stage_to_str(report.phase2_answerer_tx_stage),
                 vpcm_v34_rx_stage_to_str(report.phase2_answerer_rx_stage));
        if (report.phase2_received_info0a_valid) {
            vpcm_log("Consumed V.90 INFO0a: 2743=%u 2800=%u 3429=%u 3000(low/high)=%u/%u 3200(low/high)=%u/%u delta=%u tx_clock=%u ack=%u",
                     report.phase2_received_info0a.support_2743 ? 1U : 0U,
                     report.phase2_received_info0a.support_2800 ? 1U : 0U,
                     report.phase2_received_info0a.support_3429 ? 1U : 0U,
                     report.phase2_received_info0a.support_3000_low ? 1U : 0U,
                     report.phase2_received_info0a.support_3000_high ? 1U : 0U,
                     report.phase2_received_info0a.support_3200_low ? 1U : 0U,
                     report.phase2_received_info0a.support_3200_high ? 1U : 0U,
                     report.phase2_received_info0a.max_baud_rate_difference,
                     report.phase2_received_info0a.tx_clock_source,
                     report.phase2_received_info0a.acknowledge_info0d ? 1U : 0U);
        }
        if (report.phase2_received_info1a_valid) {
            vpcm_log("Consumed V.90 INFO1a: md=%u u_info=%u up_rate_code=%u down_rate_code=%u freq_offset=%d",
                     report.phase2_received_info1a.md,
                     report.phase2_received_info1a.u_info,
                     report.phase2_received_info1a.upstream_symbol_rate_code,
                     report.phase2_received_info1a.downstream_rate_code,
                     report.phase2_received_info1a.freq_offset);
        }
        vpcm_log("Phase 2 startup policy: digital_dil=%s analogue_dil=%s analogue_ack=%s",
                 report.caller_info.request_default_dil ? "default" : "custom",
                 report.answerer_info.request_default_dil ? "default" : "custom",
                 report.answerer_info.acknowledge_info_frame ? "yes" : "no");
        vpcm_log("Phase 3 analogue caller probe: native=%s",
                 report.phase3_native_analogue_completed ? "yes" : "fallback");
        vpcm_log("Phase 3 analogue caller probe detail: started=%s caller_tx=%s caller_rx=%s caller_event=%s caller_j_bits=%d caller_j_trn=%s caller_trn_hint=%d%% answerer_tx=%s answerer_rx=%s answerer_event=%s answerer_j_bits=%d answerer_j_trn=%s answerer_trn_hint=%d%%",
                 report.phase3_native_analogue_started ? "yes" : "no",
                 vpcm_v34_tx_stage_to_str(report.phase3_native_caller_tx_stage),
                 vpcm_v34_rx_stage_to_str(report.phase3_native_caller_rx_stage),
                 vpcm_v34_event_to_str(report.phase3_native_caller_rx_event),
                 report.phase3_native_caller_j_bits,
                 vpcm_v34_trn16_hint_to_str(report.phase3_native_caller_j_trn16),
                 report.phase3_native_caller_trn_lock_score,
                 vpcm_v34_tx_stage_to_str(report.phase3_native_answerer_tx_stage),
                 vpcm_v34_rx_stage_to_str(report.phase3_native_answerer_rx_stage),
                 vpcm_v34_event_to_str(report.phase3_native_answerer_rx_event),
                 report.phase3_native_answerer_j_bits,
                 vpcm_v34_trn16_hint_to_str(report.phase3_native_answerer_j_trn16),
                 report.phase3_native_answerer_trn_lock_score);
        vpcm_log("Phase 4 analogue probe: native=%s started=%s caller_tx=%s caller_rx=%s caller_event=%s caller_tx_data=%s answerer_tx=%s answerer_rx=%s answerer_event=%s answerer_tx_data=%s",
                 report.phase4_native_analogue_completed ? "yes" : "fallback",
                 report.phase4_native_analogue_started ? "yes" : "no",
                 vpcm_v34_tx_stage_to_str(report.phase4_native_caller_tx_stage),
                 vpcm_v34_rx_stage_to_str(report.phase4_native_caller_rx_stage),
                 vpcm_v34_event_to_str(report.phase4_native_caller_rx_event),
                 report.phase4_native_caller_tx_data_mode ? "yes" : "no",
                 vpcm_v34_tx_stage_to_str(report.phase4_native_answerer_tx_stage),
                 vpcm_v34_rx_stage_to_str(report.phase4_native_answerer_rx_stage),
                 vpcm_v34_event_to_str(report.phase4_native_answerer_rx_event),
                 report.phase4_native_answerer_tx_data_mode ? "yes" : "no");
        vpcm_log("V.92 focus milestones: Ru=%s TRN1u=%s Ja=%s Su=%s CPt=%s E1u=%s phase3_chain=%s phase4_chain=%s",
                 report.v92_focus_ru_seen ? "yes" : "no",
                 report.v92_focus_trn1u_seen ? "yes" : "no",
                 report.v92_focus_ja_seen ? "yes" : "no",
                 report.v92_focus_su_seen ? "yes" : "no",
                 report.v92_focus_cpt_seen ? "yes" : "no",
                 report.v92_focus_e1u_seen ? "yes" : "no",
                 report.v92_focus_phase3_chain_complete ? "yes" : "no",
                 report.v92_focus_phase4_chain_complete ? "yes" : "no");
        if (report.v92_phase3_analysis_valid) {
            vpcm_log("V.92 phase 3 analysis: status=%s ru_source=%s ru_seen=%s ja_seen=%s phase4_started=%s ja_status=%s phase4_status=%s",
                     report.v92_phase3_analysis.status ? report.v92_phase3_analysis.status : "unknown",
                     v92_phase3_ru_source_id(report.v92_phase3_analysis.ru_source),
                     report.v92_phase3_analysis.ru_seen ? "yes" : "no",
                     report.v92_phase3_analysis.ja_seen ? "yes" : "no",
                     report.v92_phase3_analysis.phase4_started ? "yes" : "no",
                     report.v92_phase3_analysis.ja_status ? report.v92_phase3_analysis.ja_status : "unknown",
                     report.v92_phase3_analysis.phase4_status ? report.v92_phase3_analysis.phase4_status : "unknown");
        }
        if (report.v92_phase4_analysis_valid) {
            vpcm_log("V.92 phase 4 analysis: started=%s status=%s",
                     report.v92_phase4_analysis.started ? "yes" : "no",
                     report.v92_phase4_analysis.status ? report.v92_phase4_analysis.status : "unknown");
        }
        if (report.phase3_digital_dil_analysis_valid) {
            vpcm_log("Native V.90 DIL analysis: N=%u LSP=%u LTP=%u unique=%u uchords=%u refs=%u h!=1=%u default125x12=%s echo_limited=%s",
                     report.phase3_digital_dil_analysis.n,
                     report.phase3_digital_dil_analysis.lsp,
                     report.phase3_digital_dil_analysis.ltp,
                     report.phase3_digital_dil_analysis.unique_train_u,
                     report.phase3_digital_dil_analysis.used_uchords,
                     report.phase3_digital_dil_analysis.non_default_refs,
                     report.phase3_digital_dil_analysis.non_default_h,
                     report.phase3_digital_dil_analysis.looks_default_125x12 ? "yes" : "no",
                     report.phase3_digital_dil_analysis.echo_limited ? "yes" : "no");
        }
    }

    if (report.digital_dil_analysis_valid)
        vpcm_log_dil_analysis("Analogue side", &report.digital_dil_analysis);

    vpcm_log("Digital -> Analogue sample");
    vpcm_log_data_sample(report.down_data_in_sample,
                         report.sample_down_data_len,
                         report.down_pcm_tx_sample,
                         VPCM_V90_SAMPLE_PCM_LEN,
                         report.down_pcm_rx_sample,
                         VPCM_V90_SAMPLE_PCM_LEN,
                         report.down_data_out_sample,
                         report.sample_down_data_len);
    vpcm_log("Analogue -> Digital sample");
    vpcm_log_data_sample(report.up_data_in_sample,
                         report.sample_up_data_len,
                         report.up_pcm_tx_sample,
                         VPCM_V90_SAMPLE_PCM_LEN,
                         report.up_pcm_rx_sample,
                         VPCM_V90_SAMPLE_PCM_LEN,
                         report.up_data_out_sample,
                         report.sample_up_data_len);

    vpcm_format_rate(down_rate_buf, sizeof(down_rate_buf), report.cp_down_ack.drn);
    vpcm_format_rate(up_rate_buf, sizeof(up_rate_buf), report.cp_up_ack.drn);
    vpcm_log("PASS: V.90/V.92 startup contract path (%s, %s, data_seconds=%d, digital->analogue=%s, analogue->digital=%s%s)",
             vpcm_law_to_str(law),
             path_label,
             report.data_seconds,
             down_rate_buf,
             up_rate_buf,
             echo_limited ? ", echo-adapted" : "");
    vpcm_log_session_sequence_footer();
    return true;
}

static bool test_v91_startup_to_data_robbed_bit(v91_law_t law)
{
    static const struct {
        bool transparent;
        const char *mode_label;
    } cases[] = {
        {false, "non-transparent"},
        {true,  "transparent"},
    };
    enum { NOMINAL_10S_FRAMES = 13328 };
    v91_dil_desc_t default_dil;
    int i;

    vpcm_log("Test: V.91 startup -> data over robbed-bit signalling (%s)", vpcm_law_to_str(law));
    v91_default_dil_init(&default_dil);

    for (i = 0; i < (int) (sizeof(cases)/sizeof(cases[0])); i++) {
        v91_state_t caller;
        v91_state_t answerer;
        v91_info_frame_t caller_info;
        v91_info_frame_t answerer_info;
        v91_info_frame_t rx_info;
        vpcm_cp_frame_t cp_offer;
        vpcm_cp_frame_t cp_ack;
        vpcm_cp_frame_t cp_rx;
        uint8_t transport_buf[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
        uint8_t startup_buf[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
        uint8_t scr_buf[18];
        uint8_t cp_buf[VPCM_CP_MAX_BITS];
        uint8_t es_buf[V91_ES_SYMBOLS];
        uint8_t b1_buf[V91_B1_SYMBOLS];
        uint8_t *data_in;
        uint8_t *data_out;
        uint8_t *pcm_tx;
        uint8_t *pcm_rx;
        int startup_len;
        int cp_len;
        int total_bits;
        int total_bytes;
        int total_codewords;
        int produced;
        int consumed;
        int mismatch_at;
        int sample_len;

        v91_init(&caller, law, V91_MODE_TRANSPARENT);
        v91_init(&answerer, law, V91_MODE_TRANSPARENT);

        memset(&caller_info, 0, sizeof(caller_info));
        caller_info.request_default_dil = true;
        caller_info.tx_uses_alaw = (law == V91_LAW_ALAW);
        caller_info.power_measured_after_digital_impairments = true;
        caller_info.request_transparent_mode = cases[i].transparent;
        caller_info.cleardown_if_transparent_denied = cases[i].transparent;

        memset(&answerer_info, 0, sizeof(answerer_info));
        answerer_info.request_default_dil = true;
        answerer_info.tx_uses_alaw = (law == V91_LAW_ALAW);
        answerer_info.power_measured_after_digital_impairments = true;
        answerer_info.request_transparent_mode = cases[i].transparent;
        answerer_info.cleardown_if_transparent_denied = cases[i].transparent;

        if (v91_tx_info_codewords(&caller, transport_buf, (int) sizeof(transport_buf), &caller_info) != V91_INFO_SYMBOLS) {
            fprintf(stderr, "robbed-bit startup caller INFO tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, transport_buf, V91_INFO_SYMBOLS);
        if (!v91_rx_info_codewords(&answerer, transport_buf, V91_INFO_SYMBOLS, &rx_info)) {
            fprintf(stderr, "robbed-bit startup caller->answerer INFO rx failed\n");
            return false;
        }

        if (v91_tx_info_codewords(&answerer, transport_buf, (int) sizeof(transport_buf), &answerer_info) != V91_INFO_SYMBOLS) {
            fprintf(stderr, "robbed-bit startup answerer INFO tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, transport_buf, V91_INFO_SYMBOLS);
        if (!v91_rx_info_codewords(&caller, transport_buf, V91_INFO_SYMBOLS, &rx_info)) {
            fprintf(stderr, "robbed-bit startup answerer->caller INFO rx failed\n");
            return false;
        }

        startup_len = v91_tx_startup_dil_sequence_codewords(&caller,
                                                            startup_buf,
                                                            (int) sizeof(startup_buf),
                                                            &default_dil,
                                                            NULL);
        if (startup_len <= 0) {
            fprintf(stderr, "robbed-bit startup caller DIL sequence failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, startup_buf, startup_len);

        startup_len = v91_tx_startup_dil_sequence_codewords(&answerer,
                                                            startup_buf,
                                                            (int) sizeof(startup_buf),
                                                            &default_dil,
                                                            NULL);
        if (startup_len <= 0) {
            fprintf(stderr, "robbed-bit startup answerer DIL sequence failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, startup_buf, startup_len);

        if (v91_tx_scr_codewords(&caller, scr_buf, (int) sizeof(scr_buf), 18) != 18) {
            fprintf(stderr, "robbed-bit startup caller SCR tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, scr_buf, 18);
        if (!v91_rx_scr_codewords(&answerer, transport_buf, 18, false)) {
            fprintf(stderr, "robbed-bit startup caller SCR rx failed\n");
            return false;
        }

        if (v91_tx_scr_codewords(&answerer, scr_buf, (int) sizeof(scr_buf), 18) != 18) {
            fprintf(stderr, "robbed-bit startup answerer SCR tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, scr_buf, 18);
        if (!v91_rx_scr_codewords(&caller, transport_buf, 18, false)) {
            fprintf(stderr, "robbed-bit startup answerer SCR rx failed\n");
            return false;
        }

        vpcm_cp_init(&cp_offer);
        cp_offer.transparent_mode_granted = cases[i].transparent;
        cp_offer.v90_compatibility = true;
        cp_offer.drn = 28;
        cp_offer.acknowledge = false;
        cp_offer.constellation_count = 1;
        memset(cp_offer.dfi, 0, sizeof(cp_offer.dfi));
        vpcm_cp_enable_all_ucodes(cp_offer.masks[0]);

        cp_len = v91_tx_cp_codewords(&caller, cp_buf, (int) sizeof(cp_buf), &cp_offer, true);
        if (cp_len <= 0) {
            fprintf(stderr, "robbed-bit startup caller CP tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, cp_buf, cp_len);
        if (!v91_rx_cp_codewords(&answerer, transport_buf, cp_len, &cp_rx, true)
            || !vpcm_cp_frames_equal(&cp_offer, &cp_rx)) {
            fprintf(stderr, "robbed-bit startup caller CP rx failed\n");
            return false;
        }

        cp_ack = cp_offer;
        cp_ack.acknowledge = true;
        cp_len = v91_tx_cp_codewords(&answerer, cp_buf, (int) sizeof(cp_buf), &cp_ack, true);
        if (cp_len <= 0) {
            fprintf(stderr, "robbed-bit startup answerer CP tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, cp_buf, cp_len);
        if (!v91_rx_cp_codewords(&caller, transport_buf, cp_len, &cp_rx, true)
            || !vpcm_cp_frames_equal(&cp_ack, &cp_rx)) {
            fprintf(stderr, "robbed-bit startup answerer CP rx failed\n");
            return false;
        }

        if (v91_tx_es_codewords(&caller, es_buf, (int) sizeof(es_buf)) != V91_ES_SYMBOLS) {
            fprintf(stderr, "robbed-bit startup caller Es tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, es_buf, V91_ES_SYMBOLS);
        if (!v91_rx_es_codewords(&answerer, transport_buf, V91_ES_SYMBOLS, true)) {
            fprintf(stderr, "robbed-bit startup caller Es rx failed\n");
            return false;
        }

        if (v91_tx_b1_codewords(&caller, b1_buf, (int) sizeof(b1_buf), &cp_ack) != V91_B1_SYMBOLS) {
            fprintf(stderr, "robbed-bit startup caller B1 tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, b1_buf, V91_B1_SYMBOLS);
        /* B1 is real scrambled ones now (7.1), so an unrestricted constellation
           does not survive LSB robbing; the drn=28 payload check below is the
           assertion of record. */
        (void) v91_rx_b1_codewords(&answerer, transport_buf, V91_B1_SYMBOLS, &cp_ack);

        if (v91_tx_es_codewords(&answerer, es_buf, (int) sizeof(es_buf)) != V91_ES_SYMBOLS) {
            fprintf(stderr, "robbed-bit startup answerer Es tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, es_buf, V91_ES_SYMBOLS);
        if (!v91_rx_es_codewords(&caller, transport_buf, V91_ES_SYMBOLS, true)) {
            fprintf(stderr, "robbed-bit startup answerer Es rx failed\n");
            return false;
        }

        if (v91_tx_b1_codewords(&answerer, b1_buf, (int) sizeof(b1_buf), &cp_ack) != V91_B1_SYMBOLS) {
            fprintf(stderr, "robbed-bit startup answerer B1 tx failed\n");
            return false;
        }
        vpcm_transport_robbed_bit_codewords(transport_buf, b1_buf, V91_B1_SYMBOLS);
        /* B1 is real scrambled ones now (7.1), so an unrestricted constellation
           does not survive LSB robbing; the drn=28 payload check below is the
           assertion of record. */
        (void) v91_rx_b1_codewords(&caller, transport_buf, V91_B1_SYMBOLS, &cp_ack);

        if (!v91_activate_data_mode(&caller, &cp_ack) || !v91_activate_data_mode(&answerer, &cp_ack)) {
            fprintf(stderr, "robbed-bit startup data-mode activation failed\n");
            return false;
        }

        total_bits = NOMINAL_10S_FRAMES * (28 + 20);
        total_bytes = total_bits / 8;
        total_codewords = NOMINAL_10S_FRAMES * VPCM_CP_FRAME_INTERVALS;
        data_in = (uint8_t *) malloc((size_t) total_bytes);
        data_out = (uint8_t *) malloc((size_t) total_bytes);
        pcm_tx = (uint8_t *) malloc((size_t) total_codewords);
        pcm_rx = (uint8_t *) malloc((size_t) total_codewords);
        if (!data_in || !data_out || !pcm_tx || !pcm_rx) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            free(pcm_rx);
            fprintf(stderr, "allocation failure in robbed-bit startup->data test\n");
            return false;
        }

        fill_pattern(data_in, total_bytes, 0x91570000U ^ ((uint32_t) law << 8) ^ (uint32_t) i);
        memset(data_out, 0, (size_t) total_bytes);
        produced = v91_tx_codewords(&caller, pcm_tx, total_codewords, data_in, total_bytes);
        if (produced != total_codewords) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            free(pcm_rx);
            fprintf(stderr, "robbed-bit startup->data tx length mismatch\n");
            return false;
        }

        vpcm_transport_robbed_bit_codewords(pcm_rx, pcm_tx, produced);
        consumed = v91_rx_codewords(&answerer, data_out, total_bytes, pcm_rx, produced);
        mismatch_at = (consumed < total_bytes) ? consumed : first_mismatch_index(data_in, data_out, total_bytes);
        if (mismatch_at < 0) {
            free(data_in);
            free(data_out);
            free(pcm_tx);
            free(pcm_rx);
            fprintf(stderr,
                    "robbed-bit startup->data unexpectedly preserved drn=28 %s payload\n",
                    cases[i].mode_label);
            return false;
        }

        sample_len = 6;
        if (sample_len > total_bytes)
            sample_len = total_bytes;
        vpcm_log_data_sample(data_in,
                             sample_len,
                             pcm_tx,
                             6,
                             pcm_rx,
                             6,
                             data_out,
                             (consumed < sample_len) ? consumed : sample_len);
        vpcm_log("PASS: startup -> data over robbed-bit signalling degrades %s drn=28 as expected (%s, first mismatch at byte %d)",
                 cases[i].mode_label,
                 vpcm_law_to_str(law),
                 mismatch_at);

        free(data_in);
        free(data_out);
        free(pcm_tx);
        free(pcm_rx);
    }

    vpcm_log("PASS: V.91 startup -> data over robbed-bit signalling (%s)", vpcm_law_to_str(law));
    return true;
}

/* V.91 8.3-8.5: actual bearer-clock deadlines, without a forced escape
 * hook or wall-clock sleeps. Rows also model an independent subsequent call. */
static bool test_v91_training_deadlines(void)
{
    static const struct {
        int64_t elapsed;
        bool ack, b1, retrain;
        v91_training_timeout_t expected;
    } cases[] = {
        { -624, false, false, false, V91_TRAINING_WAIT }, /* silence + Ez */
        { 0, false, false, false, V91_TRAINING_WAIT },
        { 11999, false, false, false, V91_TRAINING_WAIT },
        { 12000, false, false, false, V91_TRAINING_INFO_TIMEOUT },
        { 12001, false, false, false, V91_TRAINING_INFO_TIMEOUT },
        { 12000, true, false, false, V91_TRAINING_WAIT },
        { 79999, true, false, false, V91_TRAINING_WAIT },
        { 80000, true, false, false, V91_TRAINING_B1_TIMEOUT },
        { 80001, true, false, false, V91_TRAINING_B1_TIMEOUT },
        { 80000, false, false, false, V91_TRAINING_INFO_TIMEOUT },
        { 80000, true, true, false, V91_TRAINING_WAIT },
        { INT64_C(1) << 40, true, true, false, V91_TRAINING_WAIT },
        { 0, false, false, true, V91_TRAINING_WAIT },
        { 12000, false, false, true, V91_TRAINING_WAIT },
        { 79999, false, false, true, V91_TRAINING_WAIT },
        { 80000, false, false, true, V91_TRAINING_RETRAIN_TIMEOUT },
        { 80001, true, false, true, V91_TRAINING_RETRAIN_TIMEOUT },
        /* Receiving B1 alone does not complete both directions of a retrain. */
        { 80000, true, true, true, V91_TRAINING_RETRAIN_TIMEOUT },
        { INT64_C(1) << 40, true, false, true, V91_TRAINING_RETRAIN_TIMEOUT },
        { 0, false, false, false, V91_TRAINING_WAIT },
        { 12000, true, false, false, V91_TRAINING_WAIT },
        { 80000, true, false, false, V91_TRAINING_B1_TIMEOUT },
    };

    vpcm_log("Test: V.91 training deadlines");
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
        v91_training_timeout_t got = v91_training_timeout(
            cases[i].elapsed, cases[i].ack, cases[i].b1, cases[i].retrain);
        if (got != cases[i].expected) {
            fprintf(stderr, "V.91 deadline case %zu: got %d expected %d\n",
                    i, (int) got, (int) cases[i].expected);
            return false;
        }
    }
    vpcm_log("PASS: V.91 training deadlines");
    return true;
}

/* V.91 6.3 / 6.3.9: preserve primary and control-channel state when the
 * caller must retry a codeword block with a larger output buffer. */
static bool test_v91_rx_capacity(v91_law_t law)
{
    vpcm_log("Test: V.91 receive capacity (%s)", vpcm_law_to_str(law));
    for (int drn = 1; drn <= 28; drn++) {
        for (int cc = 0; cc <= 1; cc++) {
            for (int wrap = 0; wrap <= 1; wrap++) {
                vpcm_cp_frame_t cp;
                v91_state_t tx, rx, saved;
                uint8_t in[65 * 6], out[65 * 6], cw[65 * 6];
                int offset = 0;
                int decoded = 0;

                vpcm_cp_init(&cp);
                cp.drn = (uint8_t) drn;
                cp.constellation_count = 1;
                vpcm_cp_enable_all_ucodes(cp.masks[0]);
                v91_init(&tx, law, V91_MODE_TRANSPARENT);
                v91_init(&rx, law, V91_MODE_TRANSPARENT);
                if (!v91_activate_data_mode(&tx, &cp)
                    || !v91_activate_data_mode(&rx, &cp))
                    return false;
                v91_set_control_channel(&tx, cc != 0, false);
                v91_set_control_channel(&rx, false, cc != 0);
                tx.tx_frame_index = rx.rx_frame_index = wrap ? UINT32_MAX - 31U : 0;
                fill_pattern(in, (int) sizeof(in), 0x91CA0000U + (uint32_t) drn);
                /* The second block tests residual bits and a nonzero CC phase. */
                for (int chunk = 0; chunk < 2; chunk++) {
                    int frames = chunk ? 64 : 1;
                    int bits = rx.rx_bit_count;
                    int need = v91_tx_bytes_for_frames(&tx, frames);
                    int expected;
                    for (int f = 0; f < frames; f++) {
                        uint32_t index = rx.rx_frame_index + (uint32_t) f;
                        bits += drn + 20 - ((cc && index % 64 == 0) ? 6 : 0);
                    }
                    expected = bits / 8;
                    if (v91_tx_codewords(&tx, cw, frames * 6, in + offset, need)
                        != frames * 6)
                        return false;
                    memcpy(&saved, &rx, sizeof(saved));
                    memset(out, 0xA5, sizeof(out));
                    if (v91_rx_codewords(&rx, out, expected - 1, cw, frames * 6) != 0
                        || memcmp(&saved, &rx, sizeof(rx)) != 0) {
                        fprintf(stderr, "V.91 short RX buffer consumed state (drn=%d cc=%d wrap=%d)\n",
                                drn, cc, wrap);
                        return false;
                    }
                    for (int i = 0; i < (int) sizeof(out); i++)
                        if (out[i] != 0xA5)
                            return false;
                    if (v91_rx_codewords(&rx, out, expected, cw, frames * 6) != expected
                        || memcmp(out, in + decoded, (size_t) expected) != 0) {
                        fprintf(stderr, "V.91 RX capacity retry failed (drn=%d cc=%d wrap=%d)\n",
                                drn, cc, wrap);
                        return false;
                    }
                    offset += need;
                    decoded += expected;
                }
            }
        }
    }
    vpcm_log("PASS: V.91 receive capacity (%s)", vpcm_law_to_str(law));
    return true;
}

/* V.91 6.3.9 / 6.4: control channel carried in the sign bits of every 64th
 * data frame.  Primary data must still round-trip byte-exact (K user bits in
 * those frames), the 96-bit sequence must verify (slip pattern + CRC), and
 * cleardown / retrain / secondary bits must arrive. */
static bool test_v91_control_channel(v91_law_t law)
{
    enum { FRAMES = 64 * 16 * 3 };
    vpcm_cp_frame_t cp;
    v91_state_t tx;
    v91_state_t rx;
    uint8_t cw[FRAMES * 6];
    uint8_t in[FRAMES * 7];
    uint8_t out[FRAMES * 7];
    uint8_t secondary[54];
    int need;
    int produced;
    int got;
    int pass;

    vpcm_log("Test: V.91 control channel (%s)", vpcm_law_to_str(law));
    vpcm_cp_init(&cp);
    cp.drn = 19;
    cp.constellation_count = 1;
    vpcm_cp_enable_all_ucodes(cp.masks[0]);
    for (int i = 0; i < 54; i++)
        secondary[i] = (uint8_t) ((i * 7 + 3) & 1);

    for (pass = 0; pass < 2; pass++) {
        v91_init(&tx, law, V91_MODE_TRANSPARENT);
        v91_init(&rx, law, V91_MODE_TRANSPARENT);
        if (!v91_activate_data_mode(&tx, &cp) || !v91_activate_data_mode(&rx, &cp)) {
            fprintf(stderr, "V.91 CC data-mode activation failed\n");
            return false;
        }
        v91_set_control_channel(&tx, true, false);
        v91_set_control_channel(&rx, false, true);
        v91_cc_set_secondary(&tx, secondary);
        if (pass == 1) {
            v91_cc_request_cleardown(&tx);
            v91_cc_request_retrain(&tx);
        }
        fill_pattern(in, (int) sizeof(in), 0x91CC0000U + (uint32_t) pass);
        need = v91_tx_bytes_for_frames(&tx, FRAMES);
        if (need <= 0 || need > (int) sizeof(in)) {
            fprintf(stderr, "V.91 CC byte need %d out of range\n", need);
            return false;
        }
        /* 3 sequences of 16 control frames each use 3 * 16 * 6 fewer sign bits. */
        produced = v91_tx_codewords(&tx, cw, (int) sizeof(cw), in, need);
        if (produced != FRAMES * 6) {
            fprintf(stderr, "V.91 CC tx produced %d of %d\n", produced, FRAMES * 6);
            return false;
        }
        got = v91_rx_codewords(&rx, out, (int) sizeof(out), cw, produced);
        if (got != need - 0 && got != need - 1) {
            fprintf(stderr, "V.91 CC rx returned %d bytes, sent %d\n", got, need);
            return false;
        }
        if (memcmp(in, out, (size_t) got) != 0) {
            fprintf(stderr, "V.91 CC primary data mismatch at byte %d\n",
                    first_mismatch_index(in, out, got));
            return false;
        }
        if (rx.cc_rx_sequences_ok != 3 || rx.cc_rx_crc_errors || rx.cc_rx_pattern_errors) {
            fprintf(stderr, "V.91 CC sequences ok=%u crc=%u pattern=%u (want 3/0/0)\n",
                    rx.cc_rx_sequences_ok, rx.cc_rx_crc_errors, rx.cc_rx_pattern_errors);
            return false;
        }
        if (rx.cc_rx_cleardown != (pass == 1) || rx.cc_rx_retrain != (pass == 1)
            || memcmp(rx.cc_rx_secondary, secondary, 54) != 0) {
            fprintf(stderr, "V.91 CC flags/secondary wrong (cleardown=%d retrain=%d)\n",
                    rx.cc_rx_cleardown, rx.cc_rx_retrain);
            return false;
        }
    }

    /* Slip: dropping one codeword shifts the frame grid, so the next control
     * sequences fail the slip pattern and the receiver flags it. */
    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    v91_init(&rx, law, V91_MODE_TRANSPARENT);
    (void) v91_activate_data_mode(&tx, &cp);
    (void) v91_activate_data_mode(&rx, &cp);
    v91_set_control_channel(&tx, true, false);
    v91_set_control_channel(&rx, false, true);
    need = v91_tx_bytes_for_frames(&tx, FRAMES);
    produced = v91_tx_codewords(&tx, cw, (int) sizeof(cw), in, need);
    (void) v91_rx_codewords(&rx, out, (int) sizeof(out), cw, 64 * 6 * 2);
    memmove(cw + 64 * 6 * 2, cw + 64 * 6 * 2 + 1, (size_t) (produced - 64 * 6 * 2 - 1));
    got = v91_rx_codewords(&rx, out, (int) sizeof(out), cw + 64 * 6 * 2,
                           produced - 64 * 6 * 2 - 6);
    /* With a sparse CP a shifted frame usually fails to demap at all (the
     * residue no longer fits the constellations); with a full CP it decodes to
     * garbage and the control sequence exposes it.  Either way it is seen. */
    if (got >= need - (64 * 6 * 2 / 6) * (cp.drn + 20) / 8
        && !v91_cc_slip_suspected(&rx)
        && rx.cc_rx_pattern_errors + rx.cc_rx_crc_errors == 0) {
        fprintf(stderr, "V.91 CC did not notice a one-codeword slip\n");
        return false;
    }

    vpcm_log("PASS: V.91 control channel (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v91_startup_to_data_robbed_bit_safe_rate(v91_law_t law)
{
    enum { NOMINAL_10S_FRAMES = 13328 };
    v91_dil_desc_t robbed_bit_dil;
    v91_dil_analysis_t dil_analysis;
    v91_state_t caller;
    v91_state_t answerer;
    v91_info_frame_t caller_info;
    v91_info_frame_t answerer_info;
    v91_info_frame_t rx_info;
    vpcm_cp_frame_t cp_offer;
    vpcm_cp_frame_t cp_ack;
    vpcm_cp_frame_t cp_rx;
    uint8_t transport_buf[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
    uint8_t startup_buf[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
    uint8_t scr_buf[18];
    uint8_t cp_buf[VPCM_CP_MAX_BITS];
    uint8_t es_buf[V91_ES_SYMBOLS];
    uint8_t b1_buf[V91_B1_SYMBOLS];
    uint8_t *data_in;
    uint8_t *data_out;
    uint8_t *pcm_tx;
    uint8_t *pcm_rx;
    char rate_buf[64];
    uint8_t drn;
    int startup_len;
    int cp_len;
    int total_bits;
    int total_bytes;
    int total_codewords;
    int produced;
    int consumed;
    int sample_len;

    vpcm_log("Test: V.91 startup -> data over robbed-bit signalling (%s, safe rate)", vpcm_law_to_str(law));
    vpcm_init_robbed_bit_dil_profile(&robbed_bit_dil);
    v91_init(&caller, law, V91_MODE_TRANSPARENT);
    v91_init(&answerer, law, V91_MODE_TRANSPARENT);
    vpcm_log_session_sequence_header("Caller", "Answerer");

    memset(&caller_info, 0, sizeof(caller_info));
    caller_info.request_default_dil = true;
    caller_info.tx_uses_alaw = (law == V91_LAW_ALAW);
    caller_info.power_measured_after_digital_impairments = true;

    memset(&answerer_info, 0, sizeof(answerer_info));
    answerer_info.request_default_dil = true;
    answerer_info.tx_uses_alaw = (law == V91_LAW_ALAW);
    answerer_info.power_measured_after_digital_impairments = true;

    if (v91_tx_info_codewords(&caller, transport_buf, (int) sizeof(transport_buf), &caller_info) != V91_INFO_SYMBOLS) {
        fprintf(stderr, "robbed-bit safe-rate caller INFO tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, transport_buf, V91_INFO_SYMBOLS);
    if (!v91_rx_info_codewords(&answerer, transport_buf, V91_INFO_SYMBOLS, &rx_info)) {
        fprintf(stderr, "robbed-bit safe-rate caller->answerer INFO rx failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("INFO TX", "waiting for INFO'", "INFO RX", "waiting for INFO'");
    vpcm_maybe_log_info_session_diag(&caller, &caller_info, transport_buf, V91_INFO_SYMBOLS, "Caller -> Answerer");

    if (v91_tx_info_codewords(&answerer, transport_buf, (int) sizeof(transport_buf), &answerer_info) != V91_INFO_SYMBOLS) {
        fprintf(stderr, "robbed-bit safe-rate answerer INFO tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, transport_buf, V91_INFO_SYMBOLS);
    if (!v91_rx_info_codewords(&caller, transport_buf, V91_INFO_SYMBOLS, &rx_info)) {
        fprintf(stderr, "robbed-bit safe-rate answerer->caller INFO rx failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("INFO' RX", "INFO' RX", "waiting for DIL", "INFO' TX");
    vpcm_maybe_log_info_session_diag(&answerer, &answerer_info, transport_buf, V91_INFO_SYMBOLS, "Answerer -> Caller");

    startup_len = v91_tx_startup_dil_sequence_codewords(&caller,
                                                        startup_buf,
                                                        (int) sizeof(startup_buf),
                                                        &robbed_bit_dil,
                                                        NULL);
    if (startup_len <= 0) {
        fprintf(stderr, "robbed-bit safe-rate caller DIL sequence failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, startup_buf, startup_len);
    if (!v91_note_received_dil(&answerer, &robbed_bit_dil, &dil_analysis)) {
        fprintf(stderr, "robbed-bit safe-rate answerer DIL analysis failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("DIL TX", "waiting for DIL", "DIL RX/analyse", "waiting for DIL");
    vpcm_log_dil_analysis("Analogue side", &dil_analysis);
    drn = dil_analysis.recommended_downstream_drn;
    if (!dil_analysis.robbed_bit_limited || drn != vpcm_cp_recommended_robbed_bit_drn()) {
        fprintf(stderr, "robbed-bit safe-rate DIL analysis selected drn=%u expected=%u\n",
                drn, vpcm_cp_recommended_robbed_bit_drn());
        return false;
    }

    startup_len = v91_tx_startup_dil_sequence_codewords(&answerer,
                                                        startup_buf,
                                                        (int) sizeof(startup_buf),
                                                        &robbed_bit_dil,
                                                        NULL);
    if (startup_len <= 0) {
        fprintf(stderr, "robbed-bit safe-rate answerer DIL sequence failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, startup_buf, startup_len);
    if (!v91_note_received_dil(&caller, &robbed_bit_dil, NULL)) {
        fprintf(stderr, "robbed-bit safe-rate caller DIL tracking failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("DIL RX", "DIL RX/track", "waiting for SCR", "DIL TX");

    if (v91_tx_scr_codewords(&caller, scr_buf, (int) sizeof(scr_buf), 18) != 18) {
        fprintf(stderr, "robbed-bit safe-rate caller SCR tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, scr_buf, 18);
    if (!v91_rx_scr_codewords(&answerer, transport_buf, 18, false)) {
        fprintf(stderr, "robbed-bit safe-rate caller SCR rx failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("SCR TX", "waiting for SCR", "SCR RX", "waiting for SCR");

    if (v91_tx_scr_codewords(&answerer, scr_buf, (int) sizeof(scr_buf), 18) != 18) {
        fprintf(stderr, "robbed-bit safe-rate answerer SCR tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, scr_buf, 18);
    if (!v91_rx_scr_codewords(&caller, transport_buf, 18, false)) {
        fprintf(stderr, "robbed-bit safe-rate answerer SCR rx failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("SCR RX", "SCR RX", "waiting for CP", "SCR TX");

    vpcm_cp_init_robbed_bit_safe_profile(&cp_offer, drn, false);

    cp_len = v91_tx_cp_codewords(&caller, cp_buf, (int) sizeof(cp_buf), &cp_offer, true);
    if (cp_len <= 0) {
        fprintf(stderr, "robbed-bit safe-rate caller CP tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, cp_buf, cp_len);
    if (!v91_rx_cp_codewords(&answerer, transport_buf, cp_len, &cp_rx, true)
        || !vpcm_cp_frames_equal(&cp_offer, &cp_rx)) {
        fprintf(stderr, "robbed-bit safe-rate caller CP rx failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("CP TX", "waiting for CP'", "CP RX", "waiting for CP'");
    vpcm_maybe_log_cp_session_diag(&cp_offer, transport_buf, cp_len, "Caller -> Answerer");

    cp_ack = cp_offer;
    cp_ack.acknowledge = true;
    cp_len = v91_tx_cp_codewords(&answerer, cp_buf, (int) sizeof(cp_buf), &cp_ack, true);
    if (cp_len <= 0) {
        fprintf(stderr, "robbed-bit safe-rate answerer CP tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, cp_buf, cp_len);
    if (!v91_rx_cp_codewords(&caller, transport_buf, cp_len, &cp_rx, true)
        || !vpcm_cp_frames_equal(&cp_ack, &cp_rx)) {
        fprintf(stderr, "robbed-bit safe-rate answerer CP rx failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("CP' RX", "CP' RX", "waiting for Es/B1", "CP' TX");

    if (v91_tx_es_codewords(&caller, es_buf, (int) sizeof(es_buf)) != V91_ES_SYMBOLS) {
        fprintf(stderr, "robbed-bit safe-rate caller Es tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, es_buf, V91_ES_SYMBOLS);
    if (!v91_rx_es_codewords(&answerer, transport_buf, V91_ES_SYMBOLS, true)) {
        fprintf(stderr, "robbed-bit safe-rate caller Es rx failed\n");
        return false;
    }

    if (v91_tx_b1_codewords(&caller, b1_buf, (int) sizeof(b1_buf), &cp_ack) != V91_B1_SYMBOLS) {
        fprintf(stderr, "robbed-bit safe-rate caller B1 tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, b1_buf, V91_B1_SYMBOLS);
    if (!v91_rx_b1_codewords(&answerer, transport_buf, V91_B1_SYMBOLS, &cp_ack)) {
        fprintf(stderr, "robbed-bit safe-rate caller B1 rx failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("Es/B1 TX", "waiting for Es/B1", "Es/B1 RX", "waiting for Es/B1");

    if (v91_tx_es_codewords(&answerer, es_buf, (int) sizeof(es_buf)) != V91_ES_SYMBOLS) {
        fprintf(stderr, "robbed-bit safe-rate answerer Es tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, es_buf, V91_ES_SYMBOLS);
    if (!v91_rx_es_codewords(&caller, transport_buf, V91_ES_SYMBOLS, true)) {
        fprintf(stderr, "robbed-bit safe-rate answerer Es rx failed\n");
        return false;
    }

    if (v91_tx_b1_codewords(&answerer, b1_buf, (int) sizeof(b1_buf), &cp_ack) != V91_B1_SYMBOLS) {
        fprintf(stderr, "robbed-bit safe-rate answerer B1 tx failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(transport_buf, b1_buf, V91_B1_SYMBOLS);
    if (!v91_rx_b1_codewords(&caller, transport_buf, V91_B1_SYMBOLS, &cp_ack)) {
        fprintf(stderr, "robbed-bit safe-rate answerer B1 rx failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("waiting for DATA", "Es/B1 RX", "waiting for DATA", "Es/B1 TX");

    if (!v91_activate_data_mode(&caller, &cp_ack) || !v91_activate_data_mode(&answerer, &cp_ack)) {
        fprintf(stderr, "robbed-bit safe-rate data-mode activation failed\n");
        return false;
    }
    vpcm_log_session_sequence_row("DATA TX", "waiting for DATA", "DATA RX", "waiting for DATA");

    total_bits = NOMINAL_10S_FRAMES * ((int) drn + 20);
    total_bytes = total_bits / 8;
    total_codewords = NOMINAL_10S_FRAMES * VPCM_CP_FRAME_INTERVALS;
    data_in = (uint8_t *) malloc((size_t) total_bytes);
    data_out = (uint8_t *) malloc((size_t) total_bytes);
    pcm_tx = (uint8_t *) malloc((size_t) total_codewords);
    pcm_rx = (uint8_t *) malloc((size_t) total_codewords);
    if (!data_in || !data_out || !pcm_tx || !pcm_rx) {
        free(data_in);
        free(data_out);
        free(pcm_tx);
        free(pcm_rx);
        fprintf(stderr, "allocation failure in robbed-bit safe-rate test\n");
        return false;
    }

    fill_pattern(data_in, total_bytes, 0x91560000U ^ ((uint32_t) law << 8));
    memset(data_out, 0, (size_t) total_bytes);
    produced = v91_tx_codewords(&caller, pcm_tx, total_codewords, data_in, total_bytes);
    if (produced != total_codewords) {
        free(data_in);
        free(data_out);
        free(pcm_tx);
        free(pcm_rx);
        fprintf(stderr, "robbed-bit safe-rate tx length mismatch\n");
        return false;
    }

    vpcm_transport_robbed_bit_codewords(pcm_rx, pcm_tx, produced);
    consumed = v91_rx_codewords(&answerer, data_out, total_bytes, pcm_rx, produced);
    if (consumed != total_bytes) {
        free(data_in);
        free(data_out);
        free(pcm_tx);
        free(pcm_rx);
        fprintf(stderr, "robbed-bit safe-rate rx length mismatch: %d/%d\n", consumed, total_bytes);
        return false;
    }
    if (!expect_equal("V.91 robbed-bit safe-rate data", data_in, data_out, total_bytes)) {
        sample_len = 12;
        if (sample_len > total_bytes)
            sample_len = total_bytes;
        vpcm_log_data_sample(data_in,
                             sample_len,
                             pcm_tx,
                             12,
                             pcm_rx,
                             12,
                             data_out,
                             sample_len);
        free(data_in);
        free(data_out);
        free(pcm_tx);
        free(pcm_rx);
        return false;
    }

    sample_len = 6;
    if (sample_len > total_bytes)
        sample_len = total_bytes;
    vpcm_log_data_sample(data_in,
                         sample_len,
                         pcm_tx,
                         6,
                         pcm_rx,
                         6,
                         data_out,
                         sample_len);
    vpcm_format_rate(rate_buf, sizeof(rate_buf), drn);
    vpcm_log("PASS: startup -> data over robbed-bit signalling holds at safe rate (%s, drn=%u, rate=%s, ceiling=%.2f bps)",
             vpcm_law_to_str(law),
             drn,
             rate_buf,
             vpcm_cp_robbed_bit_ceiling_bps());
    vpcm_log_session_sequence_footer();

    free(data_in);
    free(data_out);
    free(pcm_tx);
    free(pcm_rx);
    return true;
}

static void fill_pattern(uint8_t *buf, int len, uint32_t seed)
{
    int i;

    for (i = 0; i < len; i++)
        buf[i] = (uint8_t) prng_next(&seed);
}

static void vpcm_bytes_to_hex(char *out, size_t out_len, const uint8_t *buf, int len)
{
    int i;
    size_t pos;

    if (out_len == 0)
        return;
    pos = 0;
    for (i = 0; i < len && pos + 3 < out_len; i++) {
        pos += (size_t) snprintf(out + pos, out_len - pos, "%02X", buf[i]);
        if (i + 1 < len && pos + 1 < out_len)
            out[pos++] = ' ';
    }
    out[pos] = '\0';
}

static uint64_t vpcm_count_bit_errors(const uint8_t *a, const uint8_t *b, int len)
{
    uint64_t total;
    int i;

    total = 0;
    for (i = 0; i < len; i++) {
        uint8_t x;

        x = (uint8_t) (a[i] ^ b[i]);
#if defined(__GNUC__) || defined(__clang__)
        total += (uint64_t) __builtin_popcount((unsigned int) x);
#else
        while (x != 0) {
            x &= (uint8_t) (x - 1U);
            total++;
        }
#endif
    }
    return total;
}

static void vpcm_log_data_sample_named(const char *h1,
                                       const char *h2,
                                       const char *h3,
                                       const char *h4,
                                       const uint8_t *data_tx,
                                       int data_tx_len,
                                       const uint8_t *pcm_tx,
                                       int pcm_tx_len,
                                       const uint8_t *remote_pcm_rx,
                                       int remote_pcm_rx_len,
                                       const uint8_t *remote_data_rx,
                                       int remote_data_rx_len)
{
    char data_tx_hex[128];
    char pcm_tx_hex[128];
    char remote_pcm_hex[128];
    char remote_data_hex[128];

    vpcm_bytes_to_hex(data_tx_hex, sizeof(data_tx_hex), data_tx, data_tx_len);
    vpcm_bytes_to_hex(pcm_tx_hex, sizeof(pcm_tx_hex), pcm_tx, pcm_tx_len);
    vpcm_bytes_to_hex(remote_pcm_hex, sizeof(remote_pcm_hex), remote_pcm_rx, remote_pcm_rx_len);
    vpcm_bytes_to_hex(remote_data_hex, sizeof(remote_data_hex), remote_data_rx, remote_data_rx_len);

    vpcm_log("+---------------------------+---------------------------+---------------------------+---------------------------+");
    vpcm_log("| %-25s | %-25s | %-25s | %-25s |", h1, h2, h3, h4);
    vpcm_log("+---------------------------+---------------------------+---------------------------+---------------------------+");
    vpcm_log("| %-25s | %-25s | %-25s | %-25s |",
             data_tx_hex, pcm_tx_hex, remote_pcm_hex, remote_data_hex);
    vpcm_log("+---------------------------+---------------------------+---------------------------+---------------------------+");
}

static void vpcm_log_data_sample(const uint8_t *data_tx,
                                 int data_tx_len,
                                 const uint8_t *pcm_tx,
                                 int pcm_tx_len,
                                 const uint8_t *remote_pcm_rx,
                                 int remote_pcm_rx_len,
                                 const uint8_t *remote_data_rx,
                                 int remote_data_rx_len)
{
    vpcm_log_data_sample_named("Data TX",
                               "PCM TX",
                               "Remote PCM RX",
                               "Remote Data RX",
                               data_tx,
                               data_tx_len,
                               pcm_tx,
                               pcm_tx_len,
                               remote_pcm_rx,
                               remote_pcm_rx_len,
                               remote_data_rx,
                               remote_data_rx_len);
}

static bool expect_equal(const char *label,
                         const uint8_t *expected,
                         const uint8_t *actual,
                         int len)
{
    int i;

    for (i = 0; i < len; i++) {
        if (expected[i] != actual[i]) {
            fprintf(stderr,
                    "%s mismatch at byte %d: expected 0x%02X got 0x%02X\n",
                    label, i, expected[i], actual[i]);
            return false;
        }
    }
    return true;
}

static uint8_t canonical_codeword(v91_law_t law, uint8_t codeword)
{
    return v91_linear_to_codeword(law, v91_codeword_to_linear(law, codeword));
}

static void vpcm_transport_linear(vpcm_channel_t channel,
                                  int16_t *dst,
                                  const int16_t *src,
                                  int len)
{
    int i;

    if (channel.mode != VPCM_PATH_ANALOG_G711) {
        fprintf(stderr, "linear transport requested on non-analog channel\n");
        abort();
    }

    for (i = 0; i < len; i++) {
        uint8_t codeword = v91_linear_to_codeword(channel.law, src[i]);
        dst[i] = v91_codeword_to_linear(channel.law, codeword);
    }
    vpcm_maybe_realtime_pace_samples(len);
}

static void vpcm_transport_codewords(vpcm_channel_t channel,
                                     uint8_t *dst,
                                     const uint8_t *src,
                                     int len)
{
    if (channel.mode != VPCM_PATH_PCM_G711) {
        fprintf(stderr, "codeword transport requested on non-PCM channel\n");
        abort();
    }

    memcpy(dst, src, (size_t) len);
    vpcm_maybe_realtime_pace_samples(len);
}

static void vpcm_transport_robbed_bit_codewords(uint8_t *dst,
                                                const uint8_t *src,
                                                int len)
{
    memcpy(dst, src, (size_t) len);
    vpcm_v91_rob_codewords(dst, len);
    vpcm_maybe_realtime_pace_samples(len);
}

static void vpcm_v8_result_handler(void *user_data, v8_parms_t *result)
{
    vpcm_v8_result_t *capture;

    capture = (vpcm_v8_result_t *) user_data;
    capture->seen = true;
    capture->result = *result;
}

static void init_v8_parms(v8_parms_t *parms,
                          bool calling_party,
                          int modulations,
                          int pcm_availability)
{
    int answer_tone;

    memset(parms, 0, sizeof(*parms));
    answer_tone = MODEM_CONNECT_TONES_ANSAM_PR;
    if (g_vpcm_transport_backend == VPCM_TRANSPORT_PJ_SIP) {
        /* On packetized SIP paths ANSam AM is frequently mangled/stripped.
           Prefer ANS/PR for robust in-call V.8 startup detection. */
        answer_tone = MODEM_CONNECT_TONES_ANS_PR;
    }
    parms->modem_connect_tone = calling_party ? MODEM_CONNECT_TONES_NONE
                                              : answer_tone;
    parms->send_ci = calling_party;
    parms->v92 = -1;
    parms->jm_cm.call_function = V8_CALL_V_SERIES;
    parms->jm_cm.modulations = modulations;
    parms->jm_cm.protocols = V8_PROTOCOL_NONE;
    parms->jm_cm.pstn_access = (pcm_availability != 0) ? V8_PSTN_ACCESS_DCE_ON_DIGITAL : 0;
    parms->jm_cm.pcm_modem_availability = pcm_availability;
    parms->jm_cm.nsf = -1;
    parms->jm_cm.t66 = -1;
}

static bool vpcm_v8_result_has_v91(const v8_parms_t *result)
{
    return result
        && (result->jm_cm.pcm_modem_availability & V8_PSTN_PCM_MODEM_V91) != 0
        && (result->jm_cm.pstn_access & V8_PSTN_ACCESS_DCE_ON_DIGITAL) != 0;
}

static void vpcm_encode_linear_chunk_to_g711(v91_law_t law,
                                             const int16_t *src,
                                             uint8_t *dst,
                                             int samples)
{
    int i;

    if (!src || !dst || samples <= 0)
        return;
    for (i = 0; i < samples; ++i)
        dst[i] = v91_linear_to_codeword(law, src[i]);
}

static uint8_t vpcm_call_silence_codeword(v91_law_t law)
{
    return v91_ucode_to_codeword(law, 0, true);
}

static bool vpcm_v90_record_call_duplex_g711(void *user_data,
                                             const uint8_t *digital_tx_codewords,
                                             const uint8_t *analogue_tx_codewords,
                                             int codeword_len)
{
    return vpcm_record_call_duplex_g711((vpcm_call_pair_t *) user_data,
                                        digital_tx_codewords,
                                        analogue_tx_codewords,
                                        codeword_len);
}

static bool vpcm_v90_record_call_simplex_g711(void *user_data,
                                              v91_law_t law,
                                              bool digital_to_analogue,
                                              const uint8_t *tx_codewords,
                                              int codeword_len)
{
    /* pair->caller = analogue modem, pair->answerer = digital server.
     * digital_to_analogue=true means the digital server (answerer) is TX,
     * so caller_to_answerer = false. */
    return vpcm_record_call_simplex_g711((vpcm_call_pair_t *) user_data,
                                         law,
                                         !digital_to_analogue,
                                         tx_codewords,
                                         codeword_len);
}

static bool vpcm_record_call_duplex_g711(vpcm_call_pair_t *call_pair,
                                         const uint8_t *caller_tx_codewords,
                                         const uint8_t *answerer_tx_codewords,
                                         int codeword_len)
{
    size_t frame_bytes;
    int offset;

    if (!call_pair)
        return true;
    if (!caller_tx_codewords || !answerer_tx_codewords || codeword_len < 0)
        return false;
    if (codeword_len == 0)
        return true;

    frame_bytes = vpcm_call_frame_bytes(call_pair->caller);
    if (frame_bytes == 0)
        frame_bytes = 64;

    for (offset = 0; offset < codeword_len; ) {
        size_t chunk_len = frame_bytes;

        if (chunk_len > (size_t) (codeword_len - offset))
            chunk_len = (size_t) (codeword_len - offset);
        if (!vpcm_call_pair_record_g711_exchange(call_pair,
                                                 caller_tx_codewords + offset,
                                                 answerer_tx_codewords + offset,
                                                 chunk_len)) {
            return false;
        }
        offset += (int) chunk_len;
    }
    return true;
}

static bool vpcm_record_call_simplex_g711(vpcm_call_pair_t *call_pair,
                                          v91_law_t law,
                                          bool caller_to_answerer,
                                          const uint8_t *tx_codewords,
                                          int codeword_len)
{
    uint8_t reverse_silence[256];
    uint8_t silence_codeword;
    size_t frame_bytes;
    int offset;

    if (!call_pair)
        return true;
    if (!tx_codewords || codeword_len < 0)
        return false;
    if (codeword_len == 0)
        return true;

    frame_bytes = vpcm_call_frame_bytes(call_pair->caller);
    if (frame_bytes == 0 || frame_bytes > sizeof(reverse_silence))
        frame_bytes = sizeof(reverse_silence);
    silence_codeword = vpcm_call_silence_codeword(law);
    memset(reverse_silence, silence_codeword, frame_bytes);

    for (offset = 0; offset < codeword_len; ) {
        size_t chunk_len = frame_bytes;

        if (chunk_len > (size_t) (codeword_len - offset))
            chunk_len = (size_t) (codeword_len - offset);
        if (!vpcm_call_pair_record_g711_exchange(call_pair,
                                                 caller_to_answerer ? tx_codewords + offset : reverse_silence,
                                                 caller_to_answerer ? reverse_silence : tx_codewords + offset,
                                                 chunk_len)) {
            return false;
        }
        offset += (int) chunk_len;
    }
    return true;
}

static bool run_v8_exchange(v91_law_t law,
                            const v8_parms_t *caller_parms,
                            const v8_parms_t *answer_parms,
                            vpcm_v8_result_t *caller_result,
                            vpcm_v8_result_t *answer_result,
                            vpcm_call_pair_t *call_pair)
{
    vpcm_channel_t analog_channel;
    v8_state_t *caller;
    v8_state_t *answer;
    int chunk;

    analog_channel.law = law;
    analog_channel.mode = VPCM_PATH_ANALOG_G711;
    memset(caller_result, 0, sizeof(*caller_result));
    memset(answer_result, 0, sizeof(*answer_result));
    vpcm_log("Starting V.8 exchange over %s using %s",
             vpcm_path_mode_to_str(analog_channel.mode),
             vpcm_law_to_str(law));

    caller = v8_init(NULL, true, (v8_parms_t *) caller_parms, vpcm_v8_result_handler, caller_result);
    answer = v8_init(NULL, false, (v8_parms_t *) answer_parms, vpcm_v8_result_handler, answer_result);
    if (caller == NULL || answer == NULL) {
        if (caller)
            v8_free(caller);
        if (answer)
            v8_free(answer);
        fprintf(stderr, "failed to initialize V.8 states\n");
        return false;
    }

    for (chunk = 0; chunk < VPCM_V8_MAX_CHUNKS; chunk++) {
        int16_t caller_tx[VPCM_CHUNK_SAMPLES];
        int16_t answer_tx[VPCM_CHUNK_SAMPLES];
        int16_t caller_rx[VPCM_CHUNK_SAMPLES];
        int16_t answer_rx[VPCM_CHUNK_SAMPLES];
        uint8_t caller_tx_g711[VPCM_CHUNK_SAMPLES];
        uint8_t answer_tx_g711[VPCM_CHUNK_SAMPLES];

        v8_tx(caller, caller_tx, VPCM_CHUNK_SAMPLES);
        v8_tx(answer, answer_tx, VPCM_CHUNK_SAMPLES);
        if (call_pair) {
            vpcm_encode_linear_chunk_to_g711(law, caller_tx, caller_tx_g711, VPCM_CHUNK_SAMPLES);
            vpcm_encode_linear_chunk_to_g711(law, answer_tx, answer_tx_g711, VPCM_CHUNK_SAMPLES);
            if (!vpcm_record_call_duplex_g711(call_pair,
                                              caller_tx_g711,
                                              answer_tx_g711,
                                              VPCM_CHUNK_SAMPLES)) {
                v8_free(caller);
                v8_free(answer);
                fprintf(stderr, "failed to record V.8 exchange onto call streams\n");
                return false;
            }
        }
        vpcm_transport_linear(analog_channel, answer_rx, caller_tx, VPCM_CHUNK_SAMPLES);
        vpcm_transport_linear(analog_channel, caller_rx, answer_tx, VPCM_CHUNK_SAMPLES);
        v8_rx(caller, caller_rx, VPCM_CHUNK_SAMPLES);
        v8_rx(answer, answer_rx, VPCM_CHUNK_SAMPLES);
        if (chunk == 0 || ((chunk + 1) % 50) == 0) {
            vpcm_trace("V.8 exchange progress: chunk=%d caller_seen=%d answer_seen=%d",
                       chunk + 1, caller_result->seen, answer_result->seen);
        }

        if (caller_result->seen
            && answer_result->seen
            && caller_result->result.status == V8_STATUS_V8_CALL
            && answer_result->result.status == V8_STATUS_V8_CALL)
            break;
    }

    v8_free(caller);
    v8_free(answer);

    if (!caller_result->seen || !answer_result->seen) {
        fprintf(stderr, "V.8 exchange produced no final result\n");
        return false;
    }
    vpcm_log_v8_result("caller", &caller_result->result);
    vpcm_log_v8_result("answerer", &answer_result->result);
    if (caller_result->result.status != V8_STATUS_V8_CALL
        || answer_result->result.status != V8_STATUS_V8_CALL) {
        fprintf(stderr, "V.8 exchange failed: caller=%d answer=%d\n",
                caller_result->result.status, answer_result->result.status);
        return false;
    }

    return true;
}

static bool test_v8_v90_startup_over_analog_g711(v91_law_t law)
{
    v8_parms_t caller_parms;
    v8_parms_t answer_parms;
    vpcm_v8_result_t caller_result;
    vpcm_v8_result_t answer_result;
    uint32_t expected_mods;
    int expected_pcm;

    expected_mods = V8_MOD_V22 | V8_MOD_V34 | V8_MOD_V90;
    expected_pcm = V8_PSTN_PCM_MODEM_V90_V92_DIGITAL;
    vpcm_log("Test: V.8 V.90 startup over analog-over-G.711 (%s)", vpcm_law_to_str(law));
    /* V.90 9.1.1: it takes an analogue and a digital modem. */
    init_v8_parms(&caller_parms, true, expected_mods, V8_PSTN_PCM_MODEM_V90_V92_ANALOGUE);
    init_v8_parms(&answer_parms, false, expected_mods, expected_pcm);

    if (!run_v8_exchange(law, &caller_parms, &answer_parms, &caller_result, &answer_result, NULL))
        return false;

    if (caller_result.result.jm_cm.call_function != V8_CALL_V_SERIES
        || answer_result.result.jm_cm.call_function != V8_CALL_V_SERIES) {
        fprintf(stderr, "V.8 V.90 startup call function mismatch\n");
        return false;
    }
    if ((caller_result.result.jm_cm.modulations & expected_mods) != expected_mods
        || (answer_result.result.jm_cm.modulations & expected_mods) != expected_mods) {
        fprintf(stderr, "V.8 V.90 startup modulation mismatch caller=0x%X answer=0x%X\n",
                caller_result.result.jm_cm.modulations,
                answer_result.result.jm_cm.modulations);
        return false;
    }
    if ((caller_result.result.jm_cm.pcm_modem_availability & expected_pcm) != expected_pcm
        || (answer_result.result.jm_cm.pcm_modem_availability & V8_PSTN_PCM_MODEM_V90_V92_ANALOGUE) == 0) {
        fprintf(stderr, "V.8 V.90 startup PCM availability mismatch caller=0x%X answer=0x%X\n",
                caller_result.result.jm_cm.pcm_modem_availability,
                answer_result.result.jm_cm.pcm_modem_availability);
        return false;
    }

    vpcm_log("PASS: V.8 V.90 startup over analog-over-G.711 (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_spandsp_v90_info_startup_over_analog_g711(v91_law_t law)
{
    enum { VPCM_V34_MAX_CHUNKS = 2500, VPCM_V34_V8_HANDOFF_CHUNKS = 4 };
    vpcm_channel_t analog_channel;
    v34_state_t *caller;
    v34_state_t *answerer;
    v90_info0a_t analog_info0a;
    v90_info1a_t analog_info1a;
    v90_info0a_diag_t info0a_diag;
    v90_info1a_diag_t info1a_diag;
    v34_v90_info1a_t received_info1a;
    v34_v90_info1d_t received_info1d;
    uint8_t info0a_bits[(V90_INFO0A_BITS + 7) / 8];
    uint8_t info1a_bits[(V90_INFO1A_BITS + 7) / 8];
    char info0a_str[V90_INFO0A_BITS + 1];
    char info1a_str[V90_INFO1A_BITS + 1];
    bool caller_saw_info0;
    bool answerer_saw_info0;
    bool caller_saw_info1;
    bool answerer_saw_info1;
    bool answerer_saw_uinfo;
    bool phase3_seen;
    int last_caller_rx_stage;
    int last_answerer_rx_stage;
    int last_caller_tx_stage;
    int last_answerer_tx_stage;
    int chunk;
    bool ok;

    analog_channel.law = law;
    analog_channel.mode = VPCM_PATH_ANALOG_G711;
    vpcm_log("Test: SpanDSP V.90 INFO startup over analog-over-G.711 (%s)", vpcm_law_to_str(law));

    v90_info0a_init(&analog_info0a);
    v90_info1a_init(&analog_info1a);
    if (!v90_build_info0a_bits(info0a_bits, (int) sizeof(info0a_bits), &analog_info0a)
        || !v90_build_info1a_bits(info1a_bits, (int) sizeof(info1a_bits), &analog_info1a)
        || !v90_info0a_decode_diag(info0a_bits, V90_INFO0A_BITS, &info0a_diag)
        || !v90_info1a_decode_diag(info1a_bits, V90_INFO1A_BITS, &info1a_diag)) {
        fprintf(stderr, "failed to build analogue-side V.90 INFO contract frames\n");
        return false;
    }
    if (g_vpcm_session_diag) {
        vpcm_packed_bits_to_str(info0a_bits, V90_INFO0A_BITS, info0a_str, sizeof(info0a_str));
        vpcm_packed_bits_to_str(info1a_bits, V90_INFO1A_BITS, info1a_str, sizeof(info1a_str));
        vpcm_log("Analogue-side INFO0a contract bits: %s", info0a_str);
        vpcm_log("Analogue-side INFO1a contract bits: %s", info1a_str);
        vpcm_log("Analogue-side INFO1a contract fields: md=%u u_info=%u up_rate_code=%u down_rate_code=%u freq_offset=%d",
                 analog_info1a.md,
                 analog_info1a.u_info,
                 analog_info1a.upstream_symbol_rate_code,
                 analog_info1a.downstream_rate_code,
                 analog_info1a.freq_offset);
        vpcm_log("Analogue-side INFO diagnostics: info0a_crc=0x%04X valid=%s info1a_crc=0x%04X valid=%s",
                 info0a_diag.crc_field,
                 info0a_diag.valid ? "yes" : "no",
                 info1a_diag.crc_field,
                 info1a_diag.valid ? "yes" : "no");
    }

    caller = v34_init(NULL, 3200, 21600, true, true,
                      vpcm_v34_dummy_get_bit, NULL,
                      vpcm_v34_dummy_put_bit, NULL);
    answerer = v34_init(NULL, 3200, 21600, false, true,
                        vpcm_v34_dummy_get_bit, NULL,
                        vpcm_v34_dummy_put_bit, NULL);
    if (caller == NULL || answerer == NULL)
    {
        if (caller)
            v34_free(caller);
        if (answerer)
            v34_free(answerer);
        fprintf(stderr, "failed to initialize SpanDSP V.34/V.90 states\n");
        return false;
    }

    /*
     * Enable V.90 mode on both sides:
     *   - Caller  = analog modem: sends INFO0a (49 bits), receives INFO0d (62 bits),
     *     sends INFO1a (70 bits with U_INFO), receives INFO1d (109 bits).
     *   - Answerer = digital modem: sends INFO0d (62 bits), receives INFO0a,
     *     sends INFO1d (109 bits), receives INFO1a.
     *
     * V.8 CJ silence must be supplied before Phase 2. Recreate that here.
     */
    for (chunk = 0; chunk < VPCM_V34_V8_HANDOFF_CHUNKS; chunk++)
    {
        int16_t caller_tx[VPCM_CHUNK_SAMPLES];
        int16_t answer_tx[VPCM_CHUNK_SAMPLES];
        int16_t caller_rx[VPCM_CHUNK_SAMPLES];
        int16_t answer_rx[VPCM_CHUNK_SAMPLES];

        if (v34_tx(caller, caller_tx, VPCM_CHUNK_SAMPLES) != VPCM_CHUNK_SAMPLES
            || v34_tx(answerer, answer_tx, VPCM_CHUNK_SAMPLES) != VPCM_CHUNK_SAMPLES)
        {
            fprintf(stderr, "SpanDSP V.90 handoff silence generation failed\n");
            v34_free(caller);
            v34_free(answerer);
            return false;
        }
        vpcm_transport_linear(analog_channel, answer_rx, caller_tx, VPCM_CHUNK_SAMPLES);
        vpcm_transport_linear(analog_channel, caller_rx, answer_tx, VPCM_CHUNK_SAMPLES);
        if (v34_rx(caller, caller_rx, VPCM_CHUNK_SAMPLES) != 0
            || v34_rx(answerer, answer_rx, VPCM_CHUNK_SAMPLES) != 0)
        {
            fprintf(stderr, "SpanDSP V.90 handoff silence RX left unprocessed samples\n");
            v34_free(caller);
            v34_free(answerer);
            return false;
        }
    }

    v34_set_v90_mode(caller, law == V91_LAW_ALAW ? 1 : 0);
    v34_set_v90_mode(answerer, law == V91_LAW_ALAW ? 1 : 0);
    /* A configured interop/debug value may never make Table 10 non-conformant. */
    v34_set_v90_u_info(caller, 1);
    if (g_vpcm_session_diag)
    {
        span_log_set_level(v34_get_logging_state(caller), SPAN_LOG_SHOW_SEVERITY | SPAN_LOG_SHOW_PROTOCOL | SPAN_LOG_FLOW);
        span_log_set_level(v34_get_logging_state(answerer), SPAN_LOG_SHOW_SEVERITY | SPAN_LOG_SHOW_PROTOCOL | SPAN_LOG_FLOW);
    }

    memset(&received_info1a, 0, sizeof(received_info1a));
    memset(&received_info1d, 0, sizeof(received_info1d));
    caller_saw_info0 = false;
    answerer_saw_info0 = false;
    caller_saw_info1 = false;
    answerer_saw_info1 = false;
    answerer_saw_uinfo = false;
    phase3_seen = false;
    last_caller_rx_stage = -1;
    last_answerer_rx_stage = -1;
    last_caller_tx_stage = -1;
    last_answerer_tx_stage = -1;
    ok = false;

    for (chunk = 0; chunk < VPCM_V34_MAX_CHUNKS; chunk++)
    {
        int16_t caller_tx[VPCM_CHUNK_SAMPLES];
        int16_t answer_tx[VPCM_CHUNK_SAMPLES];
        int16_t caller_rx[VPCM_CHUNK_SAMPLES];
        int16_t answer_rx[VPCM_CHUNK_SAMPLES];
        int caller_event;
        int answerer_event;
        int caller_rx_stage;
        int answerer_rx_stage;
        int caller_tx_stage;
        int answerer_tx_stage;

        if (v34_tx(caller, caller_tx, VPCM_CHUNK_SAMPLES) != VPCM_CHUNK_SAMPLES
            || v34_tx(answerer, answer_tx, VPCM_CHUNK_SAMPLES) != VPCM_CHUNK_SAMPLES)
        {
            fprintf(stderr, "SpanDSP V.90 INFO startup TX chunk generation failed\n");
            break;
        }

        vpcm_transport_linear(analog_channel, answer_rx, caller_tx, VPCM_CHUNK_SAMPLES);
        vpcm_transport_linear(analog_channel, caller_rx, answer_tx, VPCM_CHUNK_SAMPLES);

        if (v34_rx(caller, caller_rx, VPCM_CHUNK_SAMPLES) != 0
            || v34_rx(answerer, answer_rx, VPCM_CHUNK_SAMPLES) != 0)
        {
            fprintf(stderr, "SpanDSP V.90 INFO startup RX left unprocessed samples\n");
            break;
        }

        caller_event = v34_get_rx_event(caller);
        answerer_event = v34_get_rx_event(answerer);
        caller_rx_stage = v34_get_rx_stage(caller);
        answerer_rx_stage = v34_get_rx_stage(answerer);
        caller_tx_stage = v34_get_tx_stage(caller);
        answerer_tx_stage = v34_get_tx_stage(answerer);

        caller_saw_info0 |= (caller_event == V34_EVENT_INFO0_OK);
        answerer_saw_info0 |= (answerer_event == V34_EVENT_INFO0_OK);
        caller_saw_info1 |= (caller_event == V34_EVENT_INFO1_OK);
        answerer_saw_info1 |= (answerer_event == V34_EVENT_INFO1_OK);
        answerer_saw_uinfo |= (v34_get_v90_u_info(answerer) > 0);
        phase3_seen |= (caller_rx_stage >= V34_RX_STAGE_PHASE3_TRAINING)
                    || (answerer_rx_stage >= V34_RX_STAGE_PHASE3_TRAINING)
                    || v34_get_primary_channel_active(caller)
                    || v34_get_primary_channel_active(answerer);

        if (g_vpcm_session_diag
            && (caller_rx_stage != last_caller_rx_stage
                || answerer_rx_stage != last_answerer_rx_stage
                || caller_tx_stage != last_caller_tx_stage
                || answerer_tx_stage != last_answerer_tx_stage))
        {
            vpcm_log("SpanDSP V.90 INFO trace: caller tx=%s rx=%s ev=%d | answerer tx=%s rx=%s ev=%d",
                     vpcm_v34_tx_stage_to_str(caller_tx_stage),
                     vpcm_v34_rx_stage_to_str(caller_rx_stage),
                     caller_event,
                     vpcm_v34_tx_stage_to_str(answerer_tx_stage),
                     vpcm_v34_rx_stage_to_str(answerer_rx_stage),
                     answerer_event);
        }
        last_caller_rx_stage = caller_rx_stage;
        last_answerer_rx_stage = answerer_rx_stage;
        last_caller_tx_stage = caller_tx_stage;
        last_answerer_tx_stage = answerer_tx_stage;

        /* The digital side is not asked for INFO1_OK on INFO1a: v34rx.c
           deliberately clears the event as it runs v90_enter_phase3_from_info1a(),
           so a stale INFO1_OK cannot block Phase 3 J detection.  Its evidence of
           having read INFO1a is answerer_saw_uinfo (U_INFO is an INFO1a field,
           §8.2.3.2 Table 10).  What the analogue side owes is caller_saw_info1 --
           §9.2.2.1.9 forbids it sending INFO1a until INFO1d has arrived, so this
           is what distinguishes a completed Phase 2 from one that timed out and
           sent INFO1a anyway. */
        if (answerer_saw_info0
            && caller_saw_info0
            && caller_saw_info1
            && answerer_saw_uinfo
            && phase3_seen)
        {
            ok = true;
            break;
        }

        if (caller_event == V34_EVENT_TRAINING_FAILED
            || answerer_event == V34_EVENT_TRAINING_FAILED)
            break;
    }

    if (!ok)
    {
        fprintf(stderr,
                "SpanDSP V.90 INFO startup failed: caller_info0=%d answerer_info0=%d caller_info1=%d answerer_info1=%d u_info=%d phase3=%d caller_stage=%s/%s answerer_stage=%s/%s (note: caller is analogue-side contract, answerer is SpanDSP V.90 digital side)\n",
                caller_saw_info0 ? 1 : 0,
                answerer_saw_info0 ? 1 : 0,
                caller_saw_info1 ? 1 : 0,
                answerer_saw_info1 ? 1 : 0,
                answerer_saw_uinfo ? 1 : 0,
                phase3_seen ? 1 : 0,
                vpcm_v34_tx_stage_to_str(v34_get_tx_stage(caller)),
                vpcm_v34_rx_stage_to_str(v34_get_rx_stage(caller)),
                vpcm_v34_tx_stage_to_str(v34_get_tx_stage(answerer)),
                vpcm_v34_rx_stage_to_str(v34_get_rx_stage(answerer)));
    }

    if (ok) {
        if (!v34_get_v90_received_info1a(answerer, &received_info1a)
            || received_info1a.u_info < 67
            || received_info1a.freq_offset < -512
            || received_info1a.freq_offset > 511
            || received_info1a.upstream_symbol_rate_code < 3
            || received_info1a.upstream_symbol_rate_code > 5
            || !v34_get_v90_received_info1d(caller, &received_info1d)
            || received_info1d.rate_data[
                   received_info1a.upstream_symbol_rate_code].max_bit_rate == 0
            || v34_get_rx_high_carrier(answerer) !=
               (received_info1d.rate_data[
                    received_info1a.upstream_symbol_rate_code].use_high_carrier ? 1 : 0)) {
            fprintf(stderr,
                    "V.90 analogue INFO1a constraints failed: u_info=%d offset=%d baud=%d\n",
                    received_info1a.u_info, received_info1a.freq_offset,
                    received_info1a.upstream_symbol_rate_code);
            ok = false;
        }
    }

    v34_free(caller);
    v34_free(answerer);

    if (!ok)
        return false;

    vpcm_log("PASS: SpanDSP V.90 INFO startup over analog-over-G.711 (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v8_v91_advertisement_over_analog_g711(v91_law_t law)
{
    v8_parms_t caller_parms;
    v8_parms_t answer_parms;
    vpcm_v8_result_t caller_result;
    vpcm_v8_result_t answer_result;
    uint32_t expected_mods;
    int expected_pcm;

    expected_mods = V8_MOD_V22 | V8_MOD_V34;
    expected_pcm = V8_PSTN_PCM_MODEM_V91;
    vpcm_log("Test: V.8 V.91 advertisement over analog-over-G.711 (%s)", vpcm_law_to_str(law));
    init_v8_parms(&caller_parms, true, expected_mods, expected_pcm);
    init_v8_parms(&answer_parms, false, expected_mods, expected_pcm);

    if (!run_v8_exchange(law, &caller_parms, &answer_parms, &caller_result, &answer_result, NULL))
        return false;

    if ((caller_result.result.jm_cm.pcm_modem_availability & V8_PSTN_PCM_MODEM_V91) == 0
        || (answer_result.result.jm_cm.pcm_modem_availability & V8_PSTN_PCM_MODEM_V91) == 0) {
        fprintf(stderr, "V.8 V.91 advertisement missing caller=0x%X answer=0x%X\n",
                caller_result.result.jm_cm.pcm_modem_availability,
                answer_result.result.jm_cm.pcm_modem_availability);
        return false;
    }

    vpcm_log("PASS: V.8 V.91 advertisement over analog-over-G.711 (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v8_v92_qc_exchange_over_analog_g711(v91_law_t law)
{
    v8_parms_t caller_parms;
    v8_parms_t answer_parms;
    vpcm_v8_result_t caller_result;
    vpcm_v8_result_t answer_result;
    uint32_t expected_mods;
    int expected_pcm;
    const int caller_v92 = 0x45;
    const int answer_v92 = 0x47;

    /*
     * Current SpanDSP V.8 behavior in this path keeps the CM/JM modulation
     * set on the V.90 family advertisement while exchanging the separate
     * V.92 QC/QCA control byte.  So this test verifies the actual V.92-
     * specific path we have today: byte exchange over analog-over-G.711.
     */
    expected_mods = V8_MOD_V22 | V8_MOD_V34 | V8_MOD_V90;
    expected_pcm = V8_PSTN_PCM_MODEM_V90_V92_DIGITAL;
    vpcm_log("Test: V.8 V.92 QC/QCA exchange over analog-over-G.711 (%s)", vpcm_law_to_str(law));
    /* V.90 9.1.1: it takes an analogue and a digital modem. */
    init_v8_parms(&caller_parms, true, expected_mods, V8_PSTN_PCM_MODEM_V90_V92_ANALOGUE);
    init_v8_parms(&answer_parms, false, expected_mods, expected_pcm);
    caller_parms.v92 = caller_v92;
    answer_parms.v92 = answer_v92;

    if (!run_v8_exchange(law, &caller_parms, &answer_parms, &caller_result, &answer_result, NULL))
        return false;

    if ((caller_result.result.jm_cm.modulations & expected_mods) != expected_mods
        || (answer_result.result.jm_cm.modulations & expected_mods) != expected_mods) {
        fprintf(stderr, "V.8 V.92 QC exchange base modulation mismatch caller=0x%X answer=0x%X\n",
                caller_result.result.jm_cm.modulations,
                answer_result.result.jm_cm.modulations);
        return false;
    }
    if ((caller_result.result.jm_cm.pcm_modem_availability & expected_pcm) != expected_pcm
        || (answer_result.result.jm_cm.pcm_modem_availability & V8_PSTN_PCM_MODEM_V90_V92_ANALOGUE) == 0) {
        fprintf(stderr, "V.8 V.92 QC exchange PCM availability mismatch caller=0x%X answer=0x%X\n",
                caller_result.result.jm_cm.pcm_modem_availability,
                answer_result.result.jm_cm.pcm_modem_availability);
        return false;
    }
    /* The answerer hears the QC byte, but with Quick Connect off it must not
       answer QCA: V.92 9.2.4.1 ties QCA1d to the QTS/ANSpcm that follows it. */
    if (caller_result.result.v92 >= 0 || answer_result.result.v92 != caller_v92) {
        fprintf(stderr, "V.8 V.92 QC exchange control byte mismatch caller_rx=0x%X answer_rx=0x%X expected caller=none (QCA %#x suppressed) answer=0x%X\n",
                caller_result.result.v92,
                answer_result.result.v92,
                answer_v92,
                caller_v92);
        return false;
    }

    vpcm_log("PASS: V.8 V.92 QC received, QCA withheld with Quick Connect off, over analog-over-G.711 (%s), answer_rx=0x%02X",
             vpcm_law_to_str(law),
             answer_result.result.v92);
    return true;
}

static bool test_v8_v92_unsolicited_qca_suppressed(v91_law_t law)
{
    v8_parms_t caller_parms;
    v8_parms_t answer_parms;
    vpcm_v8_result_t caller_result;
    vpcm_v8_result_t answer_result;
    uint32_t expected_mods = V8_MOD_V22 | V8_MOD_V34 | V8_MOD_V90;
    int expected_pcm = V8_PSTN_PCM_MODEM_V90_V92_DIGITAL;

    vpcm_log("Test: V.92 QCA suppression after ordinary CM (%s)",
             vpcm_law_to_str(law));
    init_v8_parms(&caller_parms, true, expected_mods, expected_pcm);
    init_v8_parms(&answer_parms, false, expected_mods, expected_pcm);
    caller_parms.v92 = -1;  /* Ordinary V.8 CM: no QC1a/QC2a. */
    answer_parms.v92 = 0x47;  /* QCA1d, if a QC had actually arrived. */

    if (!run_v8_exchange(law, &caller_parms, &answer_parms,
                         &caller_result, &answer_result, NULL))
        return false;

    /* V.92 9.2.4.1: CM selects normal V.8.  In particular, the answerer must
       not send QCA1d and push the caller into the QTS/ANSpcm short procedure. */
    if (caller_result.result.v92 >= 0 || answer_result.result.v92 >= 0) {
        fprintf(stderr,
                "V.92 unsolicited QCA leaked into ordinary V.8: caller_rx=0x%X answer_rx=0x%X\n",
                caller_result.result.v92, answer_result.result.v92);
        return false;
    }

    vpcm_log("PASS: V.92 QCA suppressed after ordinary CM (%s)",
             vpcm_law_to_str(law));
    return true;
}

static bool test_v92_dil_rate_adaptation(void)
{
    v90_dil_desc_t clean_dil;
    v90_dil_desc_t echo_dil;
    v90_dil_desc_t robbed_bit_dil;
    v91_dil_desc_t robbed_bit_dil_compat;
    v90_dil_analysis_t clean_analysis;
    v90_dil_analysis_t echo_analysis;
    v90_dil_analysis_t robbed_bit_analysis;
    char clean_down_rate[64];
    char clean_up_rate[64];
    char echo_down_rate[64];
    char echo_up_rate[64];
    char robbed_rate[64];

    vpcm_log("Test: V.92 DIL-driven rate adaptation");

    if (!vpcm_v92_init_digital_dil_from_ja(&clean_dil, false)
        || !vpcm_v92_init_digital_dil_from_ja(&echo_dil, true)) {
        fprintf(stderr, "V.92 Ja profile build/parse failed\n");
        return false;
    }
    vpcm_init_robbed_bit_dil_profile(&robbed_bit_dil_compat);
    memset(&robbed_bit_dil, 0, sizeof(robbed_bit_dil));
    robbed_bit_dil.n = robbed_bit_dil_compat.n;
    robbed_bit_dil.lsp = robbed_bit_dil_compat.lsp;
    robbed_bit_dil.ltp = robbed_bit_dil_compat.ltp;
    memcpy(robbed_bit_dil.sp, robbed_bit_dil_compat.sp, sizeof(robbed_bit_dil.sp));
    memcpy(robbed_bit_dil.tp, robbed_bit_dil_compat.tp, sizeof(robbed_bit_dil.tp));
    memcpy(robbed_bit_dil.h, robbed_bit_dil_compat.h, sizeof(robbed_bit_dil.h));
    memcpy(robbed_bit_dil.ref, robbed_bit_dil_compat.ref, sizeof(robbed_bit_dil.ref));
    memcpy(robbed_bit_dil.train_u, robbed_bit_dil_compat.train_u, sizeof(robbed_bit_dil.train_u));
    if (!v90_analyse_dil_descriptor(&clean_dil, &clean_analysis)
        || !v90_analyse_dil_descriptor(&echo_dil, &echo_analysis)
        || !v90_analyse_dil_descriptor(&robbed_bit_dil, &robbed_bit_analysis)) {
        fprintf(stderr, "V.92 DIL analysis failed\n");
        return false;
    }
    if (clean_analysis.recommended_downstream_drn <= echo_analysis.recommended_downstream_drn
        || clean_analysis.recommended_upstream_drn <= echo_analysis.recommended_upstream_drn) {
        fprintf(stderr, "V.92 DIL analysis did not reduce rate request for impaired line\n");
        return false;
    }
    if (!echo_analysis.echo_limited) {
        fprintf(stderr, "V.92 impaired DIL did not mark echo-limited\n");
        return false;
    }
    if (!robbed_bit_analysis.robbed_bit_limited
        || robbed_bit_analysis.recommended_downstream_drn != vpcm_cp_recommended_robbed_bit_drn()) {
        fprintf(stderr, "V.92 robbed-bit DIL profile did not select the safe ceiling\n");
        return false;
    }

    vpcm_format_rate(clean_down_rate, sizeof(clean_down_rate), clean_analysis.recommended_downstream_drn);
    vpcm_format_rate(clean_up_rate, sizeof(clean_up_rate), clean_analysis.recommended_upstream_drn);
    vpcm_format_rate(echo_down_rate, sizeof(echo_down_rate), echo_analysis.recommended_downstream_drn);
    vpcm_format_rate(echo_up_rate, sizeof(echo_up_rate), echo_analysis.recommended_upstream_drn);
    vpcm_format_rate(robbed_rate, sizeof(robbed_rate), robbed_bit_analysis.recommended_downstream_drn);
    vpcm_log("PASS: V.92 DIL-driven rate adaptation (clean=%s/%s, impaired=%s/%s, robbed-bit=%s)",
             clean_down_rate,
             clean_up_rate,
             echo_down_rate,
             echo_up_rate,
             robbed_rate);
    return true;
}

static bool test_v91_dil_rate_adaptation(void)
{
    v91_dil_desc_t clean_dil;
    v91_dil_desc_t robbed_dil;
    v91_dil_desc_t echo_dil;
    v91_dil_desc_t impaired_dil;
    v91_state_t clean_state;
    v91_state_t robbed_state;
    v91_state_t echo_state;
    v91_state_t impaired_state;
    v91_state_t blind_state;
    vpcm_cp_frame_t cp_template;
    vpcm_cp_frame_t low_template;
    vpcm_cp_frame_t transparent_template;
    vpcm_cp_frame_t narrow_cp;
    uint8_t drn;
    int ucode;

    vpcm_log("Test: V.91 DIL-driven rate adaptation");

    v91_default_dil_init(&clean_dil);
    vpcm_init_robbed_bit_dil_profile(&robbed_dil);
    /* Shortened DIL on a non-default sign pattern period: echo-limited. */
    v91_default_dil_init(&echo_dil);
    echo_dil.n = 90;
    echo_dil.lsp = 10;
    /* Heavily shortened DIL with few distinct training Ucodes: impaired. */
    v91_default_dil_init(&impaired_dil);
    impaired_dil.n = 50;
    impaired_dil.lsp = 10;

    v91_init(&clean_state, V91_LAW_ULAW, V91_MODE_TRANSPARENT);
    v91_init(&robbed_state, V91_LAW_ULAW, V91_MODE_TRANSPARENT);
    v91_init(&echo_state, V91_LAW_ULAW, V91_MODE_TRANSPARENT);
    v91_init(&impaired_state, V91_LAW_ULAW, V91_MODE_TRANSPARENT);
    v91_init(&blind_state, V91_LAW_ULAW, V91_MODE_TRANSPARENT);
    if (!v91_note_received_dil(&clean_state, &clean_dil, NULL)
        || !v91_note_received_dil(&robbed_state, &robbed_dil, NULL)
        || !v91_note_received_dil(&echo_state, &echo_dil, NULL)
        || !v91_note_received_dil(&impaired_state, &impaired_dil, NULL)) {
        fprintf(stderr, "V.91 rate adaptation DIL analysis failed\n");
        return false;
    }

    vpcm_cp_init_robbed_bit_safe_profile(&cp_template, 28, false);

    drn = v91_select_drn(&clean_state, &cp_template, false);
    if (drn != 19) {
        fprintf(stderr, "V.91 clean DIL selected drn=%u expected 19\n", drn);
        return false;
    }
    drn = v91_select_drn(&robbed_state, &cp_template, true);
    if (drn != vpcm_cp_recommended_robbed_bit_drn()) {
        fprintf(stderr, "V.91 robbed-bit DIL selected drn=%u expected %u\n",
                drn, vpcm_cp_recommended_robbed_bit_drn());
        return false;
    }
    drn = v91_select_drn(&echo_state, &cp_template, false);
    if (drn != 16) {
        fprintf(stderr, "V.91 echo-limited DIL selected drn=%u expected 16\n", drn);
        return false;
    }
    drn = v91_select_drn(&impaired_state, &cp_template, false);
    if (drn != 13) {
        fprintf(stderr, "V.91 impaired DIL selected drn=%u expected 13\n", drn);
        return false;
    }

    /* The template rate is a ceiling: it wins when below the recommendation. */
    vpcm_cp_init_robbed_bit_safe_profile(&low_template, 9, false);
    drn = v91_select_drn(&clean_state, &low_template, false);
    if (drn != 9) {
        fprintf(stderr, "V.91 low template ceiling selected drn=%u expected 9\n", drn);
        return false;
    }

    /* Without a DIL analysis, only the mask capacity and robbed-bit caps apply. */
    drn = v91_select_drn(&blind_state, &cp_template, false);
    if (drn != 27) {
        fprintf(stderr, "V.91 blind selection chose drn=%u expected mask ceiling 27\n", drn);
        return false;
    }
    drn = v91_select_drn(&blind_state, &cp_template, true);
    if (drn != vpcm_cp_recommended_robbed_bit_drn()) {
        fprintf(stderr, "V.91 blind robbed-bit selection chose drn=%u expected %u\n",
                drn, vpcm_cp_recommended_robbed_bit_drn());
        return false;
    }

    /* Narrow constellations force the rate below the DIL recommendation. */
    vpcm_cp_init(&narrow_cp);
    narrow_cp.drn = 28;
    narrow_cp.constellation_count = 1;
    memset(narrow_cp.dfi, 0, sizeof(narrow_cp.dfi));
    for (ucode = 0; ucode < 8; ucode++)
        vpcm_cp_mask_set(narrow_cp.masks[0], ucode, true);
    drn = v91_select_drn(&clean_state, &narrow_cp, false);
    if (drn != 4) {
        fprintf(stderr, "V.91 narrow-mask selection chose drn=%u expected 4\n", drn);
        return false;
    }
    vpcm_cp_mask_set(narrow_cp.masks[0], 1, false);
    vpcm_cp_mask_set(narrow_cp.masks[0], 2, false);
    vpcm_cp_mask_set(narrow_cp.masks[0], 3, false);
    vpcm_cp_mask_set(narrow_cp.masks[0], 4, false);
    vpcm_cp_mask_set(narrow_cp.masks[0], 5, false);
    vpcm_cp_mask_set(narrow_cp.masks[0], 6, false);
    vpcm_cp_mask_set(narrow_cp.masks[0], 7, false);
    drn = v91_select_drn(&clean_state, &narrow_cp, false);
    if (drn != 0) {
        fprintf(stderr, "V.91 unusable-mask selection chose drn=%u expected 0\n", drn);
        return false;
    }

    /* Transparent mode is a fixed 64 kbps bearer: no adaptation. */
    vpcm_cp_init(&transparent_template);
    transparent_template.transparent_mode_granted = true;
    transparent_template.drn = 28;
    vpcm_cp_enable_all_ucodes(transparent_template.masks[0]);
    drn = v91_select_drn(&impaired_state, &transparent_template, false);
    if (drn != 28) {
        fprintf(stderr, "V.91 transparent template adapted to drn=%u expected 28\n", drn);
        return false;
    }

    vpcm_log("PASS: V.91 DIL-driven rate adaptation (clean=19, robbed-bit=%u, echo=16, impaired=13, mask-limited=4)",
             vpcm_cp_recommended_robbed_bit_drn());
    return true;
}

static bool test_v91_robbed_bit_detection(v91_law_t law)
{
    v91_dil_desc_t dil;
    v91_state_t tx;
    v91_state_t clean_rx;
    v91_state_t robbed_rx;
    vpcm_cp_frame_t transparent_template;
    uint8_t buf[V91_DEFAULT_DIL_SYMBOLS];
    uint8_t robbed[V91_DEFAULT_DIL_SYMBOLS];
    uint8_t drn;
    int len;

    vpcm_log("Test: V.91 robbed-bit detection from received DIL (%s)", vpcm_law_to_str(law));

    v91_default_dil_init(&dil);
    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    v91_init(&clean_rx, law, V91_MODE_TRANSPARENT);
    v91_init(&robbed_rx, law, V91_MODE_TRANSPARENT);
    len = v91_tx_dil_codewords(&tx, buf, (int) sizeof(buf), &dil);
    if (len != V91_DEFAULT_DIL_SYMBOLS) {
        fprintf(stderr, "V.91 robbed-bit detection DIL tx failed (len=%d)\n", len);
        return false;
    }

    if (!v91_rx_dil_codewords(&clean_rx, buf, len, &dil)) {
        fprintf(stderr, "V.91 robbed-bit detection clean DIL rx failed\n");
        return false;
    }
    if (clean_rx.rx_robbed_bit_detected || clean_rx.rx_robbed_slot_mask != 0) {
        fprintf(stderr, "V.91 robbed-bit detection false positive on clean path (mask=0x%02X)\n",
                clean_rx.rx_robbed_slot_mask);
        return false;
    }

    vpcm_transport_robbed_bit_codewords(robbed, buf, len);
    if (!v91_rx_dil_codewords(&robbed_rx, robbed, len, &dil)) {
        fprintf(stderr, "V.91 robbed-bit detection robbed DIL rx failed\n");
        return false;
    }
    if (!robbed_rx.rx_robbed_bit_detected || robbed_rx.rx_robbed_slot_mask != 0x20) {
        fprintf(stderr, "V.91 robbed-bit detection missed robbed slot (detected=%d mask=0x%02X)\n",
                robbed_rx.rx_robbed_bit_detected ? 1 : 0,
                robbed_rx.rx_robbed_slot_mask);
        return false;
    }

    /* Corruption beyond the LSB is not robbed-bit signalling. */
    robbed[100] ^= 0x40;
    if (v91_rx_dil_codewords(&robbed_rx, robbed, len, &dil)) {
        fprintf(stderr, "V.91 robbed-bit detection accepted non-LSB corruption\n");
        return false;
    }
    robbed[100] ^= 0x40;

    /* A transparent 64 kbps template must not survive robbed-bit evidence. */
    vpcm_cp_init(&transparent_template);
    transparent_template.transparent_mode_granted = true;
    transparent_template.drn = 28;
    vpcm_cp_enable_all_ucodes(transparent_template.masks[0]);
    if (v91_select_drn(&clean_rx, &transparent_template, false) != 28) {
        fprintf(stderr, "V.91 clean path did not keep transparent drn 28\n");
        return false;
    }
    drn = v91_select_drn(&robbed_rx, &transparent_template, false);
    if (drn == 28 || drn == 0) {
        fprintf(stderr, "V.91 robbed path kept transparent rate (drn=%u)\n", drn);
        return false;
    }

    /* A descriptor is not a measurement. To select 64k in framed mode,
     * all 256 codewords must match in each of the six frame slots. */
    {
        vpcm_cp_frame_t full_cp;
        uint8_t full[128 * 12];
        uint8_t changed[sizeof(full)];
        v91_state_t rx;
        vpcm_cp_init(&full_cp);
        full_cp.drn = 28;
        vpcm_cp_enable_all_ucodes(full_cp.masks[0]);
        v91_init(&rx, law, V91_MODE_TRANSPARENT);
        if (!v91_rx_dil_codewords(&rx, buf, len, &dil)
            || rx.rx_dil_full_clean || v91_select_drn(&rx, &full_cp, false) != 19)
            return false;
        dil.n = 128;
        for (int i = V91_DEFAULT_DIL_SEGMENTS; i < 128; ++i)
            dil.train_u[i] = (uint8_t)i;
        len = v91_tx_dil_codewords(&tx, full, sizeof(full), &dil);
        if (len != (int)sizeof(full)
            || !v91_note_received_dil(&rx, &dil, NULL)
            || rx.rx_dil_full_clean || v91_select_drn(&rx, &full_cp, false) == 28
            || !v91_rx_dil_codewords(&rx, full, len, &dil)
            || !rx.rx_dil_full_clean || v91_select_drn(&rx, &full_cp, false) != 28)
            return false;
        memcpy(changed, full, len);
        changed[100] ^= 1;
        if (!v91_rx_dil_codewords(&rx, changed, len, &dil)
            || rx.rx_dil_full_clean || v91_select_drn(&rx, &full_cp, false) == 28)
            return false;
        if (law == V91_LAW_ULAW) {
            memcpy(changed, full, len);
            for (int i = 0; i < len; ++i)
                if (changed[i] == 0x7f)
                    changed[i] = 0xff;
            if (!v91_rx_dil_codewords(&rx, changed, len, &dil)
                || !rx.rx_dil_ulaw_zero_sign_changed || rx.rx_dil_full_clean
                || v91_select_drn(&rx, &full_cp, false) == 28)
                return false;
        }
        vpcm_transport_robbed_bit_codewords(changed, full, len);
        if (!v91_rx_dil_codewords(&rx, changed, len, &dil)
            || rx.rx_dil_full_clean || !rx.rx_robbed_bit_detected
            || v91_select_drn(&rx, &full_cp, false) > vpcm_cp_recommended_robbed_bit_drn())
            return false;
        changed[100] ^= 0x40;
        if (v91_rx_dil_codewords(&rx, changed, len, &dil) || rx.rx_dil_full_clean)
            return false;
        vpcm_log("PASS: V.91 full-codeword DIL 64k proof and negative controls (%s)", vpcm_law_to_str(law));
    }

    vpcm_log("PASS: V.91 robbed-bit detection from received DIL (%s, slot mask=0x20, transparent demoted to drn=%u)",
             vpcm_law_to_str(law), drn);
    return true;
}

static bool test_v91_robbed_bit_session_rate_adaptation(v91_law_t law)
{
    enum { V91_ROBBED_TEST_FRAMES = 8 };
    vpcm_v91_session_t session;
    v91_state_t caller;
    v91_state_t answerer;
    v91_state_t caller_tx;
    v91_state_t caller_rx;
    v91_state_t answerer_tx;
    v91_state_t answerer_rx;
    v91_dil_desc_t default_dil;
    vpcm_cp_frame_t cp_template;
    vpcm_v91_startup_report_t report;
    uint8_t startup_buf[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
    uint8_t transport_buf[V91_EU_SYMBOLS + V91_DEFAULT_DIL_SYMBOLS];
    uint8_t scr_buf[18];
    uint8_t cp_buf[VPCM_CP_MAX_BITS];
    uint8_t es_buf[V91_ES_SYMBOLS];
    uint8_t b1_buf[V91_B1_SYMBOLS];
    uint8_t data_in[(V91_ROBBED_TEST_FRAMES * (19 + 20)) / 8];
    uint8_t data_out[(V91_ROBBED_TEST_FRAMES * (19 + 20)) / 8];
    uint8_t pcm[V91_ROBBED_TEST_FRAMES * VPCM_CP_FRAME_INTERVALS];
    uint8_t robbed_pcm[V91_ROBBED_TEST_FRAMES * VPCM_CP_FRAME_INTERVALS];
    int i;

    vpcm_log("Test: V.91 undeclared robbed-bit trunk forces safe negotiation (%s)", vpcm_law_to_str(law));

    /* Naive full-rate template and a peer that advertises a clean default
       DIL: only on-path detection can notice the robbed trunk. */
    vpcm_v91_session_init(&session, law);
    v91_init(&caller, law, V91_MODE_TRANSPARENT);
    v91_init(&answerer, law, V91_MODE_TRANSPARENT);
    v91_default_dil_init(&default_dil);
    vpcm_cp_init(&cp_template);
    cp_template.drn = 28;
    cp_template.codec_alaw = (law == V91_LAW_ALAW);
    vpcm_cp_enable_all_ucodes(cp_template.masks[0]);

    if (!vpcm_v91_session_run_startup(&session,
                                      &caller,
                                      &answerer,
                                      &default_dil,
                                      &cp_template,
                                      true,
                                      startup_buf,
                                      (int) sizeof(startup_buf),
                                      transport_buf,
                                      (int) sizeof(transport_buf),
                                      scr_buf,
                                      (int) sizeof(scr_buf),
                                      cp_buf,
                                      (int) sizeof(cp_buf),
                                      es_buf,
                                      (int) sizeof(es_buf),
                                      b1_buf,
                                      (int) sizeof(b1_buf),
                                      &report,
                                      &caller_tx,
                                      &caller_rx,
                                      &answerer_tx,
                                      &answerer_rx)) {
        fprintf(stderr, "V.91 robbed-trunk startup failed\n");
        return false;
    }
    if (!report.robbed_bit_detected || report.robbed_slot_mask != 0x20) {
        fprintf(stderr, "V.91 robbed-trunk startup missed detection (detected=%d mask=0x%02X)\n",
                report.robbed_bit_detected ? 1 : 0,
                report.robbed_slot_mask);
        return false;
    }
    if (report.adapted_drn != 19) {
        fprintf(stderr, "V.91 robbed-trunk startup selected drn=%u expected 19\n",
                report.adapted_drn);
        return false;
    }
    if (report.cp_ack.constellation_count != 2
        || report.cp_ack.dfi[VPCM_CP_FRAME_INTERVALS - 1] != 1
        || vpcm_cp_mask_population(report.cp_ack.masks[1]) != 64) {
        fprintf(stderr, "V.91 robbed-trunk startup did not restrict the robbed slot (constellations=%u dfi5=%u pop=%d)\n",
                report.cp_ack.constellation_count,
                report.cp_ack.dfi[VPCM_CP_FRAME_INTERVALS - 1],
                vpcm_cp_mask_population(report.cp_ack.masks[1]));
        return false;
    }

    /* The robbed slot carries only odd Ucodes (LSB 0), so robbing can change
       nothing but that slot's LSB, and only when the trunk writes a 1
       (V91_SIM_ROBBED_LSB); the receiver must still decode every byte. */
    for (i = 0; i < (int) sizeof(data_in); i++)
        data_in[i] = (uint8_t) (0xA5 ^ (i * 29));
    if (v91_tx_codewords(&caller_tx, pcm, (int) sizeof(pcm), data_in, (int) sizeof(data_in))
        != (int) sizeof(pcm)) {
        fprintf(stderr, "V.91 robbed-trunk data encode failed\n");
        return false;
    }
    vpcm_transport_robbed_bit_codewords(robbed_pcm, pcm, (int) sizeof(pcm));
    for (i = 0; i < (int) sizeof(pcm); i++) {
        uint8_t allowed = (i % 6 == 5) ? 0x01 : 0x00;

        if ((pcm[i] ^ robbed_pcm[i]) & ~allowed) {
            fprintf(stderr, "V.91 robbed-trunk transport changed more than the robbed LSB at codeword %d\n", i);
            return false;
        }
        if (i % 6 == 5 && (pcm[i] & 0x01)) {
            fprintf(stderr, "V.91 robbed-trunk data stream uses an LSB-1 codeword in the robbed slot at %d\n", i);
            return false;
        }
    }
    if (v91_rx_codewords(&answerer_rx, data_out, (int) sizeof(data_out), robbed_pcm, (int) sizeof(robbed_pcm))
        != (int) sizeof(data_out)
        || memcmp(data_in, data_out, sizeof(data_in)) != 0) {
        fprintf(stderr, "V.91 robbed-trunk data decode mismatch\n");
        return false;
    }

    /* A transparent 64 kbps request over the same trunk must clear down. */
    vpcm_v91_session_init(&session, law);
    v91_init(&caller, law, V91_MODE_TRANSPARENT);
    v91_init(&answerer, law, V91_MODE_TRANSPARENT);
    cp_template.transparent_mode_granted = true;
    if (vpcm_v91_session_run_startup(&session,
                                     &caller,
                                     &answerer,
                                     &default_dil,
                                     &cp_template,
                                     true,
                                     startup_buf,
                                     (int) sizeof(startup_buf),
                                     transport_buf,
                                     (int) sizeof(transport_buf),
                                     scr_buf,
                                     (int) sizeof(scr_buf),
                                     cp_buf,
                                     (int) sizeof(cp_buf),
                                     es_buf,
                                     (int) sizeof(es_buf),
                                     b1_buf,
                                     (int) sizeof(b1_buf),
                                     &report,
                                     &caller_tx,
                                     &caller_rx,
                                     &answerer_tx,
                                     &answerer_rx)) {
        fprintf(stderr, "V.91 transparent 64k was granted on a robbed-bit trunk\n");
        return false;
    }

    /* The same transparent request on a clean trunk still runs at 64k. */
    vpcm_v91_session_init(&session, law);
    v91_init(&caller, law, V91_MODE_TRANSPARENT);
    v91_init(&answerer, law, V91_MODE_TRANSPARENT);
    if (!vpcm_v91_session_run_startup(&session,
                                      &caller,
                                      &answerer,
                                      &default_dil,
                                      &cp_template,
                                      false,
                                      startup_buf,
                                      (int) sizeof(startup_buf),
                                      transport_buf,
                                      (int) sizeof(transport_buf),
                                      scr_buf,
                                      (int) sizeof(scr_buf),
                                      cp_buf,
                                      (int) sizeof(cp_buf),
                                      es_buf,
                                      (int) sizeof(es_buf),
                                      b1_buf,
                                      (int) sizeof(b1_buf),
                                      &report,
                                      &caller_tx,
                                      &caller_rx,
                                      &answerer_tx,
                                      &answerer_rx)
        || report.robbed_bit_detected
        || report.adapted_drn != 28
        || !report.cp_ack.transparent_mode_granted) {
        fprintf(stderr, "V.91 transparent 64k failed on a clean trunk (detected=%d drn=%u transparent=%d)\n",
                report.robbed_bit_detected ? 1 : 0,
                report.adapted_drn,
                report.cp_ack.transparent_mode_granted ? 1 : 0);
        return false;
    }

    vpcm_log("PASS: V.91 undeclared robbed-bit trunk forces safe negotiation (%s, drn=19, slot 5 odd-restricted, transparent 64k denied)",
             vpcm_law_to_str(law));
    return true;
}

static bool test_v92_ja_strict_descriptor_parsing(void)
{
    v90_dil_desc_t profile;
    v90_dil_desc_t parsed;
    v92_ja_parse_meta_t meta;
    uint8_t v90_bits[512];
    uint8_t v92_bits[512];
    int v90_bit_len;
    int v92_bit_len;

    vpcm_log("Test: strict V.90/V.92 Ja descriptor parsing");

    vpcm_test_init_default_ja_profile(&profile);
    if (!v90_build_dil_descriptor_bits(v90_bits, (int) sizeof(v90_bits), &v90_bit_len, &profile)) {
        fprintf(stderr, "strict Ja parse test could not build V.90 descriptor bits\n");
        return false;
    }
    memset(&parsed, 0, sizeof(parsed));
    memset(&meta, 0, sizeof(meta));
    if (!v92_parse_ja_descriptor_strict(&parsed, v90_bits, v90_bit_len, &meta)) {
        fprintf(stderr, "strict Ja parser rejected valid V.90 descriptor\n");
        return false;
    }
    if (!meta.ok || meta.is_v92 || meta.bit_len != v90_bit_len || memcmp(&parsed, &profile, sizeof(parsed)) != 0) {
        fprintf(stderr, "strict Ja parser misreported valid V.90 descriptor (ok=%d v92=%d bit_len=%d expected=%d)\n",
                meta.ok ? 1 : 0,
                meta.is_v92 ? 1 : 0,
                meta.bit_len,
                v90_bit_len);
        return false;
    }

    if (!vpcm_build_v92_table20_bits(&profile, 0xFFFFu, 0x0007u, v92_bits, (int) sizeof(v92_bits), &v92_bit_len)) {
        fprintf(stderr, "strict Ja parse test could not build V.92 descriptor bits\n");
        return false;
    }
    memset(&parsed, 0, sizeof(parsed));
    memset(&meta, 0, sizeof(meta));
    if (!v92_parse_ja_descriptor_strict(&parsed, v92_bits, v92_bit_len, &meta)) {
        fprintf(stderr, "strict Ja parser rejected valid V.92 Table 20 descriptor\n");
        return false;
    }
    if (!meta.ok || !meta.is_v92 || meta.bit_len != v92_bit_len
        || meta.rate_mask_lo != 0xFFFFu || meta.rate_mask_hi != 0x0007u
        || memcmp(&parsed, &profile, sizeof(parsed)) != 0) {
        fprintf(stderr, "strict Ja parser misreported valid V.92 descriptor (ok=%d v92=%d bit_len=%d expected=%d masks=0x%04X/0x%04X)\n",
                meta.ok ? 1 : 0,
                meta.is_v92 ? 1 : 0,
                meta.bit_len,
                v92_bit_len,
                meta.rate_mask_lo,
                meta.rate_mask_hi);
        return false;
    }

    /* Exact CRC is required for strict V.92 parsing. */
    {
        uint8_t bad_crc[512];
        int crc_field_pos = v90_bit_len + 17;

        memcpy(bad_crc, v92_bits, sizeof(bad_crc));
        vpcm_test_put_bit(bad_crc, crc_field_pos, vpcm_test_get_bit(bad_crc, crc_field_pos) ^ 1);
        if (v92_parse_ja_descriptor_strict(&parsed, bad_crc, v92_bit_len, &meta)) {
            fprintf(stderr, "strict Ja parser accepted V.92 descriptor with corrupted CRC\n");
            return false;
        }
    }

    /* Modulo-12 zero fill is required for strict V.92 parsing. */
    {
        uint8_t bad_fill[512];
        int mandatory_fill_pos = (v90_bit_len - 17) + 16 + 1 + 16 + 1 + 16;
        int bad_fill_pos = (mandatory_fill_pos + 1 < v92_bit_len)
            ? (mandatory_fill_pos + 1)
            : mandatory_fill_pos;

        memcpy(bad_fill, v92_bits, sizeof(bad_fill));
        vpcm_test_put_bit(bad_fill, bad_fill_pos, 1);
        if (v92_parse_ja_descriptor_strict(&parsed, bad_fill, v92_bit_len, &meta)) {
            fprintf(stderr, "strict Ja parser accepted V.92 descriptor with bad modulo-12 fill\n");
            return false;
        }
    }

    vpcm_log("PASS: strict V.90/V.92 Ja descriptor parsing");
    return true;
}

static bool test_v90_v92_startup_contract_path(v91_law_t law)
{
    v8_parms_t caller_parms;
    v8_parms_t answer_parms;
    vpcm_v8_result_t caller_result;
    vpcm_v8_result_t answer_result;

    vpcm_log("Test: V.90/V.92 startup contract path (%s)", vpcm_law_to_str(law));

    init_v8_parms(&caller_parms, true, V8_MOD_V22 | V8_MOD_V34 | V8_MOD_V90, V8_PSTN_PCM_MODEM_V90_V92_ANALOGUE);
    init_v8_parms(&answer_parms, false, V8_MOD_V22 | V8_MOD_V34 | V8_MOD_V90, V8_PSTN_PCM_MODEM_V90_V92_DIGITAL);

    vpcm_log_session_sequence_header("Digital", "Analogue");
    vpcm_log_session_sequence_row("V.8 TX", "waiting for V.8", "waiting for V.8", "V.8 RX/TX");

    if (!run_v8_exchange(law, &caller_parms, &answer_parms, &caller_result, &answer_result, NULL))
        return false;
    if ((caller_result.result.jm_cm.modulations & V8_MOD_V90) == 0
        || (answer_result.result.jm_cm.modulations & V8_MOD_V90) == 0) {
        fprintf(stderr, "V.90/V.92 startup contract path V.8 modulation mismatch caller=0x%X answer=0x%X\n",
                caller_result.result.jm_cm.modulations,
                answer_result.result.jm_cm.modulations);
        return false;
    }
    vpcm_log_session_sequence_row("V.8 RX/ok", "waiting for Ez", "waiting for Ez", "V.8 RX/ok");
    vpcm_log_session_sequence_footer();

    return run_v90_v92_startup_contract_session(law,
                                                "clean line",
                                                false,
                                                0x92000000U ^ ((uint32_t) law << 8),
                                                NULL,
                                                10)
        && run_v90_v92_startup_contract_session(law,
                                                "startup echo estimate",
                                                true,
                                                0x92100000U ^ ((uint32_t) law << 8),
                                                NULL,
                                                10);
}

/*
 * The V.90/V.92 startup contract path drives two real SpanDSP V.34 modems
 * through a bare, full-duplex G.711 sample-swap loopback (vpcm_v90_transport_
 * linear), coupling our analogue Phase 3/4 engine to our digital one.
 *
 * This was skipped by default because the answering modem never completed the
 * Phase-2 INFO0->A/B->L1/L2->INFO1 handshake and the probe exhausted its chunk
 * budget.  It now runs end to end in both laws: Phase 2 completes, Phase 3
 * locks, and the digital side accepts CPt/CP demodulated off the wire.  It is
 * the only coverage that points our two roles at each other, and it is
 * deterministic and takes about half a second, so it runs by default.
 * VPCM_CONTRACT_PATH=0 skips it; --contract-path remains as an explicit enable.
 */
static bool run_v90_v92_startup_contract_path_or_skip(v91_law_t law)
{
    const char *env = getenv("VPCM_CONTRACT_PATH");

    (void)g_vpcm_contract_path;
    if (env != NULL && strcmp(env, "0") == 0) {
        vpcm_log("SKIP: V.90/V.92 startup contract path (%s) — disabled by "
                 "VPCM_CONTRACT_PATH=0",
                 vpcm_law_to_str(law));
        return true;
    }
    return test_v90_v92_startup_contract_path(law);
}

typedef struct {
    vpcm_v90_session_t *session;
    bool failed_in_data;
} vpcm_v90_contract_failure_ctx_t;

static bool vpcm_v90_contract_failure_simplex(void *user_data,
                                              v91_law_t law,
                                              bool digital_to_analogue,
                                              const uint8_t *tx_codewords,
                                              int codeword_len)
{
    (void)user_data;
    (void)law;
    (void)digital_to_analogue;
    (void)tx_codewords;
    (void)codeword_len;
    return true;
}

static bool vpcm_v90_contract_failure_duplex(void *user_data,
                                             const uint8_t *digital_tx_codewords,
                                             const uint8_t *analogue_tx_codewords,
                                             int codeword_len)
{
    vpcm_v90_contract_failure_ctx_t *ctx =
        (vpcm_v90_contract_failure_ctx_t *)user_data;

    (void)digital_tx_codewords;
    (void)analogue_tx_codewords;
    (void)codeword_len;
    if (ctx && ctx->session
        && ctx->session->state == VPCM_V90_MODEM_DATA) {
        ctx->failed_in_data = true;
        return false;
    }
    return true;
}

/* A startup contract is an all-or-cleardown operation.  Exercise the late
 * failure path, after native Phase 3/4 has returned both live V.34 endpoints
 * and the data buffers have been allocated.  This is the path that used to
 * leak the answer endpoint and leave the public session claiming DATA. */
static bool test_v90_startup_contract_failure_cleanup(void)
{
    vpcm_v90_session_t session;
    vpcm_v90_startup_contract_params_t params;
    vpcm_v90_startup_contract_io_t io;
    vpcm_v90_startup_contract_report_t report;
    vpcm_v90_contract_failure_ctx_t ctx;

    vpcm_log("Test: V.90 startup contract late-failure cleardown");
    memset(&params, 0, sizeof(params));
    params.law = V91_LAW_ULAW;
    params.v92_mode = true;
    params.seed_base = 0x90FA1100U;
    params.data_seconds = 1;
    memset(&io, 0, sizeof(io));
    memset(&report, 0, sizeof(report));
    memset(&ctx, 0, sizeof(ctx));
    ctx.session = &session;
    io.record_simplex_g711 = vpcm_v90_contract_failure_simplex;
    io.record_duplex_g711 = vpcm_v90_contract_failure_duplex;
    io.user_data = &ctx;

    if (vpcm_v90_session_run_startup_contract(&session, &params, &io, &report)) {
        fprintf(stderr, "V.90 startup contract accepted an injected data-recording failure\n");
        return false;
    }
    if (!ctx.failed_in_data
        || session.state != VPCM_V90_MODEM_CLEARDOWN
        || session.data_mode_active) {
        fprintf(stderr,
                "V.90 startup contract failure state mismatch: injected=%d state=%s data=%d\n",
                ctx.failed_in_data ? 1 : 0,
                vpcm_v90_modem_state_to_str(session.state),
                session.data_mode_active ? 1 : 0);
        return false;
    }
    if (!report.phase2_completed || !report.phase4_native_analogue_completed) {
        fprintf(stderr,
                "V.90 startup contract discarded partial failure diagnostics: phase2=%d phase4=%d\n",
                report.phase2_completed ? 1 : 0,
                report.phase4_native_analogue_completed ? 1 : 0);
        return false;
    }
    vpcm_log("PASS: V.90 startup contract late failure enters CLEARDOWN");
    return true;
}

static bool test_v91_codeword_loopback(v91_law_t law)
{
    v91_state_t tx;
    v91_state_t rx;
    uint8_t input[TEST_PAYLOAD_LEN];
    uint8_t g711[TEST_CHUNK_MAX];
    uint8_t output[TEST_PAYLOAD_LEN];
    vpcm_channel_t pcm_channel;
    int in_pos;
    int out_pos;
    int chunk_seed;

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    v91_init(&rx, law, V91_MODE_TRANSPARENT);
    pcm_channel.law = law;
    pcm_channel.mode = VPCM_PATH_PCM_G711;
    vpcm_log("Test: V.91 codeword loopback over %s (%s)",
             vpcm_path_mode_to_str(pcm_channel.mode), vpcm_law_to_str(law));
    fill_pattern(input, TEST_PAYLOAD_LEN, 0x12345678U ^ (uint32_t) law);

    in_pos = 0;
    out_pos = 0;
    chunk_seed = 17;
    while (in_pos < TEST_PAYLOAD_LEN) {
        int want;
        int produced;
        int consumed;

        want = 1 + (chunk_seed % TEST_CHUNK_MAX);
        if (want > (TEST_PAYLOAD_LEN - in_pos))
            want = TEST_PAYLOAD_LEN - in_pos;
        chunk_seed = (chunk_seed * 73 + 19) % 997;

        produced = v91_tx_codewords(&tx, g711, TEST_CHUNK_MAX, input + in_pos, want);
        vpcm_transport_codewords(pcm_channel, g711, g711, produced);
        consumed = v91_rx_codewords(&rx, output + out_pos, TEST_PAYLOAD_LEN - out_pos, g711, produced);
        if (chunk_seed == 17 || ((in_pos / TEST_CHUNK_MAX) % 16) == 0) {
            vpcm_trace("V.91 codeword loopback progress: in=%d out=%d chunk=%d",
                       in_pos, out_pos, want);
        }
        if (produced != want || consumed != want) {
            fprintf(stderr, "V.91 codeword loopback length mismatch: tx=%d rx=%d want=%d\n",
                    produced, consumed, want);
            return false;
        }

        in_pos += want;
        out_pos += consumed;
    }

    vpcm_log("PASS: V.91 codeword loopback over %s (%s), payload=%d bytes",
             vpcm_path_mode_to_str(pcm_channel.mode), vpcm_law_to_str(law), TEST_PAYLOAD_LEN);
    return expect_equal("V.91 codeword loopback", input, output, TEST_PAYLOAD_LEN);
}

static bool test_v91_startup_primitives(v91_law_t law)
{
    v91_state_t tx;
    v91_state_t rx;
    uint8_t silence[V91_PHASE1_SILENCE_SYMBOLS];
    uint8_t ez[V91_EZ_SYMBOLS];
    uint8_t expected_silence;
    uint8_t expected_ez;
    v91_info_frame_t info_tx;
    uint32_t random_state;
    int i;

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    v91_init(&rx, law, V91_MODE_TRANSPARENT);

    vpcm_log("Test: V.91 startup primitives over raw-G.711 (%s)", vpcm_law_to_str(law));

    if (v91_tx_phase1_silence_codewords(&tx, silence, (int) sizeof(silence)) != V91_PHASE1_SILENCE_SYMBOLS) {
        fprintf(stderr, "V.91 phase1 silence length mismatch\n");
        return false;
    }
    expected_silence = v91_ucode_to_codeword(law, 0, true);
    for (i = 0; i < V91_PHASE1_SILENCE_SYMBOLS; i++) {
        if (silence[i] != expected_silence) {
            fprintf(stderr, "V.91 phase1 silence mismatch at %d: %02X != %02X\n",
                    i, silence[i], expected_silence);
            return false;
        }
    }

    if (v91_tx_ez_codewords(&tx, ez, (int) sizeof(ez)) != V91_EZ_SYMBOLS) {
        fprintf(stderr, "V.91 Ez length mismatch\n");
        return false;
    }
    expected_ez = v91_ucode_to_codeword(law, 66, false);
    for (i = 0; i < V91_EZ_SYMBOLS; i++) {
        if (ez[i] != expected_ez) {
            fprintf(stderr, "V.91 Ez mismatch at %d: %02X != %02X\n",
                    i, ez[i], expected_ez);
            return false;
        }
    }

    memset(&info_tx, 0, sizeof(info_tx));
    info_tx.reserved_12_25 = 0x0000;
    info_tx.request_default_dil = true;
    info_tx.request_control_channel = false;
    info_tx.acknowledge_info_frame = false;
    info_tx.reserved_29_32 = 0x0;
    info_tx.max_tx_power = 0;
    info_tx.power_measured_after_digital_impairments = true;
    info_tx.tx_uses_alaw = (law == V91_LAW_ALAW);
    info_tx.request_transparent_mode = true;
    info_tx.cleardown_if_transparent_denied = true;

    if (!run_v91_info_roundtrip_case(&tx, &rx, "INFO", &info_tx, false))
        return false;

    info_tx.acknowledge_info_frame = true;
    if (!run_v91_info_roundtrip_case(&tx, &rx, "INFO'", &info_tx, true))
        return false;

    random_state = 0x91C0DE00U ^ (uint32_t) law;
    memset(&info_tx, 0, sizeof(info_tx));
    info_tx.reserved_12_25 = (uint16_t) (prng_next(&random_state) & 0x3FFFU);
    info_tx.request_default_dil = false;
    info_tx.request_control_channel = true;
    info_tx.acknowledge_info_frame = false;
    info_tx.reserved_29_32 = (uint8_t) (prng_next(&random_state) & 0x0FU);
    info_tx.max_tx_power = (uint8_t) (1 + (prng_next(&random_state) % 31U));
    info_tx.power_measured_after_digital_impairments = false;
    info_tx.tx_uses_alaw = (law == V91_LAW_ALAW);
    info_tx.request_transparent_mode = false;
    info_tx.cleardown_if_transparent_denied = false;
    if (!run_v91_info_roundtrip_case(&tx, &rx, "INFO variant (non-default/random power)", &info_tx, false))
        return false;

    vpcm_log("PASS: V.91 startup primitives over raw-G.711 (%s)", vpcm_law_to_str(law));
    return true;
}

static bool test_v91_linear_loopback(v91_law_t law)
{
    v91_state_t tx;
    v91_state_t rx;
    uint8_t input[TEST_PAYLOAD_LEN];
    uint8_t canonical[TEST_PAYLOAD_LEN];
    int16_t linear[TEST_CHUNK_MAX];
    uint8_t output[TEST_PAYLOAD_LEN];
    int in_pos;
    int out_pos;
    int chunk_seed;

    v91_init(&tx, law, V91_MODE_TRANSPARENT);
    v91_init(&rx, law, V91_MODE_TRANSPARENT);
    vpcm_log("Test: V.91 linear simulation loopback over analog-over-G.711 (%s)",
             vpcm_law_to_str(law));
    fill_pattern(input, TEST_PAYLOAD_LEN, 0xA5A55A5AU ^ (uint32_t) law);
    for (in_pos = 0; in_pos < TEST_PAYLOAD_LEN; in_pos++)
        canonical[in_pos] = canonical_codeword(law, input[in_pos]);

    in_pos = 0;
    out_pos = 0;
    chunk_seed = 29;
    while (in_pos < TEST_PAYLOAD_LEN) {
        int want;
        int produced;
        int consumed;

        want = 1 + (chunk_seed % TEST_CHUNK_MAX);
        if (want > (TEST_PAYLOAD_LEN - in_pos))
            want = TEST_PAYLOAD_LEN - in_pos;
        chunk_seed = (chunk_seed * 61 + 7) % 1009;

        produced = v91_tx_linear(&tx, linear, TEST_CHUNK_MAX, input + in_pos, want);
        consumed = v91_rx_linear(&rx, output + out_pos, TEST_PAYLOAD_LEN - out_pos, linear, produced);
        if (chunk_seed == 29 || ((in_pos / TEST_CHUNK_MAX) % 16) == 0) {
            vpcm_trace("V.91 linear loopback progress: in=%d out=%d chunk=%d",
                       in_pos, out_pos, want);
        }
        if (produced != want || consumed != want) {
            fprintf(stderr, "V.91 linear loopback length mismatch: tx=%d rx=%d want=%d\n",
                    produced, consumed, want);
            return false;
        }

        in_pos += want;
        out_pos += consumed;
    }

    vpcm_log("PASS: V.91 linear simulation loopback over analog-over-G.711 (%s), payload=%d bytes",
             vpcm_law_to_str(law), TEST_PAYLOAD_LEN);
    return expect_equal("V.91 linear loopback", canonical, output, TEST_PAYLOAD_LEN);
}

static bool test_v91_full_duplex(v91_law_t law)
{
    enum { VPCM_DUPLEX_STREAM_CAPACITY = 160 };
    v91_state_t a_tx;
    v91_state_t a_rx;
    v91_state_t b_tx;
    v91_state_t b_rx;
    vpcm_call_t caller;
    vpcm_call_t answerer;
    vpcm_call_params_t call_params;
    uint8_t caller_tx_storage[VPCM_DUPLEX_STREAM_CAPACITY];
    uint8_t caller_rx_storage[VPCM_DUPLEX_STREAM_CAPACITY];
    uint8_t answerer_tx_storage[VPCM_DUPLEX_STREAM_CAPACITY];
    uint8_t answerer_rx_storage[VPCM_DUPLEX_STREAM_CAPACITY];
    uint8_t a_input[TEST_PAYLOAD_LEN];
    uint8_t b_input[TEST_PAYLOAD_LEN];
    uint8_t a_output[TEST_PAYLOAD_LEN];
    uint8_t b_output[TEST_PAYLOAD_LEN];
    uint8_t a_to_b[160];
    uint8_t b_to_a[160];
    int a_in_pos;
    int b_in_pos;
    int a_out_pos;
    int b_out_pos;
    int stride;

    v91_init(&a_tx, law, V91_MODE_TRANSPARENT);
    v91_init(&a_rx, law, V91_MODE_TRANSPARENT);
    v91_init(&b_tx, law, V91_MODE_TRANSPARENT);
    v91_init(&b_rx, law, V91_MODE_TRANSPARENT);
    memset(&call_params, 0, sizeof(call_params));
    call_params.law = law;
    call_params.sample_rate = 8000;
    call_params.frame_samples = 64;
    call_params.caller_id = "caller";
    call_params.callee_id = "answerer";
    call_params.label = "loopback";
    if (!vpcm_call_init(&caller,
                        &call_params,
                        caller_tx_storage,
                        sizeof(caller_tx_storage),
                        caller_rx_storage,
                        sizeof(caller_rx_storage))
        || !vpcm_call_init(&answerer,
                           &call_params,
                           answerer_tx_storage,
                           sizeof(answerer_tx_storage),
                           answerer_rx_storage,
                           sizeof(answerer_rx_storage))) {
        fprintf(stderr, "V.91 full duplex call object init failed\n");
        return false;
    }
    vpcm_log("Test: V.91 full duplex loopback over raw-G.711 (%s)", vpcm_law_to_str(law));

    fill_pattern(a_input, TEST_PAYLOAD_LEN, 0xCAFEBABEU ^ (uint32_t) law);
    fill_pattern(b_input, TEST_PAYLOAD_LEN, 0x0BADF00DU ^ (uint32_t) law);

    a_in_pos = 0;
    b_in_pos = 0;
    a_out_pos = 0;
    b_out_pos = 0;
    stride = 97;

    while (a_in_pos < TEST_PAYLOAD_LEN || b_in_pos < TEST_PAYLOAD_LEN) {
        int a_want;
        int b_want;
        int a_prod;
        int b_prod;
        int a_cons;
        int b_cons;

        a_want = (a_in_pos < TEST_PAYLOAD_LEN) ? stride : 0;
        b_want = (b_in_pos < TEST_PAYLOAD_LEN) ? (stride + 23) : 0;
        if (a_want > (int) sizeof(a_to_b))
            a_want = (int) sizeof(a_to_b);
        if (b_want > (int) sizeof(b_to_a))
            b_want = (int) sizeof(b_to_a);
        if (a_want > (TEST_PAYLOAD_LEN - a_in_pos))
            a_want = TEST_PAYLOAD_LEN - a_in_pos;
        if (b_want > (TEST_PAYLOAD_LEN - b_in_pos))
            b_want = TEST_PAYLOAD_LEN - b_in_pos;

        a_prod = v91_tx_codewords(&a_tx, a_to_b, 160, a_input + a_in_pos, a_want);
        b_prod = v91_tx_codewords(&b_tx, b_to_a, 160, b_input + b_in_pos, b_want);
        if ((a_prod > 0
             && !vpcm_call_transfer_codewords(&caller,
                                              &answerer,
                                              a_to_b,
                                              a_prod,
                                              false,
                                              a_to_b,
                                              sizeof(a_to_b)))
            || (b_prod > 0
                && !vpcm_call_transfer_codewords(&answerer,
                                                 &caller,
                                                 b_to_a,
                                                 b_prod,
                                                 false,
                                                 b_to_a,
                                                 sizeof(b_to_a)))) {
            fprintf(stderr, "V.91 full duplex stream transfer failed\n");
            return false;
        }
        a_cons = v91_rx_codewords(&a_rx, a_output + a_out_pos, TEST_PAYLOAD_LEN - a_out_pos, b_to_a, b_prod);
        b_cons = v91_rx_codewords(&b_rx, b_output + b_out_pos, TEST_PAYLOAD_LEN - b_out_pos, a_to_b, a_prod);
        if (stride == 97 || ((a_in_pos / 512) != ((a_in_pos + a_want) / 512))) {
            vpcm_trace("V.91 full duplex progress: a_in=%d b_in=%d a_out=%d b_out=%d",
                       a_in_pos, b_in_pos, a_out_pos, b_out_pos);
        }

        if (a_cons != b_prod || b_cons != a_prod) {
            fprintf(stderr,
                    "V.91 full duplex length mismatch: A tx=%d B rx=%d, B tx=%d A rx=%d\n",
                    a_prod, b_cons, b_prod, a_cons);
            return false;
        }

        a_in_pos += a_want;
        b_in_pos += b_want;
        a_out_pos += a_cons;
        b_out_pos += b_cons;
        stride = (stride + 37) % 149 + 1;
    }

    vpcm_log("PASS: V.91 full duplex loopback over raw-G.711 (%s), payload=%d bytes each way",
             vpcm_law_to_str(law), TEST_PAYLOAD_LEN);
    return expect_equal("V.91 full duplex A<-B", b_input, a_output, TEST_PAYLOAD_LEN)
        && expect_equal("V.91 full duplex B<-A", a_input, b_output, TEST_PAYLOAD_LEN);
}

static bool test_v91_undeclared_robbed_trunk_e2e(v91_law_t law)
{
    v8_parms_t caller_parms;
    v8_parms_t answer_parms;
    v91_dil_desc_t clean_dil;
    vpcm_cp_frame_t naive_offer;
    vpcm_v91_startup_report_t report;

    vpcm_log("Test: V.91 undeclared robbed trunk full E2E (%s)", vpcm_law_to_str(law));

    /* Full call flow with a naive full-rate offer and a peer advertising a
       clean default DIL: only on-path detection during DIL reception can
       notice that the trunk robs bits. */
    init_v8_parms(&caller_parms, true, V8_MOD_V22 | V8_MOD_V34, V8_PSTN_PCM_MODEM_V91);
    init_v8_parms(&answer_parms, false, V8_MOD_V22 | V8_MOD_V34, V8_PSTN_PCM_MODEM_V91);
    v91_default_dil_init(&clean_dil);
    vpcm_cp_init(&naive_offer);
    naive_offer.drn = 28;
    naive_offer.codec_alaw = (law == V91_LAW_ALAW);
    vpcm_cp_enable_all_ucodes(naive_offer.masks[0]);

    memset(&report, 0, sizeof(report));
    if (!run_vpcm_full_phase_session(law,
                                     "V.91 undeclared robbed trunk E2E",
                                     "naive full-rate offer over robbed trunk",
                                     &caller_parms,
                                     &answer_parms,
                                     &naive_offer,
                                     true,
                                     &clean_dil,
                                     0x0B0B0000U ^ (uint32_t) law,
                                     1,
                                     &report)) {
        fprintf(stderr, "V.91 undeclared robbed trunk E2E call failed\n");
        return false;
    }
    if (!report.robbed_bit_detected
        || report.robbed_slot_mask != 0x20
        || report.adapted_drn != 19
        || report.cp_ack.transparent_mode_granted
        || report.cp_ack.dfi[VPCM_CP_FRAME_INTERVALS - 1] == 0
        || vpcm_cp_mask_population(report.cp_ack.masks[report.cp_ack.dfi[VPCM_CP_FRAME_INTERVALS - 1]]) != 64) {
        fprintf(stderr,
                "V.91 undeclared robbed trunk E2E negotiated unsafely (detected=%d mask=0x%02X drn=%u transparent=%d dfi5=%u)\n",
                report.robbed_bit_detected ? 1 : 0,
                report.robbed_slot_mask,
                report.adapted_drn,
                report.cp_ack.transparent_mode_granted ? 1 : 0,
                report.cp_ack.dfi[VPCM_CP_FRAME_INTERVALS - 1]);
        return false;
    }

    vpcm_log("PASS: V.91 undeclared robbed trunk full E2E (%s, ceiling drn=28 -> drn=19, slot 5 odd-restricted, data verified through robbing)",
             vpcm_law_to_str(law));
    return true;
}

static bool run_vpcm_session_suite(void)
{
    return test_v92_dil_rate_adaptation()
        && test_v91_dil_rate_adaptation()
        && test_v91_robbed_bit_detection(V91_LAW_ULAW)
        && test_v91_robbed_bit_detection(V91_LAW_ALAW)
        && test_v91_robbed_bit_session_rate_adaptation(V91_LAW_ULAW)
        && test_v91_robbed_bit_session_rate_adaptation(V91_LAW_ALAW)
        && test_v91_undeclared_robbed_trunk_e2e(V91_LAW_ULAW)
        && test_v91_undeclared_robbed_trunk_e2e(V91_LAW_ALAW)
        && test_v8_v90_startup_over_analog_g711(V91_LAW_ULAW)
        && test_v8_v90_startup_over_analog_g711(V91_LAW_ALAW)
        && (!g_vpcm_experimental_v90_info
            || (test_spandsp_v90_info_startup_over_analog_g711(V91_LAW_ULAW)
                && test_spandsp_v90_info_startup_over_analog_g711(V91_LAW_ALAW)))
        && test_v8_v91_advertisement_over_analog_g711(V91_LAW_ULAW)
        && test_v8_v91_advertisement_over_analog_g711(V91_LAW_ALAW)
        && test_v8_v92_qc_exchange_over_analog_g711(V91_LAW_ULAW)
        && test_v8_v92_qc_exchange_over_analog_g711(V91_LAW_ALAW)
        && test_v8_v92_unsolicited_qca_suppressed(V91_LAW_ULAW)
        && test_v8_v92_unsolicited_qca_suppressed(V91_LAW_ALAW)
        && test_v91_startup_to_data_robbed_bit(V91_LAW_ULAW)
        && test_v91_startup_to_data_robbed_bit(V91_LAW_ALAW)
        && test_v91_startup_to_data_robbed_bit_safe_rate(V91_LAW_ULAW)
        && test_v91_startup_to_data_robbed_bit_safe_rate(V91_LAW_ALAW)
        && test_v91_control_channel(V91_LAW_ULAW)
        && test_v91_control_channel(V91_LAW_ALAW)
        && run_v90_v92_startup_contract_path_or_skip(V91_LAW_ULAW)
        && run_v90_v92_startup_contract_path_or_skip(V91_LAW_ALAW)
        && test_v90_startup_contract_failure_cleanup();
}

/* Every robbed-bit case; run under each V91_SIM_ROBBED_LSB value by
 * tests/fast.list (the default suites run it with the bit cleared). */
static bool run_vpcm_robbed_suite(void)
{
    return test_vpcm_cp_robbed_bit_safe_profile()
        && test_v91_robbed_bit_signalling(V91_LAW_ULAW)
        && test_v91_robbed_bit_signalling(V91_LAW_ALAW)
        && test_v91_robbed_bit_detection(V91_LAW_ULAW)
        && test_v91_robbed_bit_detection(V91_LAW_ALAW)
        && test_v91_robbed_bit_session_rate_adaptation(V91_LAW_ULAW)
        && test_v91_robbed_bit_session_rate_adaptation(V91_LAW_ALAW)
        && test_v91_undeclared_robbed_trunk_e2e(V91_LAW_ULAW)
        && test_v91_undeclared_robbed_trunk_e2e(V91_LAW_ALAW)
        && test_v91_startup_to_data_robbed_bit(V91_LAW_ULAW)
        && test_v91_startup_to_data_robbed_bit(V91_LAW_ALAW)
        && test_v91_startup_to_data_robbed_bit_safe_rate(V91_LAW_ULAW)
        && test_v91_startup_to_data_robbed_bit_safe_rate(V91_LAW_ALAW);
}

static bool run_vpcm_primitive_suite(void)
{
    return test_vpcm_cp_robbed_bit_safe_profile()
        && test_v90_v34_rx_stage_isolation()
        && test_v90_v90cp_upstream_data_reconfiguration()
        && test_v90_adaptive_ja_acceptance()
        && test_v90_upstream_t3_b1_acquisition()
        && test_v90_upstream_t3_resync_request()
        && test_v92_ja_strict_descriptor_parsing()
        && test_v90_dil_generation_matches_section_8_4_1(V91_LAW_ULAW)
        && test_v90_dil_generation_matches_section_8_4_1(V91_LAW_ALAW)
        && test_v90_dil_termination(V91_LAW_ULAW)
        && test_v90_dil_termination(V91_LAW_ALAW)
        && test_v90_sd_round_trip_hold()
        && test_v90_smartlink_dil_profile()
        && test_v90_dil_rx_roundtrip(V91_LAW_ULAW)
        && test_v90_dil_rx_roundtrip(V91_LAW_ALAW)
        && test_v90_dil_rx_single_pass(V91_LAW_ULAW)
        && test_v90_dil_rx_single_pass(V91_LAW_ALAW)
        && test_v90_dil_impairment_measurement(V91_LAW_ULAW)
        && test_v90_dil_impairment_measurement(V91_LAW_ALAW)
        && test_v90_dil_analogue_noise(V91_LAW_ULAW)
        && test_v90_dil_analogue_noise(V91_LAW_ALAW)
        && test_v90_dil_constellation_tradeoff(V91_LAW_ULAW)
        && test_v90_dil_constellation_tradeoff(V91_LAW_ALAW)
        && test_v90_dil_presets(V91_LAW_ULAW)
        && test_v90_dil_presets(V91_LAW_ALAW)
        && test_v90_phase3_raw_codeword_parity(V91_LAW_ULAW)
        && test_v90_phase3_raw_codeword_parity(V91_LAW_ALAW)
        && test_v92_phase3_transitions()
        && test_v92_native_cpu_receiver()
        && test_v90_jd_resync_request(V91_LAW_ULAW)
        && test_v90_jd_resync_request(V91_LAW_ALAW)
        && test_v90_data_codeword_state(V91_LAW_ULAW)
        && test_v90_data_codeword_state(V91_LAW_ALAW)
        && test_v90_strict_receiver_events(V91_LAW_ULAW)
        && test_v90_strict_receiver_events(V91_LAW_ALAW)
        && test_v90_shaped_phase4(V91_LAW_ULAW)
        && test_v90_shaped_phase4(V91_LAW_ALAW)
        && test_v90_codec_output_constellation_mapping()
        && test_v90_smartlink_dummy_cpt_repair()
        && test_v90_strict_cp_bitstream_receiver(V91_LAW_ULAW)
        && test_v90_strict_cp_bitstream_receiver(V91_LAW_ALAW)
        && test_v90_cp_short_fill_back_to_back()
        && test_v90_cp_agere_shaping_zero()
        && test_v90_cp_false_sync_before_cp()
        && test_v90_negotiated_data_rates(V91_LAW_ULAW)
        && test_v90_negotiated_data_rates(V91_LAW_ALAW)
        && test_v90_spectral_shaping(V91_LAW_ULAW)
        && test_v90_spectral_shaping(V91_LAW_ALAW)
        && test_v92_suvd_codec_and_phase4()
        && test_v92_cpd_full_codec()
        && test_v92_upstream_modulus_frames()
        && test_v92_upstream_waveform_frames()
        && test_v92_upstream_rm()
        && test_v92_upstream_b1u_receiver(false)
        && test_v92_upstream_b1u_receiver(true)
        && test_v92_trn2u_loopback()
        && test_v92_native_cpu_phase4(V91_LAW_ULAW)
        && test_v92_native_cpu_phase4(V91_LAW_ALAW)
        && test_v92_late_ack_reaches_ed()
        && test_v91_codeword_loopback(V91_LAW_ULAW)
        && test_v91_codeword_loopback(V91_LAW_ALAW)
        && test_v91_training_deadlines()
        && test_v91_rx_capacity(V91_LAW_ULAW)
        && test_v91_rx_capacity(V91_LAW_ALAW)
        && test_v91_startup_primitives(V91_LAW_ULAW)
        && test_v91_startup_primitives(V91_LAW_ALAW)
        && test_v91_default_dil(V91_LAW_ULAW)
        && test_v91_default_dil(V91_LAW_ALAW)
        && test_v91_eu_and_frame_alignment(V91_LAW_ULAW)
        && test_v91_eu_and_frame_alignment(V91_LAW_ALAW)
        && test_v91_phil_and_scr_sequences(V91_LAW_ULAW)
        && test_v91_phil_and_scr_sequences(V91_LAW_ALAW)
        && test_v91_j_phil_recovery_sequences(V91_LAW_ULAW)
        && test_v91_j_phil_recovery_sequences(V91_LAW_ALAW)
        && test_v91_cp_exchange(V91_LAW_ULAW)
        && test_v91_cp_exchange(V91_LAW_ALAW)
        && test_v91_startup_to_b1_multirate(V91_LAW_ULAW)
        && test_v91_startup_to_b1_multirate(V91_LAW_ALAW)
        && test_v91_mapped_data_multirate(V91_LAW_ULAW)
        && test_v91_mapped_data_multirate(V91_LAW_ALAW)
        && test_v91_robbed_bit_signalling(V91_LAW_ULAW)
        && test_v91_robbed_bit_signalling(V91_LAW_ALAW)
        && test_v91_eu_startup_sequence(V91_LAW_ULAW)
        && test_v91_eu_startup_sequence(V91_LAW_ALAW)
        && test_v91_em_and_startup_sequence(V91_LAW_ULAW)
        && test_v91_em_and_startup_sequence(V91_LAW_ALAW)
        && test_v91_bilateral_info_tracking(V91_LAW_ALAW, V91_LAW_ULAW)
        && test_v91_linear_loopback(V91_LAW_ULAW)
        && test_v91_linear_loopback(V91_LAW_ALAW)
        && test_v91_full_duplex(V91_LAW_ULAW)
        && test_v91_full_duplex(V91_LAW_ALAW);
}

static int vpcm_decode_rx_codewords(v91_state_t *rx_state,
                                    const uint8_t *codewords,
                                    int codeword_len,
                                    uint8_t *rx_bytes,
                                    int rx_cap,
                                    int *rx_len,
                                    int *rx_codewords,
                                    int max_codewords_per_pull)
{
    uint8_t decoded[512];
    int cw_len;
    int decoded_cap;
    int consumed;

    if (!rx_state || !codewords || !rx_bytes || !rx_len || !rx_codewords)
        return 0;
    if (codeword_len <= 0 || *rx_len >= rx_cap)
        return 0;
    cw_len = codeword_len;
    if (max_codewords_per_pull > 0 && cw_len > max_codewords_per_pull)
        cw_len = max_codewords_per_pull;
    cw_len -= (cw_len % VPCM_CP_FRAME_INTERVALS);
    if (cw_len <= 0)
        return 0;
    decoded_cap = (int) sizeof(decoded);
    if (decoded_cap > (rx_cap - *rx_len))
        decoded_cap = rx_cap - *rx_len;
    if (decoded_cap <= 0)
        return 0;
    consumed = v91_rx_codewords(rx_state, decoded, decoded_cap, codewords, cw_len);
    if (consumed > 0) {
        memcpy(rx_bytes + *rx_len, decoded, (size_t) consumed);
        *rx_len += consumed;
    }
    *rx_codewords += cw_len;
    return consumed;
}

static void vpcm_g711_payload_to_linear(const uint8_t *payload,
                                        int payload_len,
                                        v91_law_t law,
                                        int16_t *linear)
{
    int i;

    if (!payload || !linear || payload_len <= 0)
        return;
    for (i = 0; i < payload_len; i++) {
        if (law == V91_LAW_ALAW)
            linear[i] = alaw_to_linear(payload[i]);
        else
            linear[i] = ulaw_to_linear(payload[i]);
    }
}

static void vpcm_linear_to_g711_payload(const int16_t *linear,
                                        int linear_len,
                                        v91_law_t law,
                                        uint8_t *payload)
{
    int i;

    if (!linear || !payload || linear_len <= 0)
        return;
    for (i = 0; i < linear_len; i++) {
        if (law == V91_LAW_ALAW)
            payload[i] = linear_to_alaw(linear[i]);
        else
            payload[i] = linear_to_ulaw(linear[i]);
    }
}

static void vpcm_pjsip_modem_reset(void)
{
    memset(&g_vpcm_pjsip_modem, 0, sizeof(g_vpcm_pjsip_modem));
}

static void vpcm_pjsip_modem_cleanup(void)
{
    if (g_vpcm_pjsip_modem.v8_state)
        v8_free(g_vpcm_pjsip_modem.v8_state);
    g_vpcm_pjsip_modem.v8_state = NULL;
    free(g_vpcm_pjsip_modem.tx_data);
    free(g_vpcm_pjsip_modem.expected_rx);
    free(g_vpcm_pjsip_modem.rx_data);
    free(g_vpcm_pjsip_modem.tx_codeword_stream);
    free(g_vpcm_pjsip_modem.startup_local_stream);
    free(g_vpcm_pjsip_modem.startup_remote_stream);
    free(g_vpcm_pjsip_modem.startup_remote_rx_stream);
    g_vpcm_pjsip_modem.tx_data = NULL;
    g_vpcm_pjsip_modem.expected_rx = NULL;
    g_vpcm_pjsip_modem.rx_data = NULL;
    g_vpcm_pjsip_modem.tx_codeword_stream = NULL;
    g_vpcm_pjsip_modem.startup_local_stream = NULL;
    g_vpcm_pjsip_modem.startup_remote_stream = NULL;
    g_vpcm_pjsip_modem.startup_remote_rx_stream = NULL;
    g_vpcm_pjsip_modem.initialized = false;
}

static bool vpcm_pjsip_build_startup_sequences(v91_law_t law)
{
    enum { VPCM_STARTUP_MAX_CODEWORDS = 8192 };
    v91_state_t caller;
    v91_state_t answerer;
    v91_info_frame_t caller_info;
    v91_info_frame_t answerer_info;
    v91_info_frame_t info_rx;
    uint8_t caller_stream[VPCM_STARTUP_MAX_CODEWORDS];
    uint8_t answerer_stream[VPCM_STARTUP_MAX_CODEWORDS];
    uint8_t buf[2048];
    int caller_len;
    int answerer_len;
    int len;
    int cp_offer_len;
    int cp_ack_len;
    int caller_startup_len;
    int answerer_startup_len;
    int i;
    int caller_stage_len[VPCM_STARTUP_STAGE_COUNT];
    int answerer_stage_len[VPCM_STARTUP_STAGE_COUNT];
    int *remote_stage_len;
    vpcm_cp_frame_t cp_offer;
    vpcm_cp_frame_t cp_rx;
    bool is_caller;

    v91_init(&caller, law, V91_MODE_TRANSPARENT);
    v91_init(&answerer, law, V91_MODE_TRANSPARENT);
    v91_default_dil_init(&g_vpcm_pjsip_modem.default_dil);

    memset(&caller_info, 0, sizeof(caller_info));
    caller_info.request_default_dil = true;
    caller_info.tx_uses_alaw = (law == V91_LAW_ALAW);
    caller_info.power_measured_after_digital_impairments = true;
    memset(&answerer_info, 0, sizeof(answerer_info));
    answerer_info.request_default_dil = true;
    answerer_info.tx_uses_alaw = (law == V91_LAW_ALAW);
    answerer_info.power_measured_after_digital_impairments = true;

    vpcm_cp_init_robbed_bit_safe_profile(&cp_offer, vpcm_cp_recommended_robbed_bit_drn(), false);
    cp_offer.acknowledge = false;
    g_vpcm_pjsip_modem.cp_ack = cp_offer;
    g_vpcm_pjsip_modem.cp_ack.acknowledge = true;
    g_vpcm_pjsip_modem.expected_remote_cp = (g_vpcm_pjsip_runtime.role == VPCM_PJSIP_ROLE_CALLER)
        ? g_vpcm_pjsip_modem.cp_ack
        : cp_offer;

    caller_len = 0;
    answerer_len = 0;
    for (i = 0; i < VPCM_STARTUP_STAGE_COUNT; i++)
        caller_stage_len[i] = answerer_stage_len[i] = 0;

    len = v91_tx_phase1_silence_codewords(&caller, buf, (int) sizeof(buf));
    if (len != V91_PHASE1_SILENCE_SYMBOLS)
        return false;
    memcpy(caller_stream + caller_len, buf, (size_t) len);
    caller_len += len;
    len = v91_tx_phase1_silence_codewords(&answerer, buf, (int) sizeof(buf));
    if (len != V91_PHASE1_SILENCE_SYMBOLS)
        return false;
    memcpy(answerer_stream + answerer_len, buf, (size_t) len);
    answerer_len += len;
    caller_stage_len[VPCM_STARTUP_STAGE_PHASE1] = V91_PHASE1_SILENCE_SYMBOLS;
    answerer_stage_len[VPCM_STARTUP_STAGE_PHASE1] = V91_PHASE1_SILENCE_SYMBOLS;

    len = v91_tx_ez_codewords(&caller, buf, (int) sizeof(buf));
    if (len != V91_EZ_SYMBOLS)
        return false;
    memcpy(caller_stream + caller_len, buf, (size_t) len);
    caller_len += len;
    len = v91_tx_ez_codewords(&answerer, buf, (int) sizeof(buf));
    if (len != V91_EZ_SYMBOLS)
        return false;
    memcpy(answerer_stream + answerer_len, buf, (size_t) len);
    answerer_len += len;
    caller_stage_len[VPCM_STARTUP_STAGE_EZ] = V91_EZ_SYMBOLS;
    answerer_stage_len[VPCM_STARTUP_STAGE_EZ] = V91_EZ_SYMBOLS;

    len = v91_tx_info_codewords(&caller, buf, (int) sizeof(buf), &caller_info);
    if (len != V91_INFO_SYMBOLS || !v91_rx_info_codewords(&answerer, buf, len, &info_rx))
        return false;
    memcpy(caller_stream + caller_len, buf, (size_t) len);
    caller_len += len;
    len = v91_tx_info_codewords(&answerer, buf, (int) sizeof(buf), &answerer_info);
    if (len != V91_INFO_SYMBOLS || !v91_rx_info_codewords(&caller, buf, len, &info_rx))
        return false;
    memcpy(answerer_stream + answerer_len, buf, (size_t) len);
    answerer_len += len;
    caller_stage_len[VPCM_STARTUP_STAGE_INFO] = V91_INFO_SYMBOLS;
    answerer_stage_len[VPCM_STARTUP_STAGE_INFO] = V91_INFO_SYMBOLS;

    len = v91_tx_startup_dil_sequence_codewords(&caller,
                                                buf,
                                                (int) sizeof(buf),
                                                &g_vpcm_pjsip_modem.default_dil,
                                                NULL);
    if (len <= 0)
        return false;
    caller_startup_len = len;
    memcpy(caller_stream + caller_len, buf, (size_t) len);
    caller_len += len;
    len = v91_tx_startup_dil_sequence_codewords(&answerer,
                                                buf,
                                                (int) sizeof(buf),
                                                &g_vpcm_pjsip_modem.default_dil,
                                                NULL);
    if (len <= 0)
        return false;
    answerer_startup_len = len;
    memcpy(answerer_stream + answerer_len, buf, (size_t) len);
    answerer_len += len;
    caller_stage_len[VPCM_STARTUP_STAGE_STARTUP_DIL] = caller_startup_len;
    answerer_stage_len[VPCM_STARTUP_STAGE_STARTUP_DIL] = answerer_startup_len;

    len = v91_tx_scr_codewords(&caller, buf, (int) sizeof(buf), 18);
    if (len != 18 || !v91_rx_scr_codewords(&answerer, buf, len, false))
        return false;
    memcpy(caller_stream + caller_len, buf, (size_t) len);
    caller_len += len;
    len = v91_tx_scr_codewords(&answerer, buf, (int) sizeof(buf), 18);
    if (len != 18 || !v91_rx_scr_codewords(&caller, buf, len, false))
        return false;
    memcpy(answerer_stream + answerer_len, buf, (size_t) len);
    answerer_len += len;
    caller_stage_len[VPCM_STARTUP_STAGE_SCR] = 18;
    answerer_stage_len[VPCM_STARTUP_STAGE_SCR] = 18;

    cp_offer_len = v91_tx_cp_codewords(&caller, buf, (int) sizeof(buf), &cp_offer, true);
    if (cp_offer_len <= 0 || !v91_rx_cp_codewords(&answerer, buf, cp_offer_len, &cp_rx, true))
        return false;
    memcpy(caller_stream + caller_len, buf, (size_t) cp_offer_len);
    caller_len += cp_offer_len;
    cp_ack_len = v91_tx_cp_codewords(&answerer, buf, (int) sizeof(buf), &g_vpcm_pjsip_modem.cp_ack, true);
    if (cp_ack_len <= 0 || !v91_rx_cp_codewords(&caller, buf, cp_ack_len, &cp_rx, true))
        return false;
    memcpy(answerer_stream + answerer_len, buf, (size_t) cp_ack_len);
    answerer_len += cp_ack_len;

    caller_stage_len[VPCM_STARTUP_STAGE_CP] = cp_offer_len;
    answerer_stage_len[VPCM_STARTUP_STAGE_CP] = cp_ack_len;

    len = v91_tx_es_codewords(&caller, buf, (int) sizeof(buf));
    if (len != V91_ES_SYMBOLS || !v91_rx_es_codewords(&answerer, buf, len, true))
        return false;
    memcpy(caller_stream + caller_len, buf, (size_t) len);
    caller_len += len;
    len = v91_tx_es_codewords(&answerer, buf, (int) sizeof(buf));
    if (len != V91_ES_SYMBOLS || !v91_rx_es_codewords(&caller, buf, len, true))
        return false;
    memcpy(answerer_stream + answerer_len, buf, (size_t) len);
    answerer_len += len;
    caller_stage_len[VPCM_STARTUP_STAGE_ES] = V91_ES_SYMBOLS;
    answerer_stage_len[VPCM_STARTUP_STAGE_ES] = V91_ES_SYMBOLS;

    len = v91_tx_b1_codewords(&caller, buf, (int) sizeof(buf), &g_vpcm_pjsip_modem.cp_ack);
    if (len != V91_B1_SYMBOLS || !v91_rx_b1_codewords(&answerer, buf, len, &g_vpcm_pjsip_modem.cp_ack))
        return false;
    memcpy(caller_stream + caller_len, buf, (size_t) len);
    caller_len += len;
    len = v91_tx_b1_codewords(&answerer, buf, (int) sizeof(buf), &g_vpcm_pjsip_modem.cp_ack);
    if (len != V91_B1_SYMBOLS || !v91_rx_b1_codewords(&caller, buf, len, &g_vpcm_pjsip_modem.cp_ack))
        return false;
    memcpy(answerer_stream + answerer_len, buf, (size_t) len);
    answerer_len += len;
    caller_stage_len[VPCM_STARTUP_STAGE_B1] = V91_B1_SYMBOLS;
    answerer_stage_len[VPCM_STARTUP_STAGE_B1] = V91_B1_SYMBOLS;

    is_caller = (g_vpcm_pjsip_runtime.role == VPCM_PJSIP_ROLE_CALLER);
    remote_stage_len = is_caller ? answerer_stage_len : caller_stage_len;
    for (i = 0; i < VPCM_STARTUP_STAGE_COUNT; i++)
        g_vpcm_pjsip_modem.startup_stage_lengths[i] = remote_stage_len[i];
    g_vpcm_pjsip_modem.startup_stage_offsets[0] = 0;
    for (i = 1; i < VPCM_STARTUP_STAGE_COUNT; i++) {
        g_vpcm_pjsip_modem.startup_stage_offsets[i] =
            g_vpcm_pjsip_modem.startup_stage_offsets[i - 1]
            + g_vpcm_pjsip_modem.startup_stage_lengths[i - 1];
    }

    g_vpcm_pjsip_modem.startup_local_tx_len = is_caller ? caller_len : answerer_len;
    g_vpcm_pjsip_modem.startup_remote_total_len = is_caller ? answerer_len : caller_len;
    g_vpcm_pjsip_modem.startup_local_stream = (uint8_t *) malloc((size_t) g_vpcm_pjsip_modem.startup_local_tx_len);
    g_vpcm_pjsip_modem.startup_remote_stream = (uint8_t *) malloc((size_t) g_vpcm_pjsip_modem.startup_remote_total_len);
    g_vpcm_pjsip_modem.startup_remote_rx_stream = (uint8_t *) malloc((size_t) g_vpcm_pjsip_modem.startup_remote_total_len);
    if (!g_vpcm_pjsip_modem.startup_local_stream
        || !g_vpcm_pjsip_modem.startup_remote_stream
        || !g_vpcm_pjsip_modem.startup_remote_rx_stream)
        return false;
    if (is_caller) {
        memcpy(g_vpcm_pjsip_modem.startup_local_stream, caller_stream, (size_t) caller_len);
        memcpy(g_vpcm_pjsip_modem.startup_remote_stream, answerer_stream, (size_t) answerer_len);
    } else {
        memcpy(g_vpcm_pjsip_modem.startup_local_stream, answerer_stream, (size_t) answerer_len);
        memcpy(g_vpcm_pjsip_modem.startup_remote_stream, caller_stream, (size_t) caller_len);
    }
    g_vpcm_pjsip_modem.startup_local_tx_pos = 0;
    g_vpcm_pjsip_modem.startup_remote_rx_len = 0;
    g_vpcm_pjsip_modem.startup_rx_stage = 0;
    memset(g_vpcm_pjsip_modem.startup_remote_rx_stream, 0, (size_t) g_vpcm_pjsip_modem.startup_remote_total_len);
    g_vpcm_pjsip_modem.startup_timeout_packets = 20 * g_vpcm_pjsip_modem.packets_per_second;
    g_vpcm_pjsip_modem.startup_pkt_count = 0;
    return true;
}

static bool vpcm_pjsip_modem_prepare(v91_law_t law, int data_seconds, uint32_t seed,
                                     int packet_codewords_per_pull)
{
    int bytes_per_packet;
    int total_packets;
    int total_frames;
    int total_bits;
    int total_bytes;
    int total_codewords;
    uint32_t tx_seed;
    uint32_t rx_seed;
    logging_state_t *v8_log;

    if (data_seconds <= 0)
        data_seconds = 10;

    vpcm_pjsip_modem_reset();
    g_vpcm_pjsip_modem.law = law;
    g_vpcm_pjsip_modem.packet_codewords_per_pull = packet_codewords_per_pull;
    g_vpcm_pjsip_modem.packets_per_second = 8000 / packet_codewords_per_pull;
    if (g_vpcm_pjsip_modem.packets_per_second < 1)
        g_vpcm_pjsip_modem.packets_per_second = 1;
    g_vpcm_pjsip_modem.v8_negotiation_timeout_packets =
        15 * g_vpcm_pjsip_modem.packets_per_second;
    g_vpcm_pjsip_modem.post_v8_zero_preroll_packets = 0;
    g_vpcm_pjsip_modem.drain_packets = g_vpcm_pjsip_modem.packets_per_second;
    if (g_vpcm_pjsip_modem.drain_packets < 1)
        g_vpcm_pjsip_modem.drain_packets = 1;
    g_vpcm_pjsip_modem.last_v8_status = -1;

    vpcm_cp_init_robbed_bit_safe_profile(&g_vpcm_pjsip_modem.cp,
                                         vpcm_cp_recommended_robbed_bit_drn(),
                                         false);
    g_vpcm_pjsip_modem.v91_codewords_per_packet =
        (packet_codewords_per_pull / VPCM_CP_FRAME_INTERVALS) * VPCM_CP_FRAME_INTERVALS;
    if (g_vpcm_pjsip_modem.v91_codewords_per_packet <= 0)
        return false;

    bytes_per_packet = (g_vpcm_pjsip_modem.v91_codewords_per_packet
                        * ((int) g_vpcm_pjsip_modem.cp.drn + 20)) / 48;
    if (bytes_per_packet <= 0)
        return false;

    total_packets = data_seconds * g_vpcm_pjsip_modem.packets_per_second;
    if (total_packets < 1)
        total_packets = g_vpcm_pjsip_modem.packets_per_second;
    total_frames = total_packets * (g_vpcm_pjsip_modem.v91_codewords_per_packet / VPCM_CP_FRAME_INTERVALS);
    total_bits = total_frames * ((int) g_vpcm_pjsip_modem.cp.drn + 20);
    total_bytes = total_bits / 8;
    total_codewords = total_packets * g_vpcm_pjsip_modem.v91_codewords_per_packet;

    g_vpcm_pjsip_modem.bytes_per_packet = bytes_per_packet;
    g_vpcm_pjsip_modem.total_packets = total_packets;
    g_vpcm_pjsip_modem.total_bytes = total_bytes;
    g_vpcm_pjsip_modem.total_codewords = total_codewords;

    g_vpcm_pjsip_modem.tx_data = (uint8_t *) malloc((size_t) total_bytes);
    g_vpcm_pjsip_modem.expected_rx = (uint8_t *) malloc((size_t) total_bytes);
    g_vpcm_pjsip_modem.rx_data = (uint8_t *) malloc((size_t) total_bytes);
    g_vpcm_pjsip_modem.tx_codeword_stream = (uint8_t *) malloc((size_t) total_codewords);
    if (!g_vpcm_pjsip_modem.tx_data || !g_vpcm_pjsip_modem.expected_rx
        || !g_vpcm_pjsip_modem.rx_data || !g_vpcm_pjsip_modem.tx_codeword_stream) {
        vpcm_pjsip_modem_cleanup();
        return false;
    }
    memset(g_vpcm_pjsip_modem.rx_data, 0, (size_t) total_bytes);

    tx_seed = (g_vpcm_pjsip_runtime.role == VPCM_PJSIP_ROLE_CALLER) ? seed : (seed ^ 0xA55AA55AU);
    rx_seed = (g_vpcm_pjsip_runtime.role == VPCM_PJSIP_ROLE_CALLER) ? (seed ^ 0xA55AA55AU) : seed;
    g_vpcm_pjsip_modem.idle_codeword = v91_ucode_to_codeword(law, 0, true);

    fill_pattern(g_vpcm_pjsip_modem.tx_data, total_bytes, tx_seed);
    fill_pattern(g_vpcm_pjsip_modem.expected_rx, total_bytes, rx_seed);

    v91_init(&g_vpcm_pjsip_modem.tx_state, law, V91_MODE_TRANSPARENT);
    v91_init(&g_vpcm_pjsip_modem.rx_state, law, V91_MODE_TRANSPARENT);
    if (!vpcm_pjsip_build_startup_sequences(law)) {
        vpcm_pjsip_modem_cleanup();
        return false;
    }

    memset(&g_vpcm_pjsip_modem.v8_result, 0, sizeof(g_vpcm_pjsip_modem.v8_result));
    init_v8_parms(&g_vpcm_pjsip_modem.v8_parms,
                  g_vpcm_pjsip_runtime.role == VPCM_PJSIP_ROLE_CALLER,
                  V8_MOD_V22 | V8_MOD_V34,
                  V8_PSTN_PCM_MODEM_V91);
    g_vpcm_pjsip_modem.v8_state = v8_init(NULL,
                                          g_vpcm_pjsip_runtime.role == VPCM_PJSIP_ROLE_CALLER,
                                          &g_vpcm_pjsip_modem.v8_parms,
                                          vpcm_v8_result_handler,
                                          &g_vpcm_pjsip_modem.v8_result);
    if (!g_vpcm_pjsip_modem.v8_state) {
        vpcm_pjsip_modem_cleanup();
        return false;
    }
    if (g_vpcm_session_diag || g_vpcm_verbose) {
        v8_log = v8_get_logging_state(g_vpcm_pjsip_modem.v8_state);
        if (v8_log) {
            span_log_set_level(v8_log, SPAN_LOG_FLOW | SPAN_LOG_SHOW_TAG);
            span_log_set_tag(v8_log,
                             (g_vpcm_pjsip_runtime.role == VPCM_PJSIP_ROLE_CALLER)
                                 ? "V8-CALLER"
                                 : "V8-ANSWERER");
        }
    }

    g_vpcm_pjsip_modem.initialized = true;
    return true;
}

static void vpcm_pjsip_modem_fill_rtp_tx_payload(uint8_t *payload, int payload_len)
{
    int produced = 0;
    int frame_index;
    int codeword_index;
    int cw_off;
    int data_pkt = 0;
    bool sending_data;
    bool sending_v8;
    int16_t tx_linear[320];
    uint8_t tx_codewords[320];

    if (!payload || payload_len <= 0)
        return;
    if (!g_vpcm_pjsip_modem_lock)
        return;
    pj_mutex_lock(g_vpcm_pjsip_modem_lock);

    if (!g_vpcm_pjsip_modem.initialized || g_vpcm_pjsip_modem.failed || g_vpcm_pjsip_modem.completed) {
        memset(payload, 0xFF, (size_t) payload_len);
        pj_mutex_unlock(g_vpcm_pjsip_modem_lock);
        return;
    }

    if (payload_len > 320)
        payload_len = 320;
    if (g_vpcm_pjsip_modem.packet_codewords_per_pull != payload_len) {
        g_vpcm_pjsip_modem.failed = true;
        pj_mutex_unlock(g_vpcm_pjsip_modem_lock);
        return;
    }

    sending_v8 = !g_vpcm_pjsip_modem.v8_complete;
    sending_data = (g_vpcm_pjsip_modem.data_mode_active
                    && g_vpcm_pjsip_modem.data_tx_pkt < g_vpcm_pjsip_modem.total_packets);
    if (sending_data)
        data_pkt = g_vpcm_pjsip_modem.data_tx_pkt;

    if (sending_v8) {
        produced = v8_tx(g_vpcm_pjsip_modem.v8_state, tx_linear, payload_len);
        if (produced < 0)
            produced = 0;
        if (produced > payload_len)
            produced = payload_len;
        if (produced > 0)
            vpcm_linear_to_g711_payload(tx_linear, produced, g_vpcm_pjsip_modem.law, payload);
        if (produced < payload_len)
            memset(payload + produced, g_vpcm_pjsip_modem.idle_codeword, (size_t) (payload_len - produced));
        g_vpcm_pjsip_modem.startup_tx_pkt++;
        g_vpcm_pjsip_modem.v8_pkt_count++;
    } else if (!g_vpcm_pjsip_modem.data_mode_active) {
        int remain;
        int copy_len;

        memset(payload, g_vpcm_pjsip_modem.idle_codeword, (size_t) payload_len);
        remain = g_vpcm_pjsip_modem.startup_local_tx_len - g_vpcm_pjsip_modem.startup_local_tx_pos;
        if (remain > 0) {
            copy_len = remain;
            if (copy_len > payload_len)
                copy_len = payload_len;
            memcpy(payload,
                   g_vpcm_pjsip_modem.startup_local_stream + g_vpcm_pjsip_modem.startup_local_tx_pos,
                   (size_t) copy_len);
            g_vpcm_pjsip_modem.startup_local_tx_pos += copy_len;
        }
        g_vpcm_pjsip_modem.startup_pkt_count++;
    } else if (sending_data) {
        memset(payload, g_vpcm_pjsip_modem.idle_codeword, (size_t) payload_len);
        cw_off = data_pkt * g_vpcm_pjsip_modem.v91_codewords_per_packet;
        memcpy(tx_codewords,
               g_vpcm_pjsip_modem.tx_codeword_stream + cw_off,
               (size_t) g_vpcm_pjsip_modem.v91_codewords_per_packet);
        memcpy(payload, tx_codewords, (size_t) g_vpcm_pjsip_modem.v91_codewords_per_packet);
        g_vpcm_pjsip_modem.data_tx_pkt++;
        g_vpcm_pjsip_modem.tx_len += g_vpcm_pjsip_modem.bytes_per_packet;
        frame_index = (data_pkt * g_vpcm_pjsip_modem.v91_codewords_per_packet) / VPCM_CP_FRAME_INTERVALS;
        codeword_index = data_pkt * g_vpcm_pjsip_modem.v91_codewords_per_packet;
        if (g_vpcm_realtime
            && (data_pkt % g_vpcm_pjsip_modem.packets_per_second) == 0) {
            char tx_hex[64];
            vpcm_bytes_to_hex(tx_hex, sizeof(tx_hex), tx_codewords, 6);
            if (g_vpcm_pjsip_modem.have_last_rx_pcm) {
                char rx_pcm_hex[64];
                vpcm_bytes_to_hex(rx_pcm_hex, sizeof(rx_pcm_hex), g_vpcm_pjsip_modem.last_rx_pcm_sample, 6);
                if (g_vpcm_pjsip_modem.have_last_rx_decoded) {
                    char rx_data_hex[64];
                    char exp_data_hex[64];
                    bool chunk_ok = (memcmp(g_vpcm_pjsip_modem.last_rx_decoded_sample,
                                            g_vpcm_pjsip_modem.last_expected_sample, 6) == 0);
                    vpcm_bytes_to_hex(rx_data_hex, sizeof(rx_data_hex),
                                      g_vpcm_pjsip_modem.last_rx_decoded_sample, 6);
                    vpcm_bytes_to_hex(exp_data_hex, sizeof(exp_data_hex),
                                      g_vpcm_pjsip_modem.last_expected_sample, 6);
                    vpcm_log_e2e_phase("DATA",
                                       "frame=%d codeword=%d tx=[%s] rx_pcm=[%s] rx_data=[%s] expected=[%s] %s decoded_bytes=%d decoded_codewords=%d",
                                       frame_index, codeword_index, tx_hex, rx_pcm_hex, rx_data_hex, exp_data_hex,
                                       chunk_ok ? "OK" : "MISMATCH",
                                       g_vpcm_pjsip_modem.rx_len,
                                       g_vpcm_pjsip_modem.rx_codewords);
                } else {
                    vpcm_log_e2e_phase("DATA",
                                       "frame=%d codeword=%d tx=[%s] rx_pcm=[%s] rx_data=[pending] decoded_bytes=%d decoded_codewords=%d",
                                       frame_index, codeword_index, tx_hex, rx_pcm_hex,
                                       g_vpcm_pjsip_modem.rx_len, g_vpcm_pjsip_modem.rx_codewords);
                }
            }
        }
    } else {
        memset(payload, g_vpcm_pjsip_modem.idle_codeword, (size_t) payload_len);
        if (g_vpcm_pjsip_modem.data_started)
            g_vpcm_pjsip_modem.drain_seen_packets++;
    }

    if (g_vpcm_pjsip_modem.data_mode_active
        && g_vpcm_pjsip_modem.data_tx_pkt >= g_vpcm_pjsip_modem.total_packets
        && g_vpcm_pjsip_modem.drain_seen_packets >= g_vpcm_pjsip_modem.drain_packets) {
        g_vpcm_pjsip_modem.completed = true;
    }

    pj_mutex_unlock(g_vpcm_pjsip_modem_lock);
}

static void vpcm_pjsip_modem_handle_rtp_rx_payload(const uint8_t *payload, int payload_len)
{
    int n;
    int before;
    int added;
    int16_t rx_linear[320];

    if (!payload || payload_len <= 0)
        return;
    if (!g_vpcm_pjsip_modem_lock)
        return;
    pj_mutex_lock(g_vpcm_pjsip_modem_lock);

    if (!g_vpcm_pjsip_modem.initialized || g_vpcm_pjsip_modem.failed || g_vpcm_pjsip_modem.completed) {
        pj_mutex_unlock(g_vpcm_pjsip_modem_lock);
        return;
    }

    n = (payload_len < 6) ? payload_len : 6;
    memcpy(g_vpcm_pjsip_modem.last_rx_pcm_sample, payload, (size_t) n);
    if (n < 6)
        memset(g_vpcm_pjsip_modem.last_rx_pcm_sample + n, 0, (size_t) (6 - n));
    g_vpcm_pjsip_modem.have_last_rx_pcm = true;

    if (!g_vpcm_pjsip_modem.v8_complete) {
        g_vpcm_pjsip_modem.v8_rx_packets++;
        g_vpcm_pjsip_modem.v8_rx_bytes += payload_len;
        if (payload_len > 320)
            payload_len = 320;
        vpcm_g711_payload_to_linear(payload, payload_len, g_vpcm_pjsip_modem.law, rx_linear);
        v8_rx(g_vpcm_pjsip_modem.v8_state, rx_linear, payload_len);
        pj_mutex_unlock(g_vpcm_pjsip_modem_lock);
        return;
    }

    if (!g_vpcm_pjsip_modem.data_mode_active) {
        int room;
        int copy_len;

        room = g_vpcm_pjsip_modem.startup_remote_total_len - g_vpcm_pjsip_modem.startup_remote_rx_len;
        if (room > 0) {
            copy_len = payload_len;
            if (copy_len > room)
                copy_len = room;
            memcpy(g_vpcm_pjsip_modem.startup_remote_rx_stream + g_vpcm_pjsip_modem.startup_remote_rx_len,
                   payload,
                   (size_t) copy_len);
            g_vpcm_pjsip_modem.startup_remote_rx_len += copy_len;
        }
        while (!g_vpcm_pjsip_modem.failed
               && g_vpcm_pjsip_modem.startup_rx_stage < VPCM_STARTUP_STAGE_COUNT) {
            int stage = g_vpcm_pjsip_modem.startup_rx_stage;
            int off = g_vpcm_pjsip_modem.startup_stage_offsets[stage];
            int len = g_vpcm_pjsip_modem.startup_stage_lengths[stage];
            const uint8_t *stage_buf;

            if (g_vpcm_pjsip_modem.startup_remote_rx_len < (off + len))
                break;
            stage_buf = g_vpcm_pjsip_modem.startup_remote_rx_stream + off;
            if (stage == VPCM_STARTUP_STAGE_PHASE1 || stage == VPCM_STARTUP_STAGE_EZ
                || stage == VPCM_STARTUP_STAGE_STARTUP_DIL) {
                if (memcmp(stage_buf, g_vpcm_pjsip_modem.startup_remote_stream + off, (size_t) len) != 0) {
                    g_vpcm_pjsip_modem.failed = true;
                    break;
                }
                if (stage == VPCM_STARTUP_STAGE_STARTUP_DIL
                    && !v91_note_received_dil(&g_vpcm_pjsip_modem.rx_state,
                                              &g_vpcm_pjsip_modem.default_dil,
                                              NULL)) {
                    g_vpcm_pjsip_modem.failed = true;
                    break;
                }
            } else if (stage == VPCM_STARTUP_STAGE_INFO) {
                v91_info_frame_t info;
                if (!v91_rx_info_codewords(&g_vpcm_pjsip_modem.rx_state, stage_buf, len, &info)) {
                    g_vpcm_pjsip_modem.failed = true;
                    break;
                }
            } else if (stage == VPCM_STARTUP_STAGE_SCR) {
                if (!v91_rx_scr_codewords(&g_vpcm_pjsip_modem.rx_state, stage_buf, len, false)) {
                    g_vpcm_pjsip_modem.failed = true;
                    break;
                }
            } else if (stage == VPCM_STARTUP_STAGE_CP) {
                vpcm_cp_frame_t cp_rx;
                if (!v91_rx_cp_codewords(&g_vpcm_pjsip_modem.rx_state, stage_buf, len, &cp_rx, true)
                    || !vpcm_cp_frames_equal(&cp_rx, &g_vpcm_pjsip_modem.expected_remote_cp)) {
                    g_vpcm_pjsip_modem.failed = true;
                    break;
                }
            } else if (stage == VPCM_STARTUP_STAGE_ES) {
                if (!v91_rx_es_codewords(&g_vpcm_pjsip_modem.rx_state, stage_buf, len, true)) {
                    g_vpcm_pjsip_modem.failed = true;
                    break;
                }
            } else if (stage == VPCM_STARTUP_STAGE_B1) {
                if (!v91_rx_b1_codewords(&g_vpcm_pjsip_modem.rx_state, stage_buf, len, &g_vpcm_pjsip_modem.cp_ack)) {
                    g_vpcm_pjsip_modem.failed = true;
                    break;
                }
            }
            g_vpcm_pjsip_modem.startup_rx_stage++;
        }
        if (!g_vpcm_pjsip_modem.failed
            && g_vpcm_pjsip_modem.startup_rx_stage >= VPCM_STARTUP_STAGE_COUNT
            && g_vpcm_pjsip_modem.startup_local_tx_pos >= g_vpcm_pjsip_modem.startup_local_tx_len) {
            if (!v91_activate_data_mode(&g_vpcm_pjsip_modem.tx_state, &g_vpcm_pjsip_modem.cp_ack)
                || !v91_activate_data_mode(&g_vpcm_pjsip_modem.rx_state, &g_vpcm_pjsip_modem.cp_ack)
                || v91_tx_codewords(&g_vpcm_pjsip_modem.tx_state,
                                    g_vpcm_pjsip_modem.tx_codeword_stream,
                                    g_vpcm_pjsip_modem.total_codewords,
                                    g_vpcm_pjsip_modem.tx_data,
                                    g_vpcm_pjsip_modem.total_bytes) != g_vpcm_pjsip_modem.total_codewords) {
                g_vpcm_pjsip_modem.failed = true;
            } else {
                g_vpcm_pjsip_modem.data_mode_active = true;
                g_vpcm_pjsip_modem.data_started = true;
                vpcm_log_e2e_phase("V8", "V.91 startup complete from received symbols; entering mapped data mode");
                vpcm_log_e2e_phase("DATA",
                                   "mapped payload streaming active (codec=%s)",
                                   vpcm_expected_codec_name(g_vpcm_pjsip_modem.law));
            }
        }
        pj_mutex_unlock(g_vpcm_pjsip_modem_lock);
        return;
    }

    before = g_vpcm_pjsip_modem.rx_len;
    added = vpcm_decode_rx_codewords(&g_vpcm_pjsip_modem.rx_state,
                                     payload,
                                     payload_len,
                                     g_vpcm_pjsip_modem.rx_data,
                                     g_vpcm_pjsip_modem.total_bytes,
                                     &g_vpcm_pjsip_modem.rx_len,
                                     &g_vpcm_pjsip_modem.rx_codewords,
                                     g_vpcm_pjsip_modem.v91_codewords_per_packet);
    if (added > 0 && g_vpcm_pjsip_modem.rx_len > before) {
        n = (added < 6) ? added : 6;
        memcpy(g_vpcm_pjsip_modem.last_rx_decoded_sample, g_vpcm_pjsip_modem.rx_data + before, (size_t) n);
        if (n < 6)
            memset(g_vpcm_pjsip_modem.last_rx_decoded_sample + n, 0, (size_t) (6 - n));
        memcpy(g_vpcm_pjsip_modem.last_expected_sample, g_vpcm_pjsip_modem.expected_rx + before, (size_t) n);
        if (n < 6)
            memset(g_vpcm_pjsip_modem.last_expected_sample + n, 0, (size_t) (6 - n));
        g_vpcm_pjsip_modem.have_last_rx_decoded = true;
        if (!g_vpcm_pjsip_modem.remote_data_logged) {
            g_vpcm_pjsip_modem.remote_data_logged = true;
            vpcm_log_e2e_phase("DATA", "Remote payload detected during drain; decode stream starting");
        }
    }

    pj_mutex_unlock(g_vpcm_pjsip_modem_lock);
}

static bool vpcm_run_pjsip_payload_loop(v91_law_t law, int data_seconds, uint32_t seed)
{
    enum { DEFAULT_RTP_CODEWORDS_PER_PACKET = 160, V8_MAX_RESTARTS = 3 };
    const pjmedia_port_info *stream_info;
    int packet_codewords_per_pull;
    int status;
    int cmp_len;
    bool ok = false;
    if (!g_vpcm_pjsip_runtime.stream_port) {
        fprintf(stderr, "PJSIP stream port not available for passthrough media loop\n");
        return false;
    }
    packet_codewords_per_pull = DEFAULT_RTP_CODEWORDS_PER_PACKET;
    stream_info = &g_vpcm_pjsip_runtime.stream_port->info;
    if (stream_info
        && stream_info->fmt.type == PJMEDIA_TYPE_AUDIO
        && stream_info->fmt.detail_type == PJMEDIA_FORMAT_DETAIL_AUDIO) {
        unsigned spf = PJMEDIA_PIA_SPF(stream_info);
        if (spf > 0 && spf <= 320)
            packet_codewords_per_pull = (int) spf;
        vpcm_log("PJSIP stream format: srate=%u ptime=%ums bits=%u avg_bps=%u spf=%u",
                 PJMEDIA_PIA_SRATE(stream_info),
                 PJMEDIA_PIA_PTIME(stream_info),
                 PJMEDIA_PIA_BITS(stream_info),
                 PJMEDIA_PIA_AVG_BPS(stream_info),
                 spf);
    }
    if (packet_codewords_per_pull <= 0 || packet_codewords_per_pull > 320) {
        fprintf(stderr, "invalid PJSIP packet codewords=%d\n", packet_codewords_per_pull);
        return false;
    }

    if (!g_vpcm_pjsip_modem_lock) {
        if (!g_vpcm_pjsip_modem_pool)
            g_vpcm_pjsip_modem_pool = pjsua_pool_create("vpcm-modem", 1024, 1024);
        if (!g_vpcm_pjsip_modem_pool
            || pj_mutex_create_simple(g_vpcm_pjsip_modem_pool,
                                      "vpcm-modem-lock",
                                      &g_vpcm_pjsip_modem_lock) != PJ_SUCCESS) {
            fprintf(stderr, "failed to create PJSIP modem lock\n");
            return false;
        }
    }

    if (!vpcm_pjsip_modem_prepare(law, data_seconds, seed, packet_codewords_per_pull)) {
        fprintf(stderr, "failed to initialize raw RTP modem state\n");
        return false;
    }

    vpcm_log_e2e_phase("V8",
                       "In-call V.8 negotiation starting (law=%s, transcode=SpanDSP G.711<->linear, packet=%d samples)",
                       vpcm_law_to_str(law),
                       packet_codewords_per_pull);
    vpcm_log_e2e_phase("V8",
                       "local role=%s send_ci=%d answer_tone=%s",
                       vpcm_pjsip_role_to_str(g_vpcm_pjsip_runtime.role),
                       g_vpcm_pjsip_modem.v8_parms.send_ci ? 1 : 0,
                       modem_connect_tone_to_str(g_vpcm_pjsip_modem.v8_parms.modem_connect_tone));
    vpcm_log_e2e_phase("V8",
                       "Plan: after V.8, run receive-gated V.91 startup stages (Phase1/Ez/INFO/DIL/SCR/CP/Es/B1) and only enter data mode after remote stages validate");
    vpcm_log_e2e_phase("DATA",
                       "PJSIP transmit plan: role=%s seconds=%d packets=%d bytes=%d codewords=%d codec=%s (PJMEDIA passthrough stream)",
                       vpcm_pjsip_role_to_str(g_vpcm_pjsip_runtime.role),
                       data_seconds > 0 ? data_seconds : 10,
                       g_vpcm_pjsip_modem.total_packets,
                       g_vpcm_pjsip_modem.total_bytes,
                       g_vpcm_pjsip_modem.total_packets * g_vpcm_pjsip_modem.v91_codewords_per_packet,
                       vpcm_expected_codec_name(law));

    (void) seed;

    while (!g_vpcm_stop_requested && !g_vpcm_pjsip_runtime.call_disconnected) {
        pjsua_handle_events(10);
        pj_mutex_lock(g_vpcm_pjsip_modem_lock);
        if (!g_vpcm_pjsip_modem.v8_complete
            && g_vpcm_pjsip_modem.v8_result.seen
            && g_vpcm_pjsip_modem.v8_result.result.status != g_vpcm_pjsip_modem.last_v8_status) {
            status = g_vpcm_pjsip_modem.v8_result.result.status;
            g_vpcm_pjsip_modem.last_v8_status = status;
            vpcm_log_e2e_phase("V8",
                               "status=%s (%d) after %.2fs tx_packets=%d rx_packets=%d rx_bytes=%d",
                               v8_status_to_str(status),
                               status,
                               (double) g_vpcm_pjsip_modem.v8_pkt_count
                                   / (double) g_vpcm_pjsip_modem.packets_per_second,
                               g_vpcm_pjsip_modem.startup_tx_pkt,
                               g_vpcm_pjsip_modem.v8_rx_packets,
                               g_vpcm_pjsip_modem.v8_rx_bytes);
            if (status == V8_STATUS_V8_CALL) {
                vpcm_log_v8_result(vpcm_pjsip_role_to_str(g_vpcm_pjsip_runtime.role),
                                   &g_vpcm_pjsip_modem.v8_result.result);
                if (vpcm_v8_result_has_v91(&g_vpcm_pjsip_modem.v8_result.result)) {
                    g_vpcm_pjsip_modem.v8_complete = true;
                    vpcm_log_e2e_phase("V8",
                                       "V.8 result confirms V.91 PCM capability; beginning receive-gated V.91 startup exchange");
                } else {
                    fprintf(stderr,
                            "V.8 negotiated a call but not V.91 PCM mode: pcm=0x%X pstn=0x%X\n",
                            g_vpcm_pjsip_modem.v8_result.result.jm_cm.pcm_modem_availability,
                            g_vpcm_pjsip_modem.v8_result.result.jm_cm.pstn_access);
                    g_vpcm_pjsip_modem.failed = true;
                }
            } else if (status == V8_STATUS_FAILED
                       || status == V8_STATUS_NON_V8_CALL
                       || status == V8_STATUS_CALLING_TONE_RECEIVED
                       || status == V8_STATUS_FAX_CNG_TONE_RECEIVED) {
                if (g_vpcm_pjsip_modem.v8_restart_count < V8_MAX_RESTARTS) {
                    if (v8_restart(g_vpcm_pjsip_modem.v8_state,
                                   g_vpcm_pjsip_runtime.role == VPCM_PJSIP_ROLE_CALLER,
                                   &g_vpcm_pjsip_modem.v8_parms) != 0) {
                        g_vpcm_pjsip_modem.failed = true;
                    } else {
                        g_vpcm_pjsip_modem.v8_restart_count++;
                        memset(&g_vpcm_pjsip_modem.v8_result, 0, sizeof(g_vpcm_pjsip_modem.v8_result));
                        g_vpcm_pjsip_modem.last_v8_status = -1;
                        vpcm_log_e2e_phase("V8",
                                           "terminal status %s (%d) observed, restarting V.8 attempt %d/%d",
                                           v8_status_to_str(status),
                                           status,
                                           g_vpcm_pjsip_modem.v8_restart_count,
                                           V8_MAX_RESTARTS);
                    }
                } else {
                    fprintf(stderr,
                            "V.8 negotiation failed in-call after %d restarts: status=%s (%d)\n",
                            g_vpcm_pjsip_modem.v8_restart_count,
                            v8_status_to_str(status),
                            status);
                    g_vpcm_pjsip_modem.failed = true;
                }
            }
        }
        if (!g_vpcm_pjsip_modem.v8_complete
            && g_vpcm_pjsip_modem.v8_pkt_count >= g_vpcm_pjsip_modem.v8_negotiation_timeout_packets) {
            fprintf(stderr, "V.8 negotiation timed out in-call after %.1fs\n",
                    (double) g_vpcm_pjsip_modem.v8_pkt_count
                        / (double) g_vpcm_pjsip_modem.packets_per_second);
            g_vpcm_pjsip_modem.failed = true;
        }
        if (g_vpcm_pjsip_modem.v8_complete
            && !g_vpcm_pjsip_modem.data_mode_active
            && g_vpcm_pjsip_modem.startup_pkt_count >= g_vpcm_pjsip_modem.startup_timeout_packets) {
            fprintf(stderr, "V.91 startup timed out after %.1fs waiting for receive-gated stage completion\n",
                    (double) g_vpcm_pjsip_modem.startup_pkt_count
                        / (double) g_vpcm_pjsip_modem.packets_per_second);
            g_vpcm_pjsip_modem.failed = true;
        }
        if (g_vpcm_pjsip_modem.completed || g_vpcm_pjsip_modem.failed) {
            pj_mutex_unlock(g_vpcm_pjsip_modem_lock);
            break;
        }
        pj_mutex_unlock(g_vpcm_pjsip_modem_lock);
        vpcm_maybe_realtime_pace_samples(packet_codewords_per_pull);
    }

    pj_mutex_lock(g_vpcm_pjsip_modem_lock);
    if (!g_vpcm_pjsip_modem.failed) {
        cmp_len = (g_vpcm_pjsip_modem.rx_len < g_vpcm_pjsip_modem.total_bytes)
            ? g_vpcm_pjsip_modem.rx_len
            : g_vpcm_pjsip_modem.total_bytes;
        if (cmp_len > 0) {
            g_vpcm_pjsip_modem.bit_errors = vpcm_count_bit_errors(g_vpcm_pjsip_modem.expected_rx,
                                                                  g_vpcm_pjsip_modem.rx_data,
                                                                  cmp_len);
            g_vpcm_pjsip_modem.bits_checked = (uint64_t) cmp_len * 8ULL;
        }
        ok = (g_vpcm_pjsip_modem.v8_complete
              && cmp_len == g_vpcm_pjsip_modem.total_bytes
              && g_vpcm_pjsip_modem.bit_errors == 0);
    }

    if (!g_vpcm_pjsip_modem.v8_complete) {
        vpcm_log_e2e_phase("V8",
                           "V.8 completion was not observed before call stop (tx_packets=%d rx_packets=%d rx_bytes=%d restarts=%d)",
                           g_vpcm_pjsip_modem.startup_tx_pkt,
                           g_vpcm_pjsip_modem.v8_rx_packets,
                           g_vpcm_pjsip_modem.v8_rx_bytes,
                           g_vpcm_pjsip_modem.v8_restart_count);
    }
    vpcm_log("PJSIP payload stats: role=%s tx_bytes=%d expected_rx_bytes=%d actual_rx_bytes=%d rx_codewords=%d bits=%llu bit_errors=%llu ber=%.3e v8_complete=%s",
             vpcm_pjsip_role_to_str(g_vpcm_pjsip_runtime.role),
             g_vpcm_pjsip_modem.tx_len,
             g_vpcm_pjsip_modem.total_bytes,
             g_vpcm_pjsip_modem.rx_len,
             g_vpcm_pjsip_modem.rx_codewords,
             (unsigned long long) g_vpcm_pjsip_modem.bits_checked,
             (unsigned long long) g_vpcm_pjsip_modem.bit_errors,
             (g_vpcm_pjsip_modem.bits_checked == 0) ? 0.0
                 : ((double) g_vpcm_pjsip_modem.bit_errors / (double) g_vpcm_pjsip_modem.bits_checked),
             g_vpcm_pjsip_modem.v8_complete ? "yes" : "no");
    pj_mutex_unlock(g_vpcm_pjsip_modem_lock);

    vpcm_pjsip_modem_cleanup();
    return ok;
}

static bool run_v91_single_e2e_call_pjsip(v91_law_t law, int data_seconds, uint32_t seed)
{
    const char *role_env;
    const char *dest_uri_env;
    const char *account_id_env;
    const char *reg_uri_env;
    const char *auth_user_env;
    const char *auth_pass_env;
    const char *auth_realm_env;
    const char *local_port_env;
    const char *rtp_port_env;
    const char *rtp_range_env;
    const char *caller_number_env;
    const char *answerer_number_env;
    const char *domain_env;
    const char *dummy_uri_env;
    const char *wait_seconds_env;
    pjsua_config ua_cfg;
    pjsua_logging_config log_cfg;
    pjsua_media_config media_cfg;
    pjsua_transport_config tp_cfg;
    pjsua_acc_config acc_cfg;
    pjsua_call_setting call_opt;
    pjsua_transport_id tid;
    pjsua_acc_id acc_id;
    pj_str_t dst_uri;
    pj_status_t st;
    double start_wait;
    double wait_limit;
    int local_port;
    int rtp_port;
    int rtp_range;
    int wait_seconds;
    bool ok;
    bool wait_confirm_logged;
    bool using_dummy_uri;
    vpcm_pjsip_role_t role;
    char caller_id_buf[256];
    char answerer_id_buf[256];
    char dest_uri_buf[256];

#if !PJMEDIA_HAS_PASSTHROUGH_CODECS
    fprintf(stderr, "PJMEDIA passthrough codecs are not enabled in pjproject build\n");
    return false;
#endif
#if !PJMEDIA_HAS_PASSTHROUGH_CODEC_PCMU || !PJMEDIA_HAS_PASSTHROUGH_CODEC_PCMA
    fprintf(stderr, "PJMEDIA passthrough G.711 codecs (PCMU/PCMA) are not fully enabled\n");
    return false;
#endif

    role_env = getenv("VPCM_PJSIP_ROLE");
    role = vpcm_pjsip_parse_role(role_env);
    account_id_env = getenv("VPCM_PJSIP_ACCOUNT_ID");
    reg_uri_env = getenv("VPCM_PJSIP_REG_URI");
    auth_user_env = getenv("VPCM_PJSIP_AUTH_USER");
    auth_pass_env = getenv("VPCM_PJSIP_AUTH_PASS");
    auth_realm_env = getenv("VPCM_PJSIP_AUTH_REALM");
    local_port_env = getenv("VPCM_PJSIP_LOCAL_PORT");
    rtp_port_env = getenv("VPCM_PJSIP_RTP_PORT");
    rtp_range_env = getenv("VPCM_PJSIP_RTP_RANGE");
    caller_number_env = getenv("VPCM_PJSIP_CALLER_NUMBER");
    answerer_number_env = getenv("VPCM_PJSIP_ANSWERER_NUMBER");
    domain_env = getenv("VPCM_PJSIP_DOMAIN");
    dummy_uri_env = getenv("VPCM_PJSIP_DUMMY_URI");
    dest_uri_env = getenv("VPCM_PJSIP_DEST_URI");
    wait_seconds_env = getenv("VPCM_PJSIP_WAIT_SECONDS");

    local_port = 0;
    if (local_port_env && local_port_env[0] != '\0')
        local_port = atoi(local_port_env);
    rtp_port = 0;
    if (rtp_port_env && rtp_port_env[0] != '\0')
        rtp_port = atoi(rtp_port_env);
    rtp_range = 0;
    if (rtp_range_env && rtp_range_env[0] != '\0')
        rtp_range = atoi(rtp_range_env);
    wait_seconds = 60;
    if (wait_seconds_env && wait_seconds_env[0] != '\0') {
        wait_seconds = atoi(wait_seconds_env);
        if (wait_seconds < 5)
            wait_seconds = 5;
    }

    memset(caller_id_buf, 0, sizeof(caller_id_buf));
    memset(answerer_id_buf, 0, sizeof(answerer_id_buf));
    memset(dest_uri_buf, 0, sizeof(dest_uri_buf));
    using_dummy_uri = false;

    if ((!account_id_env || account_id_env[0] == '\0')
        && domain_env && domain_env[0] != '\0') {
        if (role == VPCM_PJSIP_ROLE_CALLER
            && caller_number_env && caller_number_env[0] != '\0') {
            snprintf(caller_id_buf, sizeof(caller_id_buf), "sip:%s@%s", caller_number_env, domain_env);
            account_id_env = caller_id_buf;
        } else if (role == VPCM_PJSIP_ROLE_ANSWERER
                   && answerer_number_env && answerer_number_env[0] != '\0') {
            snprintf(answerer_id_buf, sizeof(answerer_id_buf), "sip:%s@%s", answerer_number_env, domain_env);
            account_id_env = answerer_id_buf;
        }
    }

    if (role == VPCM_PJSIP_ROLE_CALLER) {
        if (!dest_uri_env || dest_uri_env[0] == '\0') {
            if (answerer_number_env && answerer_number_env[0] != '\0'
                && domain_env && domain_env[0] != '\0') {
                snprintf(dest_uri_buf, sizeof(dest_uri_buf), "sip:%s@%s", answerer_number_env, domain_env);
                dest_uri_env = dest_uri_buf;
            }
        }
        if (!dest_uri_env || dest_uri_env[0] == '\0') {
            if (dummy_uri_env && dummy_uri_env[0] != '\0') {
                dest_uri_env = dummy_uri_env;
            } else {
                dest_uri_env = "sip:dummy@127.0.0.1";
            }
            using_dummy_uri = true;
            vpcm_log("PJSIP destination not configured; using dummy URI %s", dest_uri_env);
        }
    }

    memset(&g_vpcm_pjsip_runtime, 0, sizeof(g_vpcm_pjsip_runtime));
    g_vpcm_pjsip_runtime.call_id = PJSUA_INVALID_ID;
    g_vpcm_pjsip_runtime.call_conf_port = -1;
    g_vpcm_pjsip_runtime.role = role;
    g_vpcm_pjsip_runtime.expected_law = law;

    st = pjsua_create();
    if (st != PJ_SUCCESS) {
        fprintf(stderr, "pjsua_create failed: %d\n", st);
        return false;
    }

    pjsua_config_default(&ua_cfg);
    pjsua_logging_config_default(&log_cfg);
    pjsua_media_config_default(&media_cfg);
    ua_cfg.max_calls = 4;
    ua_cfg.cb.on_incoming_call = &vpcm_pjsip_on_incoming_call;
    ua_cfg.cb.on_call_state = &vpcm_pjsip_on_call_state;
    ua_cfg.cb.on_call_media_state = &vpcm_pjsip_on_call_media_state;
    ua_cfg.cb.on_stream_created2 = &vpcm_pjsip_on_stream_created2;
    log_cfg.console_level = (g_vpcm_session_diag || g_vpcm_verbose) ? 4 : 3;
    media_cfg.no_vad = PJ_TRUE;
    media_cfg.enable_ice = PJ_FALSE;
    media_cfg.clock_rate = 8000;
    media_cfg.audio_frame_ptime = 20;
    media_cfg.channel_count = 1;

    st = pjsua_init(&ua_cfg, &log_cfg, &media_cfg);
    if (st != PJ_SUCCESS) {
        fprintf(stderr, "pjsua_init failed: %d\n", st);
        pjsua_destroy();
        return false;
    }

    pjsua_transport_config_default(&tp_cfg);
    if (local_port > 0)
        tp_cfg.port = (pj_uint16_t) local_port;
    st = pjsua_transport_create(PJSIP_TRANSPORT_UDP, &tp_cfg, &tid);
    if (st != PJ_SUCCESS) {
        fprintf(stderr, "pjsua_transport_create(UDP) failed: %d\n", st);
        pjsua_destroy();
        return false;
    }

    st = pjsua_start();
    if (st != PJ_SUCCESS) {
        fprintf(stderr, "pjsua_start failed: %d\n", st);
        pjsua_destroy();
        return false;
    }

    pjsua_set_null_snd_dev();

    st = vpcm_pjsip_register_g711_passthrough(law);
    if (st != PJ_SUCCESS) {
        fprintf(stderr, "unable to register G.711 passthrough codec set: %d\n", st);
        pjsua_destroy();
        return false;
    }

    st = vpcm_pjsip_set_g711_only_priorities(law);
    if (st != PJ_SUCCESS) {
        fprintf(stderr, "unable to enforce %s-only codec policy\n", vpcm_expected_codec_name(law));
        pjsua_destroy();
        return false;
    }

    if (account_id_env && account_id_env[0] != '\0') {
        pjsua_acc_config_default(&acc_cfg);
        if (rtp_port > 0)
            acc_cfg.rtp_cfg.port = (unsigned) rtp_port;
        if (rtp_range > 0)
            acc_cfg.rtp_cfg.port_range = (unsigned) rtp_range;
        acc_cfg.id = pj_str((char *) account_id_env);
        if (reg_uri_env && reg_uri_env[0] != '\0')
            acc_cfg.reg_uri = pj_str((char *) reg_uri_env);
        if (auth_user_env && auth_user_env[0] != '\0'
            && auth_pass_env && auth_pass_env[0] != '\0') {
            acc_cfg.cred_count = 1;
            acc_cfg.cred_info[0].scheme = pj_str((char *) "digest");
            acc_cfg.cred_info[0].realm = pj_str((char *) ((auth_realm_env && auth_realm_env[0] != '\0') ? auth_realm_env : "*"));
            acc_cfg.cred_info[0].username = pj_str((char *) auth_user_env);
            acc_cfg.cred_info[0].data_type = PJSIP_CRED_DATA_PLAIN_PASSWD;
            acc_cfg.cred_info[0].data = pj_str((char *) auth_pass_env);
        }
        st = pjsua_acc_add(&acc_cfg, PJ_TRUE, &acc_id);
    } else {
        pjsua_acc_config_default(&acc_cfg);
        if (rtp_port > 0)
            acc_cfg.rtp_cfg.port = (unsigned) rtp_port;
        if (rtp_range > 0)
            acc_cfg.rtp_cfg.port_range = (unsigned) rtp_range;
        acc_cfg.transport_id = tid;
        acc_cfg.allow_contact_rewrite = PJ_FALSE;
        acc_cfg.allow_via_rewrite = PJ_FALSE;
        acc_cfg.publish_enabled = PJ_FALSE;
        acc_cfg.register_on_acc_add = PJ_FALSE;
        acc_cfg.id = pj_str((char *) "sip:local@localhost");
        st = pjsua_acc_add_local(tid, PJ_TRUE, &acc_id);
    }
    if (st != PJ_SUCCESS) {
        fprintf(stderr, "pjsua account add failed: %d\n", st);
        pjsua_destroy();
        return false;
    }

    if (role == VPCM_PJSIP_ROLE_CALLER) {
        pjsua_call_setting_default(&call_opt);
        call_opt.aud_cnt = 1;
        call_opt.vid_cnt = 0;
        dst_uri = pj_str((char *) dest_uri_env);
        st = pjsua_call_make_call(acc_id, &dst_uri, &call_opt, NULL, NULL, &g_vpcm_pjsip_runtime.call_id);
        if (st != PJ_SUCCESS) {
            fprintf(stderr, "pjsua_call_make_call failed: %d\n", st);
            pjsua_destroy();
            return false;
        }
        vpcm_log("PJSIP caller started: caller=%s dest=%s law=%s codec_policy=%s-only passthrough",
                 (account_id_env && account_id_env[0] != '\0') ? account_id_env : "<local>",
                 dest_uri_env,
                 vpcm_law_to_str(law),
                 vpcm_expected_codec_name(law));
        if (rtp_port > 0) {
            vpcm_log("PJSIP RTP bind preference: port=%d range=%d", rtp_port, (rtp_range > 0) ? rtp_range : 0);
        }
    } else {
        vpcm_log("PJSIP answerer ready: account=%s wait=%ds law=%s codec_policy=%s-only passthrough",
                 (account_id_env && account_id_env[0] != '\0') ? account_id_env : "<local>",
                 wait_seconds,
                 vpcm_law_to_str(law),
                 vpcm_expected_codec_name(law));
        if (rtp_port > 0) {
            vpcm_log("PJSIP RTP bind preference: port=%d range=%d", rtp_port, (rtp_range > 0) ? rtp_range : 0);
        }
    }

    start_wait = vpcm_monotonic_seconds();
    wait_limit = (role == VPCM_PJSIP_ROLE_CALLER)
        ? (using_dummy_uri ? 5.0 : 30.0)
        : (double) wait_seconds;
    ok = false;
    wait_confirm_logged = false;
    while (!g_vpcm_stop_requested) {
        pjsua_handle_events(100);
        if (g_vpcm_pjsip_runtime.call_disconnected)
            break;
        if (g_vpcm_pjsip_runtime.call_confirmed
            && g_vpcm_pjsip_runtime.media_ready
            && g_vpcm_pjsip_runtime.media_codec_ok
            && g_vpcm_pjsip_runtime.stream_ready
            && g_vpcm_pjsip_runtime.stream_port) {
            ok = true;
            break;
        }
        if (!wait_confirm_logged
            && g_vpcm_pjsip_runtime.media_ready
            && !g_vpcm_pjsip_runtime.call_confirmed) {
            vpcm_log("PJSIP media is up but call is not CONFIRMED yet; delaying modem/V.8 start");
            wait_confirm_logged = true;
        }
        if ((vpcm_monotonic_seconds() - start_wait) > wait_limit)
            break;
    }

    if (ok)
        ok = vpcm_run_pjsip_payload_loop(law, data_seconds, seed);

    if (g_vpcm_pjsip_runtime.call_id != PJSUA_INVALID_ID
        && !g_vpcm_pjsip_runtime.call_disconnected) {
        pjsua_call_hangup(g_vpcm_pjsip_runtime.call_id, 0, NULL, NULL);
        start_wait = vpcm_monotonic_seconds();
        while (!g_vpcm_pjsip_runtime.call_disconnected
               && (vpcm_monotonic_seconds() - start_wait) < 5.0) {
            pjsua_handle_events(100);
        }
    }

    if (g_vpcm_pjsip_modem_lock) {
        pj_mutex_destroy(g_vpcm_pjsip_modem_lock);
        g_vpcm_pjsip_modem_lock = NULL;
    }
    if (g_vpcm_pjsip_modem_pool) {
        pj_pool_release(g_vpcm_pjsip_modem_pool);
        g_vpcm_pjsip_modem_pool = NULL;
    }

    pjsua_destroy();

    if (!ok) {
        if (g_vpcm_pjsip_runtime.call_disconnected) {
            fprintf(stderr, "PJSIP call ended before payload completion (status=%d)\n",
                    g_vpcm_pjsip_runtime.disconnect_code);
        } else if (!g_vpcm_pjsip_runtime.call_confirmed) {
            fprintf(stderr, "PJSIP call never reached CONFIRMED state before timeout\n");
        } else if (!g_vpcm_pjsip_runtime.stream_ready || !g_vpcm_pjsip_runtime.stream_port) {
            fprintf(stderr, "PJSIP media stream was not ready for payload transport\n");
        } else if (!g_vpcm_pjsip_runtime.media_codec_checked) {
            fprintf(stderr, "PJSIP media was never established/checked\n");
        } else {
            fprintf(stderr, "PJSIP media codec policy check failed\n");
        }
    } else {
        vpcm_log("PASS: V.91 pj-sip payload E2E role=%s (%s only, duration=%d s)",
                 vpcm_pjsip_role_to_str(role),
                 vpcm_expected_codec_name(law),
                 data_seconds > 0 ? data_seconds : 0);
    }

    return ok;
}

static bool run_v91_single_e2e_call(v91_law_t law, uint32_t seed, int data_seconds)
{
    v8_parms_t caller_parms;
    v8_parms_t answer_parms;
    vpcm_cp_frame_t cp_offer;

    if (g_vpcm_transport_backend == VPCM_TRANSPORT_PJ_SIP) {
        return run_v91_single_e2e_call_pjsip(law, data_seconds, seed);
    }

    init_v8_parms(&caller_parms, true, V8_MOD_V22 | V8_MOD_V34, V8_PSTN_PCM_MODEM_V91);
    init_v8_parms(&answer_parms, false, V8_MOD_V22 | V8_MOD_V34, V8_PSTN_PCM_MODEM_V91);

    /* Offer the maximum rate as a ceiling; startup rate adaptation caps it
       from the DIL analysis and the robbed-bit safe limit. */
    vpcm_cp_init_robbed_bit_safe_profile(&cp_offer, 28, false);
    return run_vpcm_full_phase_session(law,
                                       "V.91 single-call E2E",
                                       "robbed-bit-safe profile",
                                       &caller_parms,
                                       &answer_parms,
                                       &cp_offer,
                                       true,
                                       NULL,
                                       seed,
                                       data_seconds,
                                       NULL);
}

static bool run_v92_single_e2e_call(v91_law_t law, uint32_t seed, int data_seconds)
{
    enum { VPCM_SESSION_STREAM_CAPACITY = 8192 };
    const int caller_v92 = 0x45;
    const int answer_v92 = 0x46;
    v8_parms_t caller_parms;
    v8_parms_t answer_parms;
    vpcm_v8_result_t caller_result;
    vpcm_v8_result_t answer_result;
    vpcm_call_t caller_call;
    vpcm_call_t answerer_call;
    vpcm_call_pair_t call_pair;
    vpcm_call_params_t call_params;
    uint8_t *caller_tx_storage;
    uint8_t *caller_rx_storage;
    uint8_t *answerer_tx_storage;
    uint8_t *answerer_rx_storage;
    bool taps_attached;
    bool ok;

    if (g_vpcm_transport_backend != VPCM_TRANSPORT_LOOPBACK) {
        fprintf(stderr, "V.92 E2E call is currently implemented only for loopback transport\n");
        return false;
    }
    if (data_seconds <= 0)
        data_seconds = 10;

    caller_tx_storage = NULL;
    caller_rx_storage = NULL;
    answerer_tx_storage = NULL;
    answerer_rx_storage = NULL;
    taps_attached = false;
    ok = false;

    init_v8_parms(&caller_parms, true, V8_MOD_V22 | V8_MOD_V34 | V8_MOD_V90, V8_PSTN_PCM_MODEM_V90_V92_ANALOGUE);
    init_v8_parms(&answer_parms, false, V8_MOD_V22 | V8_MOD_V34 | V8_MOD_V90, V8_PSTN_PCM_MODEM_V90_V92_DIGITAL);
    caller_parms.v92 = caller_v92;
    answer_parms.v92 = answer_v92;

    memset(&call_params, 0, sizeof(call_params));
    call_params.law = law;
    call_params.sample_rate = 8000;
    call_params.frame_samples = 64;
    call_params.caller_id = "caller";
    call_params.callee_id = "answerer";
    call_params.label = "V.92 single-call E2E";

    caller_tx_storage = (uint8_t *) malloc(VPCM_SESSION_STREAM_CAPACITY);
    caller_rx_storage = (uint8_t *) malloc(VPCM_SESSION_STREAM_CAPACITY);
    answerer_tx_storage = (uint8_t *) malloc(VPCM_SESSION_STREAM_CAPACITY);
    answerer_rx_storage = (uint8_t *) malloc(VPCM_SESSION_STREAM_CAPACITY);
    if (!caller_tx_storage || !caller_rx_storage || !answerer_tx_storage || !answerer_rx_storage) {
        fprintf(stderr, "V.92 call object allocation failed\n");
        goto cleanup;
    }
    if (!vpcm_call_init(&caller_call,
                        &call_params,
                        caller_tx_storage,
                        VPCM_SESSION_STREAM_CAPACITY,
                        caller_rx_storage,
                        VPCM_SESSION_STREAM_CAPACITY)
        || !vpcm_call_init(&answerer_call,
                           &call_params,
                           answerer_tx_storage,
                           VPCM_SESSION_STREAM_CAPACITY,
                           answerer_rx_storage,
                           VPCM_SESSION_STREAM_CAPACITY)) {
        fprintf(stderr, "V.92 call object init failed\n");
        goto cleanup;
    }
    if (!vpcm_call_pair_init(&call_pair, &caller_call, &answerer_call, "V.92 single-call E2E")) {
        fprintf(stderr, "V.92 call pair init failed\n");
        goto cleanup;
    }
    if (!vpcm_call_pair_attach_taps(&call_pair, getenv("VPCM_G711_TAP_DIR"))) {
        fprintf(stderr, "V.92 tap setup failed\n");
        goto cleanup;
    }
    taps_attached = true;
    if (getenv("VPCM_G711_TAP_DIR"))
        vpcm_log_e2e_phase("CALL", "G.711 tap capture enabled in %s", getenv("VPCM_G711_TAP_DIR"));
    if (!vpcm_call_pair_drive_to_run(&call_pair, VPCM_CALL_RUN_V90_MODEM)) {
        fprintf(stderr, "V.92 call lifecycle progression failed\n");
        goto cleanup;
    }
    vpcm_log_call_pair_mode(&call_pair);
    vpcm_call_pair_set_v91_state(&call_pair, VPCM_V91_MODEM_V8);
    vpcm_log_call_pair_v91_state(&call_pair);
    if (!run_v8_exchange(law, &caller_parms, &answer_parms, &caller_result, &answer_result, &call_pair)) {
        fprintf(stderr, "V.92 V.8 call bring-up failed\n");
        goto cleanup;
    }
    if ((caller_result.result.jm_cm.modulations & V8_MOD_V90) == 0
        || (answer_result.result.jm_cm.modulations & V8_MOD_V90) == 0
        || (caller_result.result.jm_cm.pcm_modem_availability & V8_PSTN_PCM_MODEM_V90_V92_DIGITAL) == 0
        || (answer_result.result.jm_cm.pcm_modem_availability & V8_PSTN_PCM_MODEM_V90_V92_ANALOGUE) == 0) {
        fprintf(stderr, "V.92 V.8 capability result did not advertise the V.90/V.92 digital path\n");
        goto cleanup;
    }
    if (caller_result.result.v92 != answer_v92 || answer_result.result.v92 != caller_v92) {
        fprintf(stderr,
                "V.92 V.8 QC/QCA exchange mismatch caller_rx=0x%X answer_rx=0x%X expected caller=0x%X answer=0x%X\n",
                caller_result.result.v92,
                answer_result.result.v92,
                answer_v92,
                caller_v92);
        goto cleanup;
    }
    vpcm_log_e2e_phase("V8",
                       "V.92 QC/QCA exchange complete (caller_rx=0x%02X answer_rx=0x%02X)",
                       caller_result.result.v92,
                       answer_result.result.v92);
    vpcm_call_pair_set_v91_state(&call_pair, VPCM_V91_MODEM_INFO);
    vpcm_log_call_pair_v91_state(&call_pair);
    vpcm_log_e2e_phase("MODEL",
                       "V.92 startup/data contract begins after successful V.8 V.90/V.92 capability signalling");
    if (!run_v90_v92_startup_contract_session(law,
                                              "loopback clean line",
                                              false,
                                              seed,
                                              &call_pair,
                                              data_seconds)) {
        goto cleanup;
    }
    vpcm_call_pair_set_v91_state(&call_pair, VPCM_V91_MODEM_CLEARDOWN);
    vpcm_log_call_pair_v91_state(&call_pair);
    if (!vpcm_call_pair_drive_to_done(&call_pair)) {
        fprintf(stderr, "V.92 call hangup progression failed\n");
        goto cleanup;
    }
    vpcm_log_call_pair_state(&call_pair);
    ok = true;

cleanup:
    if (taps_attached)
        vpcm_call_pair_detach_taps(&call_pair);
    free(caller_tx_storage);
    free(caller_rx_storage);
    free(answerer_tx_storage);
    free(answerer_rx_storage);
    return ok;
}

static int run_v91_e2e_mode(v91_law_t law, int data_seconds)
{
    double start_wall;
    bool ok;
    uint32_t seed;

    seed = 0x09100000U ^ (uint32_t) law;
    if (data_seconds <= 0)
        data_seconds = 10;

    signal(SIGINT, vpcm_handle_sigint);
    signal(SIGTERM, vpcm_handle_sigint);
    g_vpcm_compact_e2e = true;
    start_wall = vpcm_monotonic_seconds();

    vpcm_log("V.91 E2E mode starting (law=%s, transport=%s, realtime=%s, data_seconds=%d)",
             vpcm_law_to_str(law),
             (g_vpcm_transport_backend == VPCM_TRANSPORT_LOOPBACK) ? "loopback" : "pj-sip",
             g_vpcm_realtime ? "on" : "off",
             data_seconds);

    if (g_vpcm_stop_requested) {
        vpcm_log("V.91 E2E finished: reason=cancelled before call start elapsed=%.1fs",
                 vpcm_monotonic_seconds() - start_wall);
        g_vpcm_compact_e2e = false;
        return 0;
    }

    vpcm_log("V.91 E2E call starting");
    ok = run_v91_single_e2e_call(law, seed, data_seconds);
    if (!ok) {
        vpcm_log("V.91 E2E finished: reason=call collapsed elapsed=%.1fs",
                 vpcm_monotonic_seconds() - start_wall);
        g_vpcm_compact_e2e = false;
        return 1;
    }

    if (g_vpcm_stop_requested) {
        vpcm_log("V.91 E2E finished: reason=cancelled elapsed=%.1fs",
                 vpcm_monotonic_seconds() - start_wall);
    } else {
        vpcm_log("V.91 E2E finished: reason=data duration reached elapsed=%.1fs",
                 vpcm_monotonic_seconds() - start_wall);
    }
    g_vpcm_compact_e2e = false;
    return 0;
}

static int run_v92_e2e_mode(v91_law_t law, int data_seconds)
{
    double start_wall;
    bool ok;
    uint32_t seed;

    seed = 0x09200000U ^ (uint32_t) law;
    if (data_seconds <= 0)
        data_seconds = 10;

    signal(SIGINT, vpcm_handle_sigint);
    signal(SIGTERM, vpcm_handle_sigint);
    g_vpcm_compact_e2e = true;
    start_wall = vpcm_monotonic_seconds();

    vpcm_log("V.92 E2E mode starting (law=%s, transport=%s, realtime=%s, data_seconds=%d)",
             vpcm_law_to_str(law),
             (g_vpcm_transport_backend == VPCM_TRANSPORT_LOOPBACK) ? "loopback" : "pj-sip",
             g_vpcm_realtime ? "on" : "off",
             data_seconds);

    if (g_vpcm_stop_requested) {
        vpcm_log("V.92 E2E finished: reason=cancelled before call start elapsed=%.1fs",
                 vpcm_monotonic_seconds() - start_wall);
        g_vpcm_compact_e2e = false;
        return 0;
    }

    vpcm_log("V.92 E2E call starting");
    ok = run_v92_single_e2e_call(law, seed, data_seconds);
    if (!ok) {
        vpcm_log("V.92 E2E finished: reason=call collapsed elapsed=%.1fs",
                 vpcm_monotonic_seconds() - start_wall);
        g_vpcm_compact_e2e = false;
        return 1;
    }

    if (g_vpcm_stop_requested) {
        vpcm_log("V.92 E2E finished: reason=cancelled elapsed=%.1fs",
                 vpcm_monotonic_seconds() - start_wall);
    } else {
        vpcm_log("V.92 E2E finished: reason=data duration reached elapsed=%.1fs",
                 vpcm_monotonic_seconds() - start_wall);
    }
    g_vpcm_compact_e2e = false;
    return 0;
}

int main(int argc, char **argv)
{
    const char *verbose_env;
    bool run_sessions;
    bool run_primitives;
    bool run_v91_e2e_call;
    bool run_v92_e2e_call;
    bool pcm_procedures = false;
    bool robbed_only = false;
    int v91_e2e_seconds;
    int v92_e2e_seconds;
    v91_law_t v91_e2e_law;
    v91_law_t v92_e2e_law;
    int i;

    /* These are frame- and sequence-level tests: they post CPt after the
       192T Ri floor of 9.4.1.1.  The live startup Ri is longer (v90.c,
       v90_ri_length()); keep the floor here unless the caller sets it. */
    setenv("V90_RI_MIN_SYMBOLS", "192", 0);

    verbose_env = getenv("VPCM_VERBOSE");
    g_vpcm_verbose = (verbose_env != NULL && verbose_env[0] != '\0' && strcmp(verbose_env, "0") != 0);
    run_sessions = true;
    run_primitives = false;
    run_v91_e2e_call = false;
    run_v92_e2e_call = false;
    v91_e2e_seconds = 0;
    v92_e2e_seconds = 0;
    v91_e2e_law = V91_LAW_ULAW;
    v92_e2e_law = V91_LAW_ULAW;
    g_vpcm_stop_requested = 0;

    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--pcm-procedure-tests") == 0) {
            pcm_procedures = true;
            run_sessions = run_primitives = false;
        } else if (strcmp(argv[i], "--all-tests") == 0) {
            run_sessions = true;
            run_primitives = true;
        } else if (strcmp(argv[i], "--robbed-tests") == 0) {
            robbed_only = true;
        } else if (strcmp(argv[i], "--primitive-tests") == 0) {
            run_sessions = false;
            run_primitives = true;
        } else if (strcmp(argv[i], "--session-only") == 0) {
            run_sessions = true;
            run_primitives = false;
        } else if (strcmp(argv[i], "--session-diag") == 0) {
            g_vpcm_session_diag = true;
        } else if (strcmp(argv[i], "--experimental-v90-info") == 0) {
            g_vpcm_experimental_v90_info = true;
        } else if (strcmp(argv[i], "--contract-path") == 0) {
            g_vpcm_contract_path = true;
        } else if (strcmp(argv[i], "--realtime") == 0) {
            g_vpcm_realtime = true;
        } else if (strcmp(argv[i], "--transport") == 0) {
            if (i + 1 >= argc) {
                fprintf(stderr, "--transport requires one of: loopback, pj-sip\n");
                return 2;
            }
            i++;
            if (strcmp(argv[i], "loopback") == 0) {
                g_vpcm_transport_backend = VPCM_TRANSPORT_LOOPBACK;
            } else if (strcmp(argv[i], "pj-sip") == 0) {
                g_vpcm_transport_backend = VPCM_TRANSPORT_PJ_SIP;
            } else {
                fprintf(stderr, "Unknown transport backend: %s\n", argv[i]);
                return 2;
            }
        } else if (strcmp(argv[i], "--v91-e2e-call") == 0) {
            run_v91_e2e_call = true;
            run_sessions = false;
            run_primitives = false;
        } else if (strcmp(argv[i], "--v92-e2e-call") == 0) {
            run_v92_e2e_call = true;
            run_sessions = false;
            run_primitives = false;
        } else if (strcmp(argv[i], "--v91-e2e-seconds") == 0) {
            char *end = NULL;
            long v;
            if (i + 1 >= argc) {
                fprintf(stderr, "--v91-e2e-seconds requires an integer argument\n");
                return 2;
            }
            i++;
            v = strtol(argv[i], &end, 10);
            if (end == NULL || *end != '\0' || v < 0 || v > 86400) {
                fprintf(stderr, "Invalid --v91-e2e-seconds value: %s (expected 0..86400)\n", argv[i]);
                return 2;
            }
            v91_e2e_seconds = (int) v;
        } else if (strcmp(argv[i], "--v92-e2e-seconds") == 0) {
            char *end = NULL;
            long v;
            if (i + 1 >= argc) {
                fprintf(stderr, "--v92-e2e-seconds requires an integer argument\n");
                return 2;
            }
            i++;
            v = strtol(argv[i], &end, 10);
            if (end == NULL || *end != '\0' || v < 0 || v > 86400) {
                fprintf(stderr, "Invalid --v92-e2e-seconds value: %s (expected 0..86400)\n", argv[i]);
                return 2;
            }
            v92_e2e_seconds = (int) v;
        } else if (strcmp(argv[i], "--v91-e2e-law") == 0) {
            if (i + 1 >= argc) {
                fprintf(stderr, "--v91-e2e-law requires one of: ulaw, alaw\n");
                return 2;
            }
            i++;
            if (strcmp(argv[i], "ulaw") == 0) {
                v91_e2e_law = V91_LAW_ULAW;
            } else if (strcmp(argv[i], "alaw") == 0) {
                v91_e2e_law = V91_LAW_ALAW;
            } else {
                fprintf(stderr, "Unknown --v91-e2e-law value: %s\n", argv[i]);
                return 2;
            }
        } else if (strcmp(argv[i], "--v92-e2e-law") == 0) {
            if (i + 1 >= argc) {
                fprintf(stderr, "--v92-e2e-law requires one of: ulaw, alaw\n");
                return 2;
            }
            i++;
            if (strcmp(argv[i], "ulaw") == 0) {
                v92_e2e_law = V91_LAW_ULAW;
            } else if (strcmp(argv[i], "alaw") == 0) {
                v92_e2e_law = V91_LAW_ALAW;
            } else {
                fprintf(stderr, "Unknown --v92-e2e-law value: %s\n", argv[i]);
                return 2;
            }
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            printf("Usage: %s [--session-only] [--primitive-tests] [--all-tests] [--session-diag] [--experimental-v90-info]\n", argv[0]);
            printf("  default           Run call-oriented end-to-end session tests only.\n");
            printf("  --primitive-tests Add focused primitive/component tests.\n");
            printf("  --pcm-procedure-tests  Focused V.90/V.92 V.8, Phase 2/4 and PCM receiver checks.\n");
            printf("  --all-tests       Run both session and primitive suites.\n");
            printf("  --robbed-tests    Only the robbed-bit cases (set V91_SIM_ROBBED_LSB=0/1/2).\n");
            printf("  --session-diag    Emit INFO/CP diagnostic tables during session tests.\n");
            printf("  --experimental-v90-info  Run the real SpanDSP V.90 INFO startup harness.\n");
            printf("  --contract-path   Run the V.90/V.92 startup contract path (on by default;\n");
            printf("                   couples our analogue Phase 3/4 engine to our digital one).\n");
            printf("                   Set VPCM_CONTRACT_PATH=0 to skip it.\n");
            printf("  --realtime        Pace G.711 transport at 8kHz wall clock instead of CPU speed.\n");
            printf("  --transport <loopback|pj-sip> Select test transport backend (default: loopback).\n");
            printf("                   pj-sip mode requires PJMEDIA passthrough and G.711 only.\n");
            printf("                   Env: VPCM_PJSIP_ROLE=<caller|answerer> (default caller),\n");
            printf("                        VPCM_PJSIP_DEST_URI (caller), VPCM_PJSIP_LOCAL_PORT,\n");
            printf("                        VPCM_PJSIP_ACCOUNT_ID, VPCM_PJSIP_REG_URI,\n");
            printf("                        VPCM_PJSIP_AUTH_USER, VPCM_PJSIP_AUTH_PASS, VPCM_PJSIP_AUTH_REALM.\n");
            printf("                        Optional dialplan inputs: VPCM_PJSIP_CALLER_NUMBER,\n");
            printf("                        VPCM_PJSIP_ANSWERER_NUMBER, VPCM_PJSIP_DOMAIN,\n");
            printf("                        VPCM_PJSIP_DUMMY_URI (caller default sip:dummy@127.0.0.1),\n");
            printf("                        VPCM_PJSIP_WAIT_SECONDS (answerer wait timeout, default 60).\n");
            printf("  --v91-e2e-call    Run V.91 single-call end-to-end mode (focus mode).\n");
            printf("  --v91-e2e-seconds <n> V.91 data transmit duration in seconds (default: 10).\n");
            printf("  --v91-e2e-law <ulaw|alaw> Set V.91 E2E law (default: ulaw).\n");
            printf("  --v92-e2e-call    Run V.92 single-call end-to-end mode over loopback.\n");
            printf("  --v92-e2e-seconds <n> V.92 data transmit duration in seconds (default: 10).\n");
            printf("  --v92-e2e-law <ulaw|alaw> Set V.92 E2E law (default: ulaw).\n");
            return 0;
        } else {
            fprintf(stderr, "Unknown option: %s\n", argv[i]);
            return 2;
        }
    }

    vpcm_log("PCM modem loopback harness starting (verbose=%s, session_diag=%s, sessions=%s, primitives=%s, experimental_v90_info=%s, contract_path=%s, realtime=%s, transport=%s, v91_e2e=%s, v92_e2e=%s)",
             g_vpcm_verbose ? "on" : "off",
             g_vpcm_session_diag ? "on" : "off",
             run_sessions ? "on" : "off",
             run_primitives ? "on" : "off",
             g_vpcm_experimental_v90_info ? "on" : "off",
             g_vpcm_contract_path ? "on" : "off",
             g_vpcm_realtime ? "on" : "off",
             (g_vpcm_transport_backend == VPCM_TRANSPORT_LOOPBACK) ? "loopback" : "pj-sip",
             run_v91_e2e_call ? "on" : "off",
             run_v92_e2e_call ? "on" : "off");

    if (pcm_procedures) {
        /* Keep directed datapump BER separate from startup/procedure coverage.
         * Native V.92 Phase 4 is exercised by its TRN2u peer, not the V.90
         * session's compatibility payload path. */
        return !(test_v8_v90_startup_over_analog_g711(V91_LAW_ULAW)
            && test_v8_v90_startup_over_analog_g711(V91_LAW_ALAW)
            && test_spandsp_v90_info_startup_over_analog_g711(V91_LAW_ULAW)
            && test_spandsp_v90_info_startup_over_analog_g711(V91_LAW_ALAW)
            && test_v8_v92_qc_exchange_over_analog_g711(V91_LAW_ULAW)
            && test_v8_v92_qc_exchange_over_analog_g711(V91_LAW_ALAW)
            && test_v92_phase3_transitions()
            && test_v92_native_cpu_receiver()
            && test_v92_trn2u_loopback()
            && test_v92_native_cpu_phase4(V91_LAW_ULAW)
            && test_v92_native_cpu_phase4(V91_LAW_ALAW)
            && test_v90_v92_startup_contract_path(V91_LAW_ULAW)
            && test_v90_v92_startup_contract_path(V91_LAW_ALAW));
    }

    if (run_v91_e2e_call) {
        return run_v91_e2e_mode(v91_e2e_law, v91_e2e_seconds);
    }
    if (run_v92_e2e_call) {
        return run_v92_e2e_mode(v92_e2e_law, v92_e2e_seconds);
    }

    if (robbed_only) {
        if (!run_vpcm_robbed_suite())
            return 1;
        puts("vpcm_loopback_test: OK");
        return 0;
    }
    if (run_sessions && !run_vpcm_session_suite())
        return 1;
    if (run_primitives && !run_vpcm_primitive_suite())
        return 1;

    vpcm_log("All PCM modem loopback tests passed");
    puts("vpcm_loopback_test: OK");
    return 0;
}
