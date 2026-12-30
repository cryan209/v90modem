/*
 * v42_link_test.c — deterministic two-ended tests for the vendored LAPM core.
 *
 * This intentionally uses only the public SpanDSP V.42 API.  Application
 * integration must not depend on spandsp/private/v42.h state values.
 */

#include <spandsp.h>
#include "v92_lapm_watch.h"

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define PAYLOAD_MAX 4096

typedef struct {
    uint8_t tx[PAYLOAD_MAX];
    int tx_len;
    int tx_pos;
    uint8_t rx[PAYLOAD_MAX];
    int rx_len;
    bool detecting;
    bool detection_succeeded;
    bool detection_unsupported;
    bool xid_negotiated;
    int xid_events, xid_updates;
    bool connected;
    bool disconnected;
    bool link_error;
    uint64_t tick;
    uint64_t unsupported_at;
} endpoint_t;

static int failures;

#define CHECK(condition, label) \
    do { \
        if (condition) { \
            printf("PASS: %s\n", label); \
        } else { \
            printf("FAIL: %s\n", label); \
            failures++; \
        } \
    } while (0)

static int get_payload(void *user_data, uint8_t *msg, int max_len)
{
    endpoint_t *ep = (endpoint_t *)user_data;
    int available = ep->tx_len - ep->tx_pos;

    if (available > max_len)
        available = max_len;
    if (available <= 0)
        return 0;
    memcpy(msg, ep->tx + ep->tx_pos, (size_t)available);
    ep->tx_pos += available;
    return available;
}

static void put_payload(void *user_data, const uint8_t *msg, int len)
{
    endpoint_t *ep = (endpoint_t *)user_data;
    int room;

    if (len <= 0 || msg == NULL)
        return;
    room = PAYLOAD_MAX - ep->rx_len;
    if (len > room)
        len = room;
    memcpy(ep->rx + ep->rx_len, msg, (size_t)len);
    ep->rx_len += len;
}

static void status_changed(void *user_data, int status)
{
    endpoint_t *ep = (endpoint_t *)user_data;

    switch (status) {
    case V42_STATUS_DETECTING:
        ep->detecting = true;
        break;
    case V42_STATUS_DETECTION_SUCCEEDED:
        ep->detection_succeeded = true;
        break;
    case V42_STATUS_DETECTION_UNSUPPORTED:
        ep->detection_unsupported = true;
        ep->unsupported_at = ep->tick;
        break;
    case V42_STATUS_XID_NEGOTIATED:
        ep->xid_negotiated = true;
        ep->xid_events++;
        break;
    case V42_STATUS_XID_UPDATED:
        ep->xid_updates++;
        break;
    case SIG_STATUS_LINK_CONNECTED:
        ep->connected = true;
        break;
    case SIG_STATUS_LINK_DISCONNECTED:
        ep->connected = false;
        ep->disconnected = true;
        break;
    case SIG_STATUS_LINK_ERROR:
        ep->link_error = true;
        break;
    default:
        break;
    }
}

static void init_payload(endpoint_t *ep, int len, uint32_t seed)
{
    memset(ep, 0, sizeof(*ep));
    ep->tx_len = len;
    for (int i = 0; i < len; i++) {
        seed = seed*1664525U + 1013904223U;
        ep->tx[i] = (uint8_t)(seed >> 24);
    }
}

static bool run_link_case(int bit_rate,
                          int payload_len,
                          int flip_period,
                          bool exercise_busy,
                          bool exercise_release,
                          int caller_options)
{
    endpoint_t caller_ep;
    endpoint_t answerer_ep;
    v42_state_t *caller = NULL;
    v42_state_t *answerer = NULL;
    v42_negotiated_parameters_t caller_xid;
    v42_negotiated_parameters_t answerer_xid;
    uint64_t max_ticks = (uint64_t)bit_rate*20U;
    uint64_t busy_release_tick = 0;
    bool busy_started = false;
    bool busy_released = false;
    bool far_busy_seen = false;
    bool release_started = false;
    bool ok = false;

    init_payload(&caller_ep, payload_len, 0xC011CA11U);
    init_payload(&answerer_ep, payload_len, 0xA45E42E2U);
    caller = v42_init(NULL, true, true,
                      get_payload, put_payload, &caller_ep);
    answerer = v42_init(NULL, false, true,
                        get_payload, put_payload, &answerer_ep);
    if (!caller || !answerer)
        goto done;
    v42_set_status_callback(caller, status_changed, &caller_ep);
    v42_set_status_callback(answerer, status_changed, &answerer_ep);
    if (v42_set_bit_rate(caller, bit_rate) != 0
        || v42_set_bit_rate(answerer, bit_rate) != 0
        || v42_get_bit_rate(caller) != bit_rate
        || v42_get_bit_rate(answerer) != bit_rate) {
        goto done;
    }
    if (caller_options)
        v42_set_xid_optional_functions_octets(caller, caller_options);
    v42_restart(caller);
    v42_restart(answerer);

    for (uint64_t tick = 1; tick <= max_ticks; tick++) {
        int caller_bit;
        int answerer_bit;
        bool inject = flip_period > 0
                   && caller_ep.connected && answerer_ep.connected;

        caller_ep.tick = tick;
        answerer_ep.tick = tick;
        caller_bit = v42_tx_bit(caller);
        if (inject && tick%(uint64_t)flip_period == 0 && caller_bit >= 0)
            caller_bit ^= 1;
        v42_rx_bit(answerer, caller_bit);

        answerer_bit = v42_tx_bit(answerer);
        if (inject && tick%(uint64_t)(flip_period + 137) == 0
            && answerer_bit >= 0) {
            answerer_bit ^= 1;
        }
        v42_rx_bit(caller, answerer_bit);

        if (exercise_busy && caller_ep.connected && answerer_ep.connected
            && !busy_started && answerer_ep.rx_len >= 128) {
            v42_set_local_busy_status(answerer, true);
            busy_started = true;
            /* Hold through T401 so the peer polls and observes RNR.  T401
               is 1000 ms plus three maximum frames at the line rate (1.38 s
               at 9600), so hold for 2.5 s. */
            busy_release_tick = tick + ((uint64_t)bit_rate*5U)/2U;
        }
        if (busy_started && v42_get_far_busy_status(caller))
            far_busy_seen = true;
        if (busy_started && !busy_released && tick >= busy_release_tick) {
            v42_set_local_busy_status(answerer, false);
            busy_released = true;
        }

        if (caller_ep.rx_len == payload_len
            && answerer_ep.rx_len == payload_len) {
            if (!exercise_release)
                break;
            if (!release_started) {
                v42_stop(caller);
                release_started = true;
            }
            if (caller_ep.disconnected && answerer_ep.disconnected)
                break;
        }
    }

    memset(&caller_xid, 0, sizeof(caller_xid));
    memset(&answerer_xid, 0, sizeof(answerer_xid));
    ok = caller_ep.detecting && answerer_ep.detecting
      && caller_ep.detection_succeeded && answerer_ep.detection_succeeded
      && caller_ep.xid_negotiated && answerer_ep.xid_negotiated
      && v42_get_negotiated_parameters(caller, &caller_xid) == 0
      && v42_get_negotiated_parameters(answerer, &answerer_xid) == 0
      && caller_xid.valid && answerer_xid.valid
      && caller_xid.xid_optional_functions_octets == (caller_options ? caller_options : 3)
      && answerer_xid.xid_optional_functions_octets == caller_xid.xid_optional_functions_octets
      && caller_xid.tx_n401 == 128 && caller_xid.rx_n401 == 128
      && answerer_xid.tx_n401 == 128 && answerer_xid.rx_n401 == 128
      && caller_xid.tx_window_size_k == 15
      && answerer_xid.tx_window_size_k == 15
      && caller_xid.compression_p0 == 0
      && answerer_xid.compression_p0 == 0
      && answerer_xid.compression_p1 == 512
      && answerer_xid.compression_p2 == 6
      && (exercise_release
          ? (caller_ep.disconnected && answerer_ep.disconnected)
          : (caller_ep.connected && answerer_ep.connected))
      && !caller_ep.detection_unsupported && !answerer_ep.detection_unsupported
      && !caller_ep.link_error && !answerer_ep.link_error
      && caller_ep.rx_len == answerer_ep.tx_len
      && answerer_ep.rx_len == caller_ep.tx_len
      && memcmp(caller_ep.rx, answerer_ep.tx, (size_t)answerer_ep.tx_len) == 0
      && memcmp(answerer_ep.rx, caller_ep.tx, (size_t)caller_ep.tx_len) == 0;
    if (exercise_busy)
        ok = ok && busy_started && busy_released && far_busy_seen;
    if (!ok && exercise_busy) {
        fprintf(stderr,
                "busy case: started=%d released=%d far_seen=%d connected=%d/%d rx=%d/%d errors=%d/%d\n",
                busy_started, busy_released, far_busy_seen,
                caller_ep.connected, answerer_ep.connected,
                caller_ep.rx_len, answerer_ep.rx_len,
                caller_ep.link_error, answerer_ep.link_error);
    }

done:
    if (caller)
        v42_free(caller);
    if (answerer)
        v42_free(answerer);
    return ok;
}

static bool run_detection_timeout_case(int bit_rate)
{
    endpoint_t ep;
    v42_state_t *caller;
    uint64_t expected = (uint64_t)bit_rate*750U/1000U;
    bool ok;

    init_payload(&ep, 0, 0);
    caller = v42_init(NULL, true, true, get_payload, put_payload, &ep);
    if (!caller)
        return false;
    v42_set_status_callback(caller, status_changed, &ep);
    if (v42_set_bit_rate(caller, bit_rate) != 0) {
        v42_free(caller);
        return false;
    }
    v42_restart(caller);
    for (uint64_t tick = 1; tick <= expected + 1; tick++) {
        ep.tick = tick;
        (void)v42_tx_bit(caller);
        if (ep.detection_unsupported)
            break;
    }
    ok = ep.detecting && ep.detection_unsupported
      && ep.unsupported_at == expected;
    v42_free(caller);
    return ok;
}

static bool run_sustained_outage_case(int bit_rate)
{
    endpoint_t caller_ep;
    endpoint_t answerer_ep;
    v42_state_t *caller = NULL;
    v42_state_t *answerer = NULL;
    /* An idle link may wait T403 (10 s), exhaust T401 retries, enter DISC,
     * and exhaust release retries, so allow the complete bounded sequence:
     * 10 s + 2 x (N400 + 1) x T401, and T401 is 2.5 s at 2400 bit/s. */
    uint64_t max_ticks = (uint64_t)bit_rate*50U;
    bool outage = false;
    bool ok = false;

    init_payload(&caller_ep, 2048, 0x0A7A6E11U);
    init_payload(&answerer_ep, 2048, 0x0A7A6E22U);
    caller = v42_init(NULL, true, true,
                      get_payload, put_payload, &caller_ep);
    answerer = v42_init(NULL, false, true,
                        get_payload, put_payload, &answerer_ep);
    if (!caller || !answerer)
        goto done;
    v42_set_status_callback(caller, status_changed, &caller_ep);
    v42_set_status_callback(answerer, status_changed, &answerer_ep);
    if (v42_set_bit_rate(caller, bit_rate) != 0
        || v42_set_bit_rate(answerer, bit_rate) != 0) {
        goto done;
    }
    v42_restart(caller);
    v42_restart(answerer);

    for (uint64_t tick = 1; tick <= max_ticks; tick++) {
        int caller_bit;
        int answerer_bit;

        caller_ep.tick = tick;
        answerer_ep.tick = tick;
        caller_bit = v42_tx_bit(caller);
        answerer_bit = v42_tx_bit(answerer);
        if (!outage) {
            v42_rx_bit(answerer, caller_bit);
            v42_rx_bit(caller, answerer_bit);
            if (caller_ep.connected && answerer_ep.connected
                && caller_ep.rx_len >= 128 && answerer_ep.rx_len >= 128) {
                outage = true;
            }
        }
        if (outage && caller_ep.disconnected && answerer_ep.disconnected)
            break;
    }

    ok = outage && caller_ep.disconnected && answerer_ep.disconnected
      && caller_ep.rx_len > 0 && answerer_ep.rx_len > 0
      && caller_ep.rx_len < caller_ep.tx_len
      && answerer_ep.rx_len < answerer_ep.tx_len
      && memcmp(caller_ep.rx, answerer_ep.tx, (size_t)caller_ep.rx_len) == 0
      && memcmp(answerer_ep.rx, caller_ep.tx, (size_t)answerer_ep.rx_len) == 0;
    if (!ok) {
        fprintf(stderr,
                "outage case: outage=%d disconnected=%d/%d connected=%d/%d rx=%d/%d errors=%d/%d\n",
                outage, caller_ep.disconnected, answerer_ep.disconnected,
                caller_ep.connected, answerer_ep.connected,
                caller_ep.rx_len, answerer_ep.rx_len,
                caller_ep.link_error, answerer_ep.link_error);
    }

done:
    if (caller)
        v42_free(caller);
    if (answerer)
        v42_free(answerer);
    return ok;
}

static bool run_peer_compression_request(void)
{
    /* RasFinder-derived XID response requests P0=3, with its unrequested
       s-SREJ bit cleared to make this a valid agreement. The byte-shuttle
       endpoint has no V.42bis codec and must negotiate P0=0 (5.1/Annex A). */
    static const uint8_t xid[] = {
        0x03, 0xaf, 0x82, 0x80, 0x00, 0x13, 0x03, 0x03, 0x8a, 0x89, 0x00, 0x05, 0x02, 0x04, 0x00, 0x06, 0x02, 0x04, 0x00, 0x07, 0x01, 0x0f, 0x08, 0x01, 0x0f, 0xf0, 0x00, 0x0f, 0x00, 0x03, 0x56, 0x34, 0x32, 0x01, 0x01, 0x03, 0x02, 0x02, 0x04, 0x00, 0x03, 0x01, 0x20
    };
    endpoint_t ep = {0};
    v42_negotiated_parameters_t parameters;
    v42_state_t *caller = v42_init(NULL, true, false,
                                  get_payload, put_payload, &ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL, false, 1, false, NULL, NULL);
    bool ok = false;

    if (!caller || !peer)
        goto done;
    v42_set_status_callback(caller, status_changed, &ep);
    /* This fixture tests parameter intersection, not the retry dialogue. */
    v42_set_xid_optional_functions_octets(caller, 4);
    v42_restart(caller);
    hdlc_tx_flags(peer, 16);
    hdlc_tx_frame(peer, xid, sizeof(xid));
    for (int i = 0; i < 2048; i++)
    {
        (void)v42_tx_bit(caller);
        v42_rx_bit(caller, hdlc_tx_get_bit(peer));
    }
    ok = ep.xid_negotiated
      && v42_get_negotiated_parameters(caller, &parameters) == 0
      && parameters.compression_p0 == 0;
done:
    if (peer)
        hdlc_tx_free(peer);
    if (caller)
        v42_free(caller);
    return ok;
}


typedef struct { bool valid; int octets; } xid_options_check_t;

/* Decode our transmitted bits independently of the LAPM XID parser. */
static void check_xid_frame(void *user_data, const uint8_t *frame, int len, int ok)
{
    xid_options_check_t *check = user_data;
    bool options = false, refusal = false;
    if (!ok || len < 3 || frame[2] != 0x82)
        return;
    for (int i = 3; i < len; )
    {
        if (len - i < 3)
            return;
        int group = frame[i];
        int end = i + 3 + (frame[i + 1] << 8) + frame[i + 2];
        i += 3;
        if (end > len)
            return;
        while (i < end)
        {
            if (end - i < 2)
                return;
            int id = frame[i++];
            int n = frame[i++];
            if (n > end - i)
                return;
            if (group == 0x80 && id == 3)
                options = n == check->octets
                          && memcmp(frame + i, "\x8a\x89\x00\x00", n) == 0;
            if (group == 0xf0 && id == 1)
                refusal = n == 1 && frame[i] == 0;
            i += n;
        }
    }
    check->valid = options && refusal;
}

static bool run_outgoing_xid(int octets)
{
    endpoint_t ep = {0};
    xid_options_check_t check = {false, octets};
    v42_state_t *caller = v42_init(NULL, true, false, get_payload, put_payload, &ep);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL, false, false, 1, check_xid_frame, &check);
    if (caller && wire)
    {
        if (octets == 4)
            v42_set_xid_optional_functions_octets(caller, octets);
        v42_restart(caller);
        for (int i = 0; i < 2048; i++)
            hdlc_rx_put_bit(wire, v42_tx_bit(caller));
    }
    if (wire)
        hdlc_rx_free(wire);
    if (caller)
        v42_free(caller);
    return check.valid;
}


typedef struct { uint8_t bytes[128]; int len; } xid_wire_t;
static void capture_v44_xid(void *ctx, const uint8_t *p, int n, int ok)
{
    xid_wire_t *wire = ctx;
    if (ok && n >= 3 && p[2] == 0x82 && n <= (int)sizeof(wire->bytes)) {
        memcpy(wire->bytes,p,(size_t)n);
        wire->len = n;
    }
}
typedef struct {
    endpoint_t *ep;
    hdlc_tx_state_t *peer;
    int requests, total_requests, sabme, widths[4], peer_octets, forced;
    bool early_commit;
    int acknowledgement_checks;
    bool bad_acknowledgement;
} xid_dialogue_t;

static void xid_dialogue_frame(void *user_data, const uint8_t *p, int n, int ok)
{
    xid_dialogue_t *d = user_data;
    if (!ok || n < 2) return;
    if (p[1] == 0xaf && n >= 12) {
        d->total_requests++;
        if (d->requests >= 4) { d->early_commit = true; return; }
        d->widths[d->requests++] = p[7];
        /* Lose the initial command to exercise V.42 8.10.2 fallback
           and the subsequent four-to-three compatibility exchange. */
        if ((d->peer_octets < 0 || d->peer_octets == 40) && d->requests == 1) return;
        if (d->peer_octets == -3 && d->requests > 2) return;
        /* Ie030002: a four-octet options PL is dropped without a reply. */
        if (d->peer_octets == 30 && p[7] == 4) return;
        if (d->ep->xid_negotiated || d->ep->connected) d->early_commit = true;
        /* Return the recorded RasFinder private group, including its P0=3.
           Change only the options length to exercise a modern/invalid peer. */
        uint8_t reply[] = {
            3,0xaf,0x82,0x80,0,0x13,3,3,0x8e,0x89,0,5,2,4,0,
            6,2,4,0,7,1,15,8,1,15,0xf0,0,15,0,3,'V','4','2',
            1,1,3,2,2,4,0,3,1,32
        };
        uint8_t frame[64];
        memcpy(frame, reply, 11);
        int length = sizeof(reply);
        int options = d->peer_octets < 0 || d->peer_octets == 30 ? 3
                    : d->peer_octets == 40 ? 4 : d->peer_octets;
        int shift = options - 3;
        if (shift == 1) frame[11] = 0;
        memcpy(frame + 11 + shift, reply + 11, sizeof(reply) - 11);
        frame[5] += shift; frame[7] = options; length += shift;
        /* The first legacy reply advertises s-SREJ despite our offer.
           A stale repeat must not finish the subsequent exchange. */
        frame[8] = (!d->forced && options == 3 && p[7] == 4)
                    || (d->peer_octets == -4 && d->requests == 3)
                   ? 0x8e : 0x8a;
        if (d->peer_octets == -5) frame[8] |= 0x04; /* s-SREJ */
        if (d->peer_octets == -6) frame[9] |= 0x20; /* TEST */
        if (d->peer_octets == -7) frame[10] |= 0x01; /* 32-bit FCS */
        if (d->peer_octets == -8) frame[10] |= 0x80; /* m-SREJ */
        hdlc_tx_frame(d->peer, frame, length);
    } else if (n == 3 && p[1] == 1 && d->ep->rx_len >= 2) {
        /* Independent HDLC observer: ordinary I(P=0) needs RR(F=0),
           followed by I(P=1) requiring RR(F=1), V.42 8.4.2. */
        int expected = d->acknowledgement_checks == 0 ? 2 : 5;
        if (p[2] != expected) d->bad_acknowledgement = true;
        if (d->acknowledgement_checks++ == 0) {
            const uint8_t polled[] = {1,2,1,'P','F'};
            hdlc_tx_frame(d->peer, polled, sizeof(polled));
        }
    } else if (p[1] == 0x7f) {
        d->sabme++;
        const uint8_t ua[] = {3,0x73};
        hdlc_tx_frame(d->peer, ua, sizeof(ua));
    }
}

/* V.42 8.10.2/3, 9.2.3/4. Withhold acknowledgements to measure the
   actual transmit window and frame size independently of the XID event. */
typedef enum { XID_SILENT, XID_BAD_FIRST, XID_BAD_LIVE, XID_BAD_ONLY } xid_case_t;
typedef struct {
    xid_case_t scenario;
    hdlc_tx_state_t *peer;
    int offers, sabme, frames, first_size;
    bool bad;
} legacy_peer_t;

static void legacy_frame(void *user, const uint8_t *p, int n, int ok)
{
    legacy_peer_t *d = user;
    if (!ok || n < 2) return;
    if (p[1] == 0xaf) {
        /* PI 6 and 8 describe peer RX. A trailing incomplete PI makes
           the entire group invalid after both values have been parsed. */
        uint8_t reply[] = {3,0xaf,0x82,0x80,0,7, 6,2,2,0, 8,1,5, 3};
        d->offers++;
        const uint8_t offer[] = {5,2,1,0, 6,2,1,128, 7,1,2, 8,1,3};
        int width = d->scenario == XID_SILENT && d->offers == 2 ? 4 : 3;
        if (n < 8 + width + (int)sizeof(offer) || p[7] != width
            || memcmp(p + 8 + width,offer,sizeof(offer)))
            d->bad = true;
        if (d->scenario == XID_SILENT) return;
        bool malformed = d->scenario == XID_BAD_ONLY
                      || (d->scenario == XID_BAD_FIRST && d->offers == 1);
        if (malformed) reply[5]++;
        if (hdlc_tx_frame(d->peer,reply,13 + malformed)) d->bad = true;
    } else if (p[1] == 0x7f) {
        const uint8_t ua[] = {3,0x73};
        d->sabme++;
        if (hdlc_tx_frame(d->peer,ua,sizeof(ua))) d->bad = true;
    } else if (!(p[1] & 1)) {
        if (!d->frames) d->first_size = n - 3;
        if (n - 3 != d->first_size || p[1] != 2*d->frames) d->bad = true;
        d->frames++;
    }
}

static bool legacy_link(xid_case_t scenario)
{
    endpoint_t ep = {0};
    legacy_peer_t d = {.scenario=scenario};
    v42_state_t *caller = v42_init(NULL,true,false,get_payload,put_payload,&ep);
    d.peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,legacy_frame,&d);
    bool ok = false;
    if (!caller || !d.peer || !wire) goto done;
    v42_set_status_callback(caller,status_changed,&ep);
    v42_set_bit_rate(caller,56000);
    v42_set_n400(caller,1);
    v42_set_compression(caller,3,1024,32);
    if (v42_set_link_parameters(caller,2,3,32,48)) goto done;
    v42_restart(caller);
    hdlc_tx_flags(d.peer,16);
    int online = 0;
    for (int i=0; i<180000 && !ep.link_error && online<22000; i++) {
        hdlc_rx_put_bit(wire,v42_tx_bit(caller));
        v42_rx_bit(caller,hdlc_tx_get_bit(d.peer));
        if (!ep.connected) continue;
        if (++online == 1 && scenario == XID_BAD_LIVE) {
            const uint8_t bad[] = {1,0xaf,0x82,0x80,0,8, 6,2,1,0, 8,1,2, 3};
            if (hdlc_tx_frame(d.peer,bad,sizeof(bad))) goto done;
        }
        if (online == 1024) ep.tx_len = PAYLOAD_MAX;
    }
    ok = !d.bad && d.offers == (scenario == XID_BAD_LIVE ? 1 : 2);
    if (scenario == XID_BAD_ONLY)
        ok = ok && ep.link_error && !ep.connected && !ep.xid_events && !d.sabme;
    else
        ok = ok && ep.connected && !ep.link_error && d.sabme == 1
          && ep.xid_events == (scenario == XID_SILENT ? 0 : 1)
          && d.frames == (scenario == XID_SILENT ? 15 : 5)
          && d.first_size == (scenario == XID_SILENT ? 128 : 64);
done:
    if (!ok) fprintf(stderr,"legacy case=%d offers=%d SABME=%d events=%d frames=%d size=%d bad=%d\n",
                     scenario,d.offers,d.sabme,ep.xid_events,d.frames,d.first_size,d.bad);
    if (wire) hdlc_rx_free(wire);
    if (d.peer) hdlc_tx_free(d.peer);
    if (caller) v42_free(caller);
    return ok;
}

typedef struct {
    int count, disc;
    uint8_t addr, control, nr_f;
} supervisory_reply_t;

static void capture_supervisory(void *user, const uint8_t *p, int n, int ok)
{
    supervisory_reply_t *reply = user;
    if (ok && n == 2 && p[1] == 0x53) reply->disc++;
    if (ok && n == 3 && (p[1] & 3) == 1) {
        reply->count++;
        reply->addr = p[0];
        reply->control = p[1];
        reply->nr_f = p[2];
    }
}

typedef struct { int disc, ua, dm; } release_wire_t;

static void capture_release(void *user, const uint8_t *p, int n, int ok)
{
    release_wire_t *w = user;
    if (!ok || n != 2) return;
    if (p[1] == 0x53) w->disc++;
    if (p[1] == 0x73) w->ua++;
    if (p[1] == 0x1f) w->dm++;
}

/* V.42 8.7.1-.3: while a DISC is outstanding, I and S frames and UA(F=0)
   cannot terminate it. Only UA/DM(F=1) or retry exhaustion completes the
   procedure. For peer DISC, preserve the bearer until UA is serialized. */
static bool release_wire_case(int scenario)
{
    endpoint_t ep = {0};
    release_wire_t w = {0};
    v42_state_t *rx = v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_release,&w);
    bool ok = false;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    v42_set_n400(rx,1);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t sabme[] = {3,0x7f};
    const uint8_t disc[] = {3,0x53};
    const uint8_t info[] = {3,0,0,0x42};
    const uint8_t rr[] = {3,1,1};
    const uint8_t ua0[] = {1,0x63};
    const uint8_t ua1[] = {1,0x73};
    const uint8_t dm1[] = {1,0x1f};
    if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    for (int j=0; j<384; j++) {
        v42_rx_bit(rx,hdlc_tx_get_bit(peer));
        hdlc_rx_put_bit(wire,v42_tx_bit(rx));
    }
    if (!ep.connected || w.ua != 1 || !v42_tx_drained(rx)) goto done;
    w.ua = 0;
    if (scenario == 3 || scenario == 4) {
        if (scenario == 4) v42_stop(rx); /* simultaneous DISC */
        if (hdlc_tx_frame(peer,disc,sizeof(disc))) goto done;
        for (int j=0; j<384; j++) {
            v42_rx_bit(rx,hdlc_tx_get_bit(peer));
            hdlc_rx_put_bit(wire,v42_tx_bit(rx));
            if (ep.disconnected && w.ua != 1) goto done;
        }
        ok = ep.disconnected && w.ua == 1 && v42_get_release_result(rx) == V42_RELEASE_REMOTE;
        goto done;
    }
    v42_stop(rx);
    const uint8_t *frames[] = {info,rr,ua0};
    const int len[] = {4,3,2};
    for (int i=0; i<3; i++) {
        if (hdlc_tx_frame(peer,frames[i],len[i])) goto done;
        for (int j=0; j<384; j++) {
            v42_rx_bit(rx,hdlc_tx_get_bit(peer));
            hdlc_rx_put_bit(wire,v42_tx_bit(rx));
        }
        if (ep.disconnected || ep.rx_len || v42_get_release_result(rx) != V42_RELEASE_NONE)
            goto done;
    }
    if (w.disc != 1) goto done;
    if (scenario == 5) {
        /* 8.9.2: DISC outstanding, crossed SABME receives DM, not UA.
           Only peer DM(F=1) completes our own DISC. */
        if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
        for (int j=0; j<384; j++) {
            v42_rx_bit(rx,hdlc_tx_get_bit(peer));
            hdlc_rx_put_bit(wire,v42_tx_bit(rx));
        }
        if (ep.disconnected || w.dm != 1 || w.ua != 0 || w.disc != 1) goto done;
        if (hdlc_tx_frame(peer,dm1,sizeof(dm1))) goto done;
        for (int j=0; j<384; j++) {
            v42_rx_bit(rx,hdlc_tx_get_bit(peer));
            hdlc_rx_put_bit(wire,v42_tx_bit(rx));
        }
        ok = ep.disconnected && v42_get_release_result(rx) == V42_RELEASE_CONFIRMED;
        goto done;
    }
    if (scenario == 2) {
        for (int j=0; j<9600*5 && !ep.disconnected; j++) {
            v42_rx_bit(rx,hdlc_tx_get_bit(peer));
            hdlc_rx_put_bit(wire,v42_tx_bit(rx));
        }
        ok = ep.disconnected && w.disc == 2
          && v42_get_release_result(rx) == V42_RELEASE_TIMEOUT;
    } else {
        if (hdlc_tx_frame(peer,scenario == 0 ? ua1 : dm1,2)) goto done;
        for (int j=0; j<384; j++) {
            v42_rx_bit(rx,hdlc_tx_get_bit(peer));
            hdlc_rx_put_bit(wire,v42_tx_bit(rx));
        }
        ok = ep.disconnected && v42_get_release_result(rx) == V42_RELEASE_CONFIRMED;
    }
done:
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

typedef struct {
    int disc, poll, supervisory, info, sabme, caller_poll;
    uint8_t last_ns;
    int last_info_len;
    xid_wire_t xid;
} ack_wire_t;

static void capture_ack_wire(void *user, const uint8_t *p, int n, int ok)
{
    ack_wire_t *w = user;
    if (!ok || n < 2) return;
    if (n == 2 && p[1] == 0x53) w->disc++;
    if (n == 2 && p[1] == 0x7f) w->sabme++;
    if (n >= 3 && (p[1]&0xef)==0xaf && p[2]==0x82)
        capture_v44_xid(&w->xid,p,n,ok);
    if (n == 3 && (p[1] & 3) == 1) {
        w->supervisory++;
        if (p[0] == 1 && (p[2] & 1)) w->poll++;
        if (p[0] == 3 && (p[2] & 1)) w->caller_poll++;
    }
    if (n >= 3 && !(p[1] & 1)) {
        w->info++;
        w->last_ns = p[1] >> 1;
        w->last_info_len = n-3;
    }
}

static void pump_ack_wire(v42_state_t *rx, hdlc_tx_state_t *peer,
                          hdlc_rx_state_t *wire, int ticks)
{
    for (int j=0; j<ticks; j++) {
        v42_rx_bit(rx,hdlc_tx_get_bit(peer));
        hdlc_rx_put_bit(wire,v42_tx_bit(rx));
    }
}

/* V.42 8.3.2.1: the SABME originator must ignore UA(F=0), but an
   I/S frame may stand in for a lost UA. In all successful cases T401
   stops and the idle T403 begins; no early recovery poll is due. */
static bool establish_wire_case(int scenario)
{
    endpoint_t ep = {0};
    ack_wire_t w = {0};
    v42_state_t *rx = v42_init(NULL,true,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_ack_wire,&w);
    bool ok = false;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    v42_set_n400(rx,2);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    pump_ack_wire(rx,peer,wire,1024);
    const uint8_t xid[] = {3,0xaf,0x82};
    const uint8_t ua0[] = {3,0x63};
    const uint8_t ua1[] = {3,0x73};
    const uint8_t rr[] = {3,1,0};
    const uint8_t info[] = {1,0,0,0x42};
    if (hdlc_tx_frame(peer,xid,sizeof(xid))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (ep.connected || w.sabme != 1 || !ep.xid_negotiated) goto done;
    if (scenario == 0 || scenario == 3) {
        if (hdlc_tx_frame(peer,ua0,sizeof(ua0))) goto done;
        pump_ack_wire(rx,peer,wire,9600*2);
        if (ep.connected || ep.disconnected || w.sabme != 2 || w.caller_poll) goto done;
        if (scenario == 3) {
            /* N400=2: two SABME retransmissions, then failure without
               waiting for a third retransmission. */
            pump_ack_wire(rx,peer,wire,9600*3);
            ok = !ep.connected && ep.disconnected && w.sabme == 3 && !w.caller_poll;
            goto done;
        }
        if (hdlc_tx_frame(peer,ua1,sizeof(ua1))) goto done;
    } else if (scenario == 1) {
        if (hdlc_tx_frame(peer,rr,sizeof(rr))) goto done;
    } else {
        if (hdlc_tx_frame(peer,info,sizeof(info))) goto done;
    }
    pump_ack_wire(rx,peer,wire,9600*2);
    ok = ep.connected && !ep.disconnected && !ep.link_error && !w.caller_poll
      && w.sabme == (scenario == 0 ? 2 : 1)
      && ep.rx_len == (scenario == 2 ? 1 : 0)
      && (scenario != 2 || ep.rx[0] == 0x42);
    /* T403 is ten seconds, not a permanently disabled timer. */
    if (ok) {
        pump_ack_wire(rx,peer,wire,9600*9);
        ok = ep.connected && !ep.disconnected && w.caller_poll == 1;
    }
done:
    if (!ok) fprintf(stderr,"establish case=%d SABME=%d poll=%d connected=%d rx=%d error=%d\n",
                     scenario,w.sabme,w.caller_poll,ep.connected,ep.rx_len,ep.link_error);
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* Independently serialize SABME and observe UA/termination. A duplicate
   during initial answerer establishment is legal; after valid I/S it is
   not, even after sequence numbers have wrapped to zero (8.4.9.1). */
static bool connected_sabme_case(int scenario)
{
    endpoint_t ep = {0};
    release_wire_t w = {0};
    bool caller = scenario == 3;
    v42_state_t *rx = v42_init(NULL,caller,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_release,&w);
    bool ok = false;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    if (scenario == 4) v42_require_peer_confirmation(rx);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t sabme[] = {caller ? 1 : 3,0x7f};
    const uint8_t xid[] = {3,0xaf,0x82};
    const uint8_t ua[] = {3,0x73};
    const uint8_t rr[] = {3,1,0};
    const uint8_t final[] = {1,1,1};
    if (caller) {
        pump_ack_wire(rx,peer,wire,1024);
        if (hdlc_tx_frame(peer,xid,sizeof(xid))) goto done;
        pump_ack_wire(rx,peer,wire,384);
        if (hdlc_tx_frame(peer,ua,sizeof(ua))) goto done;
    } else if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (!caller && w.ua != 1) goto done;
    if (scenario == 0 || scenario == 4) {
        /* The caller did not receive the first UA. */
        if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
        pump_ack_wire(rx,peer,wire,384);
        if (w.ua != 2 || ep.disconnected) goto done;
        if (scenario == 0) {
            const uint8_t info[] = {3,0,0,'A'};
            if (hdlc_tx_frame(peer,info,sizeof(info))) goto done;
            pump_ack_wire(rx,peer,wire,384);
            ok = ep.connected && ep.rx_len == 1 && ep.rx[0] == 'A';
            goto done;
        }
        if (hdlc_tx_frame(peer,final,sizeof(final))) goto done;
        pump_ack_wire(rx,peer,wire,384);
    } else if (scenario == 1) {
        if (hdlc_tx_frame(peer,rr,sizeof(rr))) goto done;
        pump_ack_wire(rx,peer,wire,384);
    } else if (scenario == 2) {
        for (int n=0; n<128; n++) {
            const uint8_t info[] = {3,(uint8_t)(n*2),0,(uint8_t)n};
            if (hdlc_tx_frame(peer,info,sizeof(info))) goto done;
            pump_ack_wire(rx,peer,wire,160);
        }
        if (ep.rx_len != 128) goto done;
    }
    if (!ep.connected) goto done;
    int before = w.ua;
    if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    ok = ep.disconnected && !ep.connected && w.ua == before && w.disc == 0
      && ep.rx_len == (scenario == 2 ? 128 : 0);
done:
    if (!ok) fprintf(stderr,"connected SABME case=%d UA=%d DISC=%d connected=%d disconnected=%d rx=%d\n",
                     scenario,w.ua,w.disc,ep.connected,ep.disconnected,ep.rx_len);
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* CRC-valid undefined S control must not alias to RR/RNR/REJ/SREJ.
   An undefined frame before establishment is ignored (8.5.5). */
static bool undefined_control_case(int command, int control, int len_override)
{
    endpoint_t ep = {0};
    ack_wire_t w = {0};
    v42_state_t *rx = v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_ack_wire,&w);
    bool ok = false;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t bad[] = {command ? 3 : 1,(uint8_t)control,(uint8_t)command,0};
    const uint8_t sabme[] = {3,0x7f};
    int len = len_override ? len_override : (control & 3) == 3 ? 2 : 3;
    if (hdlc_tx_frame(peer,bad,len)) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (ep.connected || ep.disconnected || w.supervisory || w.disc) goto done;
    if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (!ep.connected) goto done;
    if (hdlc_tx_frame(peer,bad,len)) goto done;
    pump_ack_wire(rx,peer,wire,384);
    ok = ep.disconnected && !ep.connected && !w.disc && !w.supervisory;
done:
    if (!ok) fprintf(stderr,"undefined cmd=%d ctrl=%02x disconnected=%d S=%d DISC=%d\n",
                     command,control,ep.disconnected,w.supervisory,w.disc);
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* Independent CRC16/CRC32 wire decoders; the implementation must not
   merely agree to its own private state. 8.10.2: XID16, SABME chooses width,
   UA and all I/S/release frames use the selected width. */
typedef struct { int xid, offer, sabme, ua, rr, info, disc; } fcs_wire_t;

static void capture_fcs_wire(void *user, const uint8_t *p, int n, int ok)
{
    fcs_wire_t *w = user;
    if (!ok || n < 2) return;
    if (n >= 11 && p[1] == 0xaf && p[2] == 0x82 && p[6] == 3 && p[7] >= 3) {
        w->xid++;
        if (p[10] & 1) w->offer++;
    } else if (n == 2 && p[1] == 0x7f) w->sabme++;
    else if (n == 2 && p[1] == 0x73) w->ua++;
    else if (n == 3 && p[1] == 1) w->rr++;
    else if (n >= 3 && !(p[1] & 1)) w->info++;
    else if (n == 2 && p[1] == 0x53) w->disc++;
}

static void pump_fcs_wire(v42_state_t *rx, hdlc_tx_state_t *peer,
                          hdlc_rx_state_t *w16, hdlc_rx_state_t *w32, int ticks)
{
    for (int j=0; j<ticks; j++) {
        v42_rx_bit(rx,hdlc_tx_get_bit(peer));
        int bit = v42_tx_bit(rx);
        hdlc_rx_put_bit(w16,bit);
        hdlc_rx_put_bit(w32,bit);
    }
}

static bool fcs_wire_case(bool caller, bool local_offer, bool peer_offer, bool select32)
{
    endpoint_t ep = {0};
    fcs_wire_t w16 = {0}, w32 = {0};
    v42_state_t *rx = v42_init(NULL,caller,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *p16 = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_tx_state_t *p32 = hdlc_tx_init(NULL,true,1,false,NULL,NULL);
    hdlc_rx_state_t *d16 = hdlc_rx_init(NULL,false,false,1,capture_fcs_wire,&w16);
    hdlc_rx_state_t *d32 = hdlc_rx_init(NULL,true,false,1,capture_fcs_wire,&w32);
    bool ok = false;
    if (!rx || !p16 || !p32 || !d16 || !d32) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_extended_fcs(rx,local_offer);
    v42_set_bit_rate(rx,9600);
    v42_restart(rx);
    hdlc_tx_flags(p16,16);
    hdlc_tx_flags(p32,16);
    pump_fcs_wire(rx,p16,d16,d32,1024);
    uint8_t xid[] = {3,0xaf,0x82,0x80,0,5,3,3,0x8a,0x89,peer_offer ? 1 : 0};
    if (hdlc_tx_frame(p16,xid,sizeof(xid))) goto done;
    pump_fcs_wire(rx,p16,d16,d32,1024);
    if (!ep.xid_negotiated || w32.xid || w16.xid != 1
        || w16.offer != (caller ? local_offer : local_offer && peer_offer)) goto done;
    v42_negotiated_parameters_t params;
    if (v42_get_negotiated_parameters(rx,&params) || params.extended_fcs != (local_offer && peer_offer)) goto done;
    hdlc_tx_state_t *selected = select32 ? p32 : p16;
    hdlc_tx_state_t *other = select32 ? p16 : p32;
    fcs_wire_t *right = select32 ? &w32 : &w16;
    fcs_wire_t *wrong = select32 ? &w16 : &w32;
    const uint8_t sabme[] = {3,0x7f};
    const uint8_t ua[] = {3,0x73};
    if (caller) {
        if (right->sabme != 1 || wrong->sabme) goto done;
        /* Deliberately lose the first UA, observe a retry using the same
           chosen FCS without falling back to 16 after T401. */
        pump_fcs_wire(rx,selected,d16,d32,9600*2);
        if (right->sabme != 2 || wrong->sabme || ep.connected) goto done;
        if (hdlc_tx_frame(selected,ua,sizeof(ua))) goto done;
    } else {
        /* Repeated 16-bit XID before SABME must still get 16-bit reply. */
        if (hdlc_tx_frame(p16,xid,sizeof(xid))) goto done;
        pump_fcs_wire(rx,p16,d16,d32,1024);
        if (w16.xid != 2 || w32.xid) goto done;
        if (hdlc_tx_frame(selected,sabme,sizeof(sabme))) goto done;
        pump_fcs_wire(rx,selected,d16,d32,512);
        if (right->ua != 1 || wrong->ua) goto done;
        if (hdlc_tx_frame(selected,sabme,sizeof(sabme))) goto done;
    }
    pump_fcs_wire(rx,selected,d16,d32,512);
    if (!ep.connected || (!caller && right->ua != 2)) goto done;
    const uint8_t data[] = {caller ? 1 : 3,0,0,'A','B','C'};
    hdlc_tx_flags(other,16);
    pump_fcs_wire(rx,other,d16,d32,256);
    if (hdlc_tx_frame(other,data,sizeof(data))) goto done;
    pump_fcs_wire(rx,other,d16,d32,384);
    if (ep.rx_len || !ep.connected) goto done;
    /* These are independent serializers; give the receiver flags after
       switching between their possibly different stuffed-bit phases. */
    hdlc_tx_flags(selected,16);
    pump_fcs_wire(rx,selected,d16,d32,256);
    if (hdlc_tx_frame(selected,data,sizeof(data))) goto done;
    pump_fcs_wire(rx,selected,d16,d32,384);
    if (ep.rx_len != 3 || memcmp(ep.rx,"ABC",3) || right->rr != 1 || wrong->rr) goto done;
    ep.tx_len=3; memcpy(ep.tx,"XYZ",3);
    pump_fcs_wire(rx,selected,d16,d32,384);
    if (right->info != 1 || wrong->info) goto done;
    v42_stop(rx);
    pump_fcs_wire(rx,selected,d16,d32,384);
    if (right->disc != 1 || wrong->disc) goto done;
    const uint8_t release_ua[] = {caller ? 3 : 1,0x73};
    if (hdlc_tx_frame(selected,release_ua,sizeof(release_ua))) goto done;
    pump_fcs_wire(rx,selected,d16,d32,384);
    if (!ep.disconnected || v42_get_release_result(rx) != V42_RELEASE_CONFIRMED) goto done;
    /* Same object, new physical link: XID must again start with FCS16. */
    int xid_before = w16.xid;
    v42_restart(rx);
    hdlc_tx_flags(p16,16);
    pump_fcs_wire(rx,p16,d16,d32,1024);
    if (!caller) {
        if (hdlc_tx_frame(p16,xid,sizeof(xid))) goto done;
        pump_fcs_wire(rx,p16,d16,d32,1024);
    }
    ok = w16.xid == xid_before+1 && !w32.xid;
done:
    if (!ok) fprintf(stderr,"FCS caller=%d local=%d peer=%d 32=%d XID=%d/%d offers=%d/%d SABME=%d/%d UA=%d/%d I=%d/%d RR=%d/%d DISC=%d/%d rx=%d connected=%d\n",
                     caller,local_offer,peer_offer,select32,w16.xid,w32.xid,w16.offer,w32.offer,
                     w16.sabme,w32.sabme,w16.ua,w32.ua,w16.info,w32.info,w16.rr,w32.rr,w16.disc,w32.disc,ep.rx_len,ep.connected);
    if (d16) hdlc_rx_free(d16);
    if (d32) hdlc_rx_free(d32);
    if (p16) hdlc_tx_free(p16);
    if (p32) hdlc_tx_free(p32);
    if (rx) v42_free(rx);
    return ok;
}

/* Read response N401/k in transmitter-relative order (Table 11). */
static bool live_xid_response_limits(const xid_wire_t *w,int tx_n,int rx_n,int tx_k,int rx_k)
{
    if (w->len<8 || w->bytes[3]!=0x80) return false;
    int end=6+(w->bytes[4]<<8)+w->bytes[5], vals[4]={-1,-1,-1,-1};
    if (end>w->len) return false;
    for (int i=6;i+2<=end;) {
        int id=w->bytes[i++], n=w->bytes[i++];
        if (i+n>end) return false;
        if (id>=5 && id<=8 && n>=1 && n<=2) {
            int value=n==2 ? (w->bytes[i]<<8)|w->bytes[i+1] : w->bytes[i];
            vals[id-5]=id<=6 ? value/8 : value;
        }
        i+=n;
    }
    return vals[0]==tx_n && vals[1]==rx_n && vals[2]==tx_k && vals[3]==rx_k;
}

/* XID after direct SABME: a responder may choose a value between
   the proposal and default. Protect outstanding frames before agreeing to
   a smaller N401/k, and then apply smaller TX limits after their ACK.
   Incoming old-size retransmissions must remain acceptable. */
static bool live_xid_limits(bool pending)
{
    endpoint_t ep = {0};
    ack_wire_t w = {0};
    v42_state_t *rx=v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer=hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire=hdlc_rx_init(NULL,false,false,1,capture_ack_wire,&w);
    v42_negotiated_parameters_t negotiated;
    bool ok=false;
    int first = pending ? 5 : 0;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    if (v42_set_link_parameters(rx,2,2,16,16)) goto done;
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t sabme[]={3,0x7f};
    if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (!ep.connected || !v42_tx_drained(rx)) goto done;
    if (pending) {
        ep.tx_len=5*128;
        for (int i=0;i<9600 && w.info<5;i++) pump_ack_wire(rx,peer,wire,1);
        if (w.info!=5 || w.last_info_len!=128 || v42_tx_drained(rx)) goto done;
    }
    const uint8_t xid[]={3,0xaf,0x82,0x80,0,19,3,3,0x8a,0x89,0,
                         5,2,0,128,6,2,0,128,7,1,2,8,1,2};
    if (hdlc_tx_frame(peer,xid,sizeof(xid))) goto done;
    pump_ack_wire(rx,peer,wire,1024);
    if (v42_get_negotiated_parameters(rx,&negotiated)
        || !live_xid_response_limits(&w.xid,pending?128:16,128,pending?5:2,15)
        || negotiated.tx_n401!=(pending?128:16)
        || negotiated.tx_window_size_k!=(pending?5:2)
        || negotiated.rx_n401!=128 || negotiated.rx_window_size_k!=15
        || negotiated.compression_p0!=0 || negotiated.v44_valid) goto done;
    if (pending) {
        /* The already-sent five frames can still be acknowledged after
           the XID. Then a new request need not preserve their size. */
        const uint8_t rr5[]={3,1,10};
        if (hdlc_tx_frame(peer,rr5,sizeof(rr5))) goto done;
        pump_ack_wire(rx,peer,wire,384);
        if (!v42_tx_drained(rx)) goto done;
        w.xid.len=0;
        if (hdlc_tx_frame(peer,xid,sizeof(xid))) goto done;
        pump_ack_wire(rx,peer,wire,1024);
        if (!live_xid_response_limits(&w.xid,16,128,2,15)) goto done;
    }
    /* Three fresh small frames with a two-frame window. */
    ep.tx_len+=48;
    pump_ack_wire(rx,peer,wire,1000);
    if (w.info!=first+2 || w.last_info_len!=16 || w.last_ns!=(first+1)) goto done;
    const uint8_t rr2[]={3,1,(uint8_t)(2*(first+2))};
    if (hdlc_tx_frame(peer,rr2,sizeof(rr2))) goto done;
    pump_ack_wire(rx,peer,wire,800);
    if (w.info!=first+3 || w.last_info_len!=16 || w.last_ns!=(first+2)) goto done;
    const uint8_t rr3[]={3,1,(uint8_t)(2*(first+3))};
    if (hdlc_tx_frame(peer,rr3,sizeof(rr3))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    /* The peer may have sent a full old-size I frame before negotiation.
       Our RX allowance was conservatively left unchanged. */
    uint8_t old[131]={3,0,(uint8_t)(2*(first+3))};
    memset(old+3,0x42,128);
    if (hdlc_tx_frame(peer,old,sizeof(old))) goto done;
    pump_ack_wire(rx,peer,wire,1400);
    ok=ep.connected && !ep.disconnected && !w.disc && ep.rx_len==128
       && ep.rx[0]==0x42 && ep.rx[127]==0x42 && v42_tx_drained(rx)
       && ep.xid_updates==(pending?2:1) && ep.xid_events==0;
done:
    if (!ok) fprintf(stderr,"live XID limits pending=%d I=%d lastlen=%d lastns=%d XID reply=%d bytes DISC=%d rx=%d\n",
                     pending,w.info,w.last_info_len,w.last_ns,w.xid.len,w.disc,ep.rx_len);
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* 8.5.2/8.7.3: if a supervisory frame has an impossible cumulative
   acknowledgement, its RR/RNR/REJ side effects must not overwrite the
   new DISC retry timer or generate an unrelated supervisory response. */
static bool invalid_supervisory_release(int command, int control)
{
    endpoint_t ep = {0};
    ack_wire_t w = {0};
    v42_state_t *rx = v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_ack_wire,&w);
    bool ok = false;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    v42_set_n400(rx,1);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t sabme[] = {3,0x7f};
    if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (!ep.connected || !v42_tx_drained(rx)) goto done;
    /* N(R)=1 when no I-frame has ever been sent. Command P=1 exercises
       the response path, response F=0 the unsolicited ACK path. */
    const uint8_t bad[] = {command ? 3 : 1, (uint8_t)control,
                           (uint8_t)(2 + command)};
    if (hdlc_tx_frame(peer,bad,sizeof(bad))) goto done;
    pump_ack_wire(rx,peer,wire,9600*4);
    ok = ep.disconnected && w.disc == 2 && w.supervisory == 0
      && v42_get_release_result(rx) == V42_RELEASE_TIMEOUT;
    if (!ok) fprintf(stderr,"invalid supervisory cmd=%d ctrl=%u DISC=%d S=%d disconnected=%d result=%d\n",
                     command,control,w.disc,w.supervisory,ep.disconnected,
                     v42_get_release_result(rx));
done:
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* 8.2.4.8.1: reject SREJ with P/F=1 or an unsent N(S), even after
   negotiating the single-frame procedure. Test both command and response. */
static bool invalid_srej(int command, int scenario)
{
    endpoint_t ep = {0};
    ack_wire_t w = {0};
    v42_state_t *rx = v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_ack_wire,&w);
    v42_negotiated_parameters_t agreed;
    bool ok = false;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    v42_set_n400(rx,1);
    v42_set_single_srej(rx,true);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t xid[] = {3,0xaf,0x82,0x80,0,19,3,3,0x8e,0x89,0,
        5,2,4,0,6,2,4,0,7,1,15,8,1,15};
    const uint8_t sabme[] = {3,0x7f};
    if (hdlc_tx_frame(peer,xid,sizeof(xid))) goto done;
    pump_ack_wire(rx,peer,wire,512);
    if (v42_get_negotiated_parameters(rx,&agreed) || !agreed.single_srej) goto done;
    if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (!ep.connected) goto done;
    if (scenario == 2) {
        ep.tx_len=256;
        pump_ack_wire(rx,peer,wire,2800);
        if (w.info!=2 || w.last_ns!=1 || v42_tx_drained(rx)) goto done;
        const uint8_t rnr[] = {1,5,0};
        if (hdlc_tx_frame(peer,rnr,sizeof(rnr))) goto done;
        pump_ack_wire(rx,peer,wire,160);
        if (!v42_get_far_busy_status(rx)) goto done;
        const uint8_t request[] = {1,13,2}; /* request NS=1, NOT ACK NS=0 */
        if (hdlc_tx_frame(peer,request,sizeof(request))) goto done;
        pump_ack_wire(rx,peer,wire,1400);
        if (w.info!=3 || w.last_ns!=1 || v42_get_far_busy_status(rx)
            || v42_tx_drained(rx)) goto done;
        /* A subsequent SREJ for the *earlier* NS=0 must still be honored. */
        const uint8_t earlier[] = {1,13,0};
        if (hdlc_tx_frame(peer,earlier,sizeof(earlier))) goto done;
        pump_ack_wire(rx,peer,wire,1400);
        if (w.info!=4 || w.last_ns!=0 || w.disc || v42_tx_drained(rx)) goto done;
        const uint8_t rr[] = {1,1,4};
        if (hdlc_tx_frame(peer,rr,sizeof(rr))) goto done;
        pump_ack_wire(rx,peer,wire,200);
        ok = v42_tx_drained(rx) && !w.disc;
        goto done;
    }
    ep.tx_len=128;
    pump_ack_wire(rx,peer,wire,1400);
    if (w.info!=1 || w.last_ns!=0) goto done;
    const uint8_t bad[] = {command ? 3 : 1,13,scenario ? 1 : 2};
    if (hdlc_tx_frame(peer,bad,sizeof(bad))) goto done;
    pump_ack_wire(rx,peer,wire,9600*4);
    ok = ep.disconnected && w.disc==2 && w.info==1
         && v42_get_release_result(rx)==V42_RELEASE_TIMEOUT;
done:
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* The peer has received 8 full frames. A REJ for N(R)=1 can cross a
   cumulative ACK for N(R)=8 (originally sent). N(R)=9 is not valid,
   even if the DTE now has a ninth frame waiting in its queue. */
static bool ack_overtakes_rewind(bool future)
{
    endpoint_t ep = {0};
    ack_wire_t w = {0};
    v42_state_t *rx = v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_ack_wire,&w);
    bool ok = false;
    int ticks = 0;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    v42_set_n400(rx,1);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t sabme[] = {3,0x7f};
    if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (!ep.connected) goto done;
    ep.tx_len = 8*128;
    for (; ticks<9600*2 && w.info<8; ticks++)
        pump_ack_wire(rx,peer,wire,1);
    if (w.info != 8 || w.last_ns != 7 || v42_tx_drained(rx)) goto done;
    if (future) ep.tx_len += 128;
    const uint8_t rej[] = {3,9,2};
    if (hdlc_tx_frame(peer,rej,sizeof(rej))) goto done;
    pump_ack_wire(rx,peer,wire,128);
    const uint8_t rr[] = {3,1,(uint8_t)(future ? 18 : 16)};
    if (hdlc_tx_frame(peer,rr,sizeof(rr))) goto done;
    pump_ack_wire(rx,peer,wire,1500);
    if (future) {
        /* The future ACK cannot consume the queued DTE data or mask the
           invalid-N(R) termination. */
        ok = w.disc == 1 && ep.tx_pos == 8*128;
    } else {
        if (w.disc || !ep.connected || !v42_tx_drained(rx)) goto done;
        ep.tx_len += 128;
        pump_ack_wire(rx,peer,wire,1500);
        if (w.last_ns != 8 || ep.tx_pos != 9*128) goto done;
        const uint8_t rr9[] = {3,1,18};
        if (hdlc_tx_frame(peer,rr9,sizeof(rr9))) goto done;
        pump_ack_wire(rx,peer,wire,384);
        ok = !w.disc && ep.connected && v42_tx_drained(rx);
    }
done:
    if (!ok) fprintf(stderr,"rewind ACK future=%d info=%d last=%d DISC=%d queued source=%d/%d\n",
                     future,w.info,w.last_ns,w.disc,ep.tx_pos,ep.tx_len);
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* 8.4.3.2 Note 2: an RNR peer may still send I-frames. If such an
   I-frame acknowledges our last outstanding frame, T401 must keep
   running so we still poll the busy peer, not wait for the 10 s idle
   timer. The peer's ready RR(F=1) releases the next I-frame. */
static bool busy_piggyback_ack(void)
{
    endpoint_t ep = {0};
    ack_wire_t w = {0};
    v42_state_t *rx = v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_ack_wire,&w);
    bool ok = false;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t sabme[] = {3,0x7f};
    if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (!ep.connected) goto done;
    ep.tx_len = 128;
    pump_ack_wire(rx,peer,wire,1400);
    if (w.info != 1 || w.last_ns != 0) goto done;
    const uint8_t rnr[] = {3,5,0};
    if (hdlc_tx_frame(peer,rnr,sizeof(rnr))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (!v42_get_far_busy_status(rx)) goto done;
    const uint8_t info[] = {3,0,2,0x42};
    if (hdlc_tx_frame(peer,info,sizeof(info))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (ep.rx_len != 1 || ep.rx[0] != 0x42 || !v42_tx_drained(rx)
        || !v42_get_far_busy_status(rx)) goto done;
    ep.tx_len = 256;
    pump_ack_wire(rx,peer,wire,9600*2);
    if (!w.poll || w.info != 1) goto done;
    const uint8_t rr[] = {1,1,3};
    if (hdlc_tx_frame(peer,rr,sizeof(rr))) goto done;
    pump_ack_wire(rx,peer,wire,1600);
    ok = w.info == 2 && w.last_ns == 1 && !v42_get_far_busy_status(rx)
       && ep.connected && !ep.disconnected && !w.disc;
done:
    if (!ok) fprintf(stderr,"busy piggyback: poll=%d info=%d busy=%d rx=%d DISC=%d\n",
                     w.poll,w.info,rx ? v42_get_far_busy_status(rx) : -1,ep.rx_len,w.disc);
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* V.42 8.5.1: lose 126 on three successive passes, including a burst
   crossing sequence zero. Only a repeated or decreasing offset proves
   a new pass. No timer expires during the three bursts. */
static bool repeated_reject(bool compat)
{
    endpoint_t ep = {0};
    supervisory_reply_t reply = {0};
    v42_state_t *rx = v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_supervisory,&reply);
    bool ok = false;
    if (!rx || !peer || !wire) goto done;
    v42_set_bit_rate(rx,56000);
    v42_set_duplicate_rr_compat(rx,compat);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t bursts[] = {127,0,1, 1,2, 127,0, 126,127,0};
    /* V.42 8.4.6 Note 2 and 8.5.1: answer polls during an existing
       REJ with RR(F=1), retaining N(R)=126 until the gap closes. */
    const uint8_t poll[] = {1,1,0, 1,0, 0,1, 1,0,0};
    const uint8_t control[] = {9,1,0, 9,0, 9,1, 1,1,1};
    const uint8_t nr[] = {126,126,126, 126,126, 126,126, 127,0,1};
    for (int i=-1; i<126+(int)sizeof(bursts); i++) {
        int ns = i < 126 ? i : bursts[i-126];
        uint8_t frame[] = {3, (uint8_t)(2*ns), 0, (uint8_t)ns};
        if (i < 0) frame[1] = 0x7f;  /* SABME */
        if (i >= 126) frame[2] = poll[i-126];
        reply.count = 0;
        if (hdlc_tx_frame(peer,frame,i < 0 ? 2 : 4)) goto done;
        for (int bit=0; bit<384; bit++) {
            v42_rx_bit(rx,hdlc_tx_get_bit(peer));
            hdlc_rx_put_bit(wire,v42_tx_bit(rx));
        }
        if (i >= 0 && i < 126) {
            if (reply.count != 1 || reply.control != 1 || reply.nr_f != 2*(i+1)) goto done;
        } else if (i >= 126) {
            int j = i-126;
            if (reply.count != (control[j] != 0)
                || (reply.count && (reply.addr != 3 || reply.control != control[j]
                                    || reply.nr_f != 2*nr[j] + poll[j]))) {
                fprintf(stderr,"REJ burst %d: replies=%d control=%u N(R)/F=%u\n",
                        j,reply.count,reply.control,reply.nr_f);
                goto done;
            }
        }
    }
    ok = ep.rx_len == 129;
    for (int i=0; i<ep.rx_len; i++)
        if (ep.rx[i] != (i & 127)) ok = false;
done:
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}


/* Check wire replies rather than inspecting state: a near-wrap N(S) on
   a fresh link is not a duplicate; P/F, RNR and active REJ are retained. */
static bool duplicate_rr_guards(void)
{
    endpoint_t ep = {0};
    supervisory_reply_t reply = {0};
    v42_state_t *rx = v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_supervisory,&reply);
    bool ok = false;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,56000);
    v42_set_duplicate_rr_compat(rx,true);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t ns[] = {127,0,0,0,2,0,1,2};
    const uint8_t ctrl[] = {9,1,1,5,9,1,1,1};
    const uint8_t nr_f[] = {0,2,3,3,2,3,4,6};
    for (int i=-1; i<(int)sizeof(ns); i++) {
        if (i == 3) v42_set_local_busy_status(rx,true);
        if (i == 4) v42_set_local_busy_status(rx,false);
        /* Drain unsolicited busy/clear status before grading the reply. */
        if (i == 3 || i == 4)
            for (int j=0; j<384; j++) {
                v42_rx_bit(rx,hdlc_tx_get_bit(peer));
                hdlc_rx_put_bit(wire,v42_tx_bit(rx));
            }
        uint8_t frame[] = {3, i < 0 ? 0x7f : (uint8_t)(2*ns[i]),
                           (uint8_t)(i == 2 || i == 3 || i == 5),
                           i < 0 ? 0 : ns[i]};
        reply.count = 0;
        if (hdlc_tx_frame(peer,frame,i < 0 ? 2 : 4)) goto done;
        for (int j=0; j<384; j++) {
            v42_rx_bit(rx,hdlc_tx_get_bit(peer));
            hdlc_rx_put_bit(wire,v42_tx_bit(rx));
        }
        if (i >= 0 && (reply.count != 1 || reply.control != ctrl[i]
                       || reply.nr_f != nr_f[i])) {
            fprintf(stderr,"duplicate guard %d: replies=%d ctrl=%u nr_f=%u\n",
                    i,reply.count,reply.control,reply.nr_f);
            goto done;
        }
    }
    if (ep.rx_len != 3 || memcmp(ep.rx,"\x00\x01\x02",3)) goto done;
    /* Acknowledge an outbound I-frame then replay a duplicate carrying
       its old N(R). V.42 8.5.2 requires DISC, even in compatibility mode. */
    ep.tx_len = 1;
    for (int j=0; j<384; j++) {
        v42_rx_bit(rx,hdlc_tx_get_bit(peer));
        hdlc_rx_put_bit(wire,v42_tx_bit(rx));
    }
    if (ep.tx_pos != 1) goto done;
    const uint8_t rr[] = {3,1,2};
    const uint8_t stale[] = {3,4,0,2};
    const uint8_t sabme[] = {3,0x7f};
    const uint8_t near_wrap[] = {3,254,0,127};
    const uint8_t ua[] = {1,0x73}; /* finish prior DISC before new call */
    const uint8_t *frames[] = {rr,stale,ua,sabme,near_wrap};
    const int sizes[] = {3,4,2,2,4};
    for (int i=0; i<5; i++) {
        reply.count = reply.disc = 0;
        if (i == 3) {
            if (!ep.disconnected) goto done;
            v42_restart(rx);
            hdlc_tx_flags(peer,16);
            for (int j=0; j<384; j++) {
                v42_rx_bit(rx,hdlc_tx_get_bit(peer));
                hdlc_rx_put_bit(wire,v42_tx_bit(rx));
            }
        }
        if (hdlc_tx_frame(peer,frames[i],sizes[i])) goto done;
        for (int j=0; j<384; j++) {
            v42_rx_bit(rx,hdlc_tx_get_bit(peer));
            hdlc_rx_put_bit(wire,v42_tx_bit(rx));
        }
        if (i == 1 && (reply.disc != 1 || reply.count != 0)) goto done;
        if (i == 4 && (reply.count != 1 || reply.control != 9 || reply.nr_f != 0))
            goto done;
    }
    ok = ep.rx_len == 3;
done:
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* Decode and re-encode complete HDLC frames at line rate. A bounded FIFO
   retains the extra frame in a duplicate injection without splicing bits.
   Both directions have the same store-and-forward delay in all controls. */
#define PROXY_QUEUE 128
typedef struct {
    hdlc_tx_state_t *tx;
    hdlc_rx_state_t *rx;
    struct { uint8_t bytes[256]; int len; } queue[PROXY_QUEUE];
    int head, tail;
    int iframes, rej, rr, injected, target, action;
    unsigned duplicate_mask;
    int srej, srej_bad_pf, seen_ns[128], dropped_srej;
    bool bad;
} frame_proxy_t;

static void proxy_enqueue(frame_proxy_t *p, const uint8_t *msg, int len)
{
    int next = (p->tail + 1) % PROXY_QUEUE;
    if (next == p->head || len > (int)sizeof(p->queue[0].bytes)) {
        p->bad = true;
        return;
    }
    memcpy(p->queue[p->tail].bytes, msg, (size_t)len);
    p->queue[p->tail].len = len;
    p->tail = next;
}

static void proxy_rx(void *user, const uint8_t *msg, int len, int ok)
{
    frame_proxy_t *p = user;
    if (len < 2) return;
    if (!ok) { p->bad = true; return; }
    bool info = len >= 3 && !(msg[1] & 1);
    bool rr = len == 3 && msg[1] == 1;
    if (info) { p->iframes++; p->seen_ns[msg[1] >> 1]++; }
    if (len == 3 && msg[1] == 13) {
        p->srej++;
        if (msg[2] & 1) p->srej_bad_pf++;
        if (p->action == 8 && !p->dropped_srej++) return;
    }
    if (info && p->action == 7) {
        unsigned offset = ((msg[1] >> 1) - p->target) & 127;
        if (offset < 3 && !(p->duplicate_mask & (1U << offset))) {
            p->duplicate_mask |= 1U << offset; p->injected++; return;
        }
    }
    if (rr) p->rr++;
    if (len == 3 && msg[1] == 9) p->rej++;
    /* Duplicate a short run across 127 -> 0, once per sequence. */
    if (info && p->action == 4) {
        unsigned offset = ((msg[1] >> 1) - 126) & 127;
        if (offset < 3 && (offset == 0 || p->duplicate_mask)
            && !(p->duplicate_mask & (1U << offset))) {
            p->duplicate_mask |= 1U << offset;
            p->injected++;
            proxy_enqueue(p,msg,len);
        }
    }
    if (!p->injected && ((info && (msg[1] >> 1) == p->target
            && (p->action == 1 || p->action == 2))
            || (rr && (msg[2] >> 1) == p->target && p->rr > 127 && p->action == 3))) {
        p->injected++;
        if (p->action != 1) return;
        proxy_enqueue(p, msg, len);
    }
    proxy_enqueue(p, msg, len);
}

static int proxy_bit(frame_proxy_t *p, int bit)
{
    hdlc_rx_put_bit(p->rx, bit);
    if (p->head != p->tail
        && hdlc_tx_frame(p->tx, p->queue[p->head].bytes,
                         p->queue[p->head].len) == 0)
        p->head = (p->head + 1) % PROXY_QUEUE;
    return hdlc_tx_get_bit(p->tx);
}

/* V.42 8.5.1/8.5.2: an I-frame duplicate must not be delivered
   twice; the cumulative acknowledgement and go-back-N recovery must
   remain valid, including across 127 -> 0. */
static bool frame_proxy_case(int scenario, int window, bool compat, int n401, int target)
{
    endpoint_t c, a;
    frame_proxy_t ca = {.target=target, .action=scenario == 3 ? 0
                         : scenario == 5 ? 1 : scenario == 6 ? 2 : scenario};
    frame_proxy_t ac = {.target=scenario >= 5 ? target : 0,
                         .action=scenario >= 5 ? 1 : scenario == 3 ? 3 : 0};
    v42_state_t *caller = NULL, *answerer = NULL;
    bool ok = false;
    int tick = 0;
    init_payload(&c, PAYLOAD_MAX, 0xC011CA11U);
    init_payload(&a, scenario == 3 ? 0 : PAYLOAD_MAX, 0xA45E42E2U);
    caller = v42_init(NULL, true, false, get_payload, put_payload, &c);
    answerer = v42_init(NULL, false, false, get_payload, put_payload, &a);
    ca.tx = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    ac.tx = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    ca.rx = hdlc_rx_init(NULL,false,false,1,proxy_rx,&ca);
    ac.rx = hdlc_rx_init(NULL,false,false,1,proxy_rx,&ac);
    if (!caller || !answerer || !ca.tx || !ac.tx || !ca.rx || !ac.rx)
        goto done;
    v42_set_status_callback(caller,status_changed,&c);
    v42_set_status_callback(answerer,status_changed,&a);
    v42_set_bit_rate(caller, 33600);
    v42_set_bit_rate(answerer, 33600);
    if (v42_set_link_parameters(caller,window,window,n401,n401)
        || v42_set_link_parameters(answerer,window,window,n401,n401))
        goto done;
    v42_set_duplicate_rr_compat(answerer,compat);
    v42_restart(caller);
    v42_restart(answerer);
    for (tick=0; tick<33600*20; tick++) {
        v42_rx_bit(answerer,proxy_bit(&ca,v42_tx_bit(caller)));
        v42_rx_bit(caller,proxy_bit(&ac,v42_tx_bit(answerer)));
        if (c.disconnected || a.disconnected || c.link_error || a.link_error
            || ca.bad || ac.bad) break;
        if (a.rx_len == c.tx_len && c.rx_len == a.tx_len) {
            ok = c.connected && a.connected && ca.injected+ac.injected == (scenario >= 5 ? 2 : scenario == 4 ? 3 : scenario != 0)
              && !memcmp(c.tx,a.rx,PAYLOAD_MAX) && !memcmp(a.tx,c.rx,(size_t)a.tx_len)
              && (!compat || (scenario != 1 && scenario != 4) || (ac.rej == 0 && ca.iframes == PAYLOAD_MAX/n401))
              && (scenario != 2 || window == 1 || ac.rej > 0);
            break;
        }
    }
    printf("      proxy case=%d k=%d compat=%d I=%d/%d REJ=%d/%d RR=%d/%d faults=%d elapsed=%.3fs bytes=%d/%d proxy_error=%d\n",
           scenario,window,compat,ca.iframes,ac.iframes,ca.rej,ac.rej,ca.rr,ac.rr,
           ca.injected+ac.injected,tick/33600.0,a.rx_len,c.rx_len,ca.bad||ac.bad);
done:
    if (caller) v42_free(caller);
    if (answerer) v42_free(answerer);
    if (ca.tx) hdlc_tx_free(ca.tx);
    if (ac.tx) hdlc_tx_free(ac.tx);
    if (ca.rx) hdlc_rx_free(ca.rx);
    if (ac.rx) hdlc_rx_free(ac.rx);
    return ok;
}

/* Compare negotiated s-SREJ and mandatory REJ through an independent
   complete-HDLC proxy. Lost frames (even across the sequence wrap) must
   never reach the application twice, and s-SREJ must not ACK anything. */
static bool srej_proxy_case(int window, int target, int loss, int offers, bool busy, bool lost_request)
{
    endpoint_t c, a;
    frame_proxy_t ca = {.target=target, .action=loss == 3 ? 7 : 2};
    frame_proxy_t ac = {.target=target, .action=lost_request ? 8 : loss == 4 ? 2 : 0};
    v42_state_t *caller = NULL, *answerer = NULL;
    v42_negotiated_parameters_t cp, ap;
    bool ok = false, busy_started = false, busy_cleared = false;
    int tick = 0, busy_at = 0;
    init_payload(&c, PAYLOAD_MAX, 0xC011CA11U);
    init_payload(&a, PAYLOAD_MAX, 0xA45E42E2U);
    caller = v42_init(NULL, true, false, get_payload, put_payload, &c);
    answerer = v42_init(NULL, false, false, get_payload, put_payload, &a);
    ca.tx = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    ac.tx = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    ca.rx = hdlc_rx_init(NULL,false,false,1,proxy_rx,&ca);
    ac.rx = hdlc_rx_init(NULL,false,false,1,proxy_rx,&ac);
    if (!caller || !answerer || !ca.tx || !ac.tx || !ca.rx || !ac.rx)
        goto done;
    v42_set_status_callback(caller,status_changed,&c);
    v42_set_status_callback(answerer,status_changed,&a);
    v42_set_bit_rate(caller,33600);
    v42_set_bit_rate(answerer,33600);
    if (v42_set_link_parameters(caller,window,window,16,16)
        || v42_set_link_parameters(answerer,window,window,16,16))
        goto done;
    v42_set_single_srej(caller,offers & 1);
    v42_set_single_srej(answerer,offers & 2);
    v42_restart(caller);
    v42_restart(answerer);
    for (tick=0; tick<33600*20; tick++) {
        v42_rx_bit(answerer,proxy_bit(&ca,v42_tx_bit(caller)));
        v42_rx_bit(caller,proxy_bit(&ac,v42_tx_bit(answerer)));
        if (busy && !busy_started && ac.srej) {
            v42_set_local_busy_status(answerer,true);
            busy_started = true; busy_at = tick;
        }
        if (busy_started && !busy_cleared && tick-busy_at > 3360) {
            v42_set_local_busy_status(answerer,false);
            busy_cleared = true;
        }
        if (c.disconnected || a.disconnected || c.link_error || a.link_error || ca.bad || ac.bad)
            break;
        if (a.rx_len == c.tx_len && c.rx_len == a.tx_len) {
            bool agreed = offers == 3;
            ok = !v42_get_negotiated_parameters(caller,&cp)
                && !v42_get_negotiated_parameters(answerer,&ap)
                && cp.single_srej == agreed && ap.single_srej == agreed
                && ca.injected == (loss == 4 ? 1 : loss)
                && ac.injected == (loss == 4) && !memcmp(c.tx,a.rx,PAYLOAD_MAX)
                && !memcmp(a.tx,c.rx,PAYLOAD_MAX) && !ac.srej_bad_pf && !ca.srej_bad_pf
                && (agreed && window > 1 ? ac.srej > 0 : ac.srej == 0)
                && (loss != 4 || (ca.srej == 1 && ac.iframes == PAYLOAD_MAX/16 + 1))
                && (!agreed || busy || lost_request ||
                     (ac.rej == 0 && ca.iframes == PAYLOAD_MAX/16 + (loss == 4 ? 1 : loss)))
                && (!busy || busy_cleared);
            break;
        }
    }
    printf("      srej offers=%d k=%d target=%d loss=%d busy=%d lost_srej=%d I=%d/%d SREJ=%d REJ=%d bytes=%d/%d elapsed=%.3fs\n",
           offers,window,target,loss,busy,lost_request,ca.iframes,ac.iframes,ac.srej,ac.rej,a.rx_len,c.rx_len,tick/33600.0);
done:
    if (caller) v42_free(caller);
    if (answerer) v42_free(answerer);
    if (ca.tx) hdlc_tx_free(ca.tx);
    if (ac.tx) hdlc_tx_free(ac.tx);
    if (ca.rx) hdlc_rx_free(ca.rx);
    if (ac.rx) hdlc_rx_free(ac.rx);
    return ok;
}

static bool run_xid_dialogue(int forced, int peer_octets)
{
    endpoint_t ep = {0};
    xid_dialogue_t d = {.ep=&ep, .peer_octets=peer_octets, .forced=forced};
    v42_state_t *caller = v42_init(NULL,true,false,get_payload,put_payload,&ep);
    d.peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,xid_dialogue_frame,&d);
    bool ok = false;
    if (!caller || !d.peer || !wire) goto done;
    v42_set_status_callback(caller,status_changed,&ep);
    v42_set_compression(caller,3,1024,32);
    bool timed = peer_octets < 0 || peer_octets >= 30;
    if (timed) v42_set_bit_rate(caller,2400);
    if (forced) v42_set_xid_optional_functions_octets(caller,forced);
    v42_restart(caller);
    hdlc_tx_flags(d.peer,16);
    bool data_sent = false;
    for (int i=0; i<(timed ? 100000 : 4096); i++) {
        hdlc_rx_put_bit(wire,v42_tx_bit(caller));
        v42_rx_bit(caller,hdlc_tx_get_bit(d.peer));
        if (ep.connected && !data_sent) {
            const uint8_t data[] = {1,0,0,'R','F'};
            data_sent = hdlc_tx_frame(d.peer,data,sizeof(data)) == 0;
        }
        if (ep.connected && ep.rx_len >= 4 && d.acknowledgement_checks >= 2) break;
    }
    int expected = peer_octets == -4 ? 4
                 : peer_octets == 40 ? 2 : 1;
    if (peer_octets == -3 || peer_octets <= -5)
        /* Lost offer, four-octet retry, compatibility offer, then the configured N400=5. */
        ok = ep.link_error && !ep.xid_negotiated && !ep.connected
          && d.sabme == 0 && d.total_requests == 8;
    else if (peer_octets == 2)
        ok = !ep.xid_negotiated && !ep.connected && d.sabme == 0;
    else
        ok = !d.early_commit && d.requests == expected && d.sabme == 1
          && d.widths[0] == (forced ? forced : 3)
          && (expected == 1 || d.widths[1] == 4)
          && (expected != 4 || (d.widths[2] == 3 && d.widths[3] == 3))
          && ep.xid_events == 1 && ep.connected
          && ep.rx_len == 4 && memcmp(ep.rx,"RFPF",4) == 0
          && d.acknowledgement_checks == 2 && !d.bad_acknowledgement;
    /* A new link must start with the configured format, not retain fallback. */
    if (ok && peer_octets == 40) {
        ep.xid_negotiated = ep.connected = false;
        d.requests = d.sabme = 0; d.early_commit = false;
        v42_restart(caller);
        for (int i=0; i<1000 && d.requests == 0; i++) {
            hdlc_rx_put_bit(wire,v42_tx_bit(caller));
            v42_rx_bit(caller,hdlc_tx_get_bit(d.peer));
        }
        ok = d.requests > 0 && d.widths[0] == 3;
    }
done:
    if (!ok) fprintf(stderr,"xid dialogue force=%d peer=%d requests=%d widths=%d/%d SABME=%d early=%d events=%d connected=%d rx=%d\n",forced,peer_octets,d.requests,d.widths[0],d.widths[1],d.sabme,d.early_commit,ep.xid_events,ep.connected,ep.rx_len);
    if (wire) hdlc_rx_free(wire);
    if (d.peer) hdlc_tx_free(d.peer);
    if (caller) v42_free(caller);
    return ok;
}

static bool v44_xid_offer(void)
{
    static const uint8_t tail[] = {
        0xff,0x40,3,'V','4','4',0x41,1,0,0x42,1,1,
        0x43,2,4,0,0x44,2,3,0,0x45,1,64,0x46,1,48,
        0x47,2,12,0,0x48,2,8,0
    };
    v42_v44_parameters_t p = {0,1,1024,768,64,48,3072,2048};
    endpoint_t ep = {0}; xid_wire_t wire = {0};
    v42_state_t *caller = v42_init(NULL,true,false,get_payload,put_payload,&ep);
    hdlc_rx_state_t *rx = hdlc_rx_init(NULL,false,false,1,capture_v44_xid,&wire);
    bool ok = false;
    if (caller && rx && v42_set_v44(caller,&p) == 0) {
        v42_restart(caller);
        for (int i = 0; i < 2048; i++) hdlc_rx_put_bit(rx,v42_tx_bit(caller));
        /* Header=3, parameter group=22, V.44 user data=34. No private group. */
        ok = wire.len == 59 && wire.bytes[3] == 0x80 && wire.bytes[5] == 19
             && memcmp(wire.bytes+25,tail,sizeof(tail)) == 0;
    }
    if (rx) hdlc_rx_free(rx);
    if (caller) v42_free(caller);
    return ok;
}
/* Inject XID responses after the caller issues its initial command. */
static void xid_limits(void)
{
    endpoint_t ep = {0};
    v42_state_t *caller = v42_init(NULL,true,false,get_payload,put_payload,&ep);
    v42_v44_parameters_t local = {0,1,1024,512,64,32,3072,1024};
    v42_negotiated_parameters_t agreed;
    CHECK(caller && !v42_set_v44(caller,&local), "V.44 TX-only caller setup");
    if (!caller) return;
    v42_set_status_callback(caller,status_changed,&ep);
    v42_restart(caller);
    for (int i=0; i<1024; i++) (void)v42_tx_bit(caller);
    /* Table 10: P1R=65535, no P3R. Its default is 196605. */
    uint8_t reply[] = {3,0xaf,0x82,0xff,0x40,3,'V','4','4',0x41,1,0,
                       0x42,1,2,0x44,2,255,255};
    lapm_receive(caller,reply,sizeof(reply),1);
    CHECK(ep.xid_events == 1 && !v42_get_negotiated_parameters(caller,&agreed)
          && agreed.v44_valid && agreed.v44.tx_history == 3072
          && agreed.v44.tx_codewords == 1024 && agreed.v44.directions == 1,
          "V.44 large implicit history intersects with local limit");
    const uint8_t corrected[] = {3,0xaf,0x82,0xff,0x40,3,'V','4','4',0x41,1,0,
                                 0x42,1,2,0x44,2,2,0};
    static const struct {
        const char *label;
        int length;
        uint8_t bytes[16];
    } bad[] = {
        {"V.42 rejects zero window", 9, {3,0xaf,0x82,0x80,0,3,8,1,0}},
        {"V.42 rejects oversized window reply", 9, {3,0xaf,0x82,0x80,0,3,7,1,16}},
        {"V.42 rejects fractional N401", 10, {3,0xaf,0x82,0x80,0,4,5,2,4,1}},
        {"V.42 rejects oversized N401 reply", 10, {3,0xaf,0x82,0x80,0,4,6,2,4,8}},
        {"V.44 rejects unrequested compression direction", 15,
         {3,0xaf,0x82,0xff,0x40,3,'V','4','4',0x41,1,0,0x42,1,3}}
    };
    for (size_t j=0; j<sizeof(bad)/sizeof(bad[0]); j++) {
        ep.xid_events = 0;
        v42_restart(caller);
        for (int i=0; i<1024; i++) (void)v42_tx_bit(caller);
        lapm_receive(caller,bad[j].bytes,bad[j].length,1);
        CHECK(!ep.xid_events && v42_get_negotiated_parameters(caller,&agreed) == -1, bad[j].label);
        lapm_receive(caller,corrected,sizeof(corrected),1);
        CHECK(ep.xid_events == 1 && !v42_get_negotiated_parameters(caller,&agreed)
              && agreed.v44_valid && agreed.v44.directions == 1,
              "V.42 accepts corrected V.44 response");
    }
    v42_free(caller);
}

static bool v44_peer_xid(int direction, bool malformed, bool defaults, bool support)
{
    /* Foreign CX93001 XID; C0=3 supports post-link negotiation. Our C0=0
       chooses XID parameters under V.44 Cor.1/2002, 7.4.1. */
    static const uint8_t captured[] = {
        3,0xaf,0x82,0x80,0,0x13,3,3,0x8a,0x89,0,5,2,4,0,6,2,4,0,7,1,15,8,1,15,
        0xff,0x40,3,'V','4','4',0x41,1,3,0x42,1,3,
        0x43,2,2,0,0x44,2,2,0,0x45,1,32,0x46,1,32,
        0x47,2,4,0,0x48,2,4,0
    };
    uint8_t frame[sizeof(captured)]; memcpy(frame,captured,sizeof(frame));
    int n = sizeof(frame);
    frame[36] = (uint8_t)direction;
    if (malformed) { frame[39] = 0; frame[40] = 1; } /* P1T=1 */
    if (defaults) n = 34; /* Through C0: default P0..P3 apply. */
    endpoint_t ep = {0};
    v42_v44_parameters_t local = {0,3,2048,2048,255,255,12288,12288};
    v42_negotiated_parameters_t agreed = {0};
    v42_state_t *caller = v42_init(NULL,true,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *tx = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    bool ok = false;
    if (caller && tx && (!support || v42_set_v44(caller,&local) == 0)) {
        v42_set_status_callback(caller,status_changed,&ep);
        /* Keep this single-frame fixture focused on V.44 parameter parsing. */
        v42_set_xid_optional_functions_octets(caller,4);
        v42_restart(caller);
        hdlc_tx_flags(tx,16); hdlc_tx_frame(tx,frame,n);
        for (int i = 0; i < 2048; i++) {
            (void)v42_tx_bit(caller);
            v42_rx_bit(caller,hdlc_tx_get_bit(tx));
        }
        int status = v42_get_negotiated_parameters(caller,&agreed);
        if (malformed) ok = !ep.xid_negotiated && status == -1;
        else if (!support) ok = ep.xid_negotiated && status == 0
                                && !agreed.v44_valid && agreed.compression_p0 == 0;
        else ok = ep.xid_negotiated && status == 0 && agreed.v44_valid
                  && agreed.compression_p0 == 0 && agreed.v44.capability == 0
                  && agreed.v44.directions == (defaults ? 3 : ((direction&1)<<1)|((direction&2)>>1))
                  && agreed.v44.tx_codewords == (defaults ? 1024 : 512)
                  && agreed.v44.rx_codewords == (defaults ? 1024 : 512)
                  && agreed.v44.tx_max_string == (defaults ? 255 : 32)
                  && agreed.v44.tx_history == (defaults ? 3072 : 1024);
    }
    if (tx) hdlc_tx_free(tx);
    if (caller) v42_free(caller);
    return ok;
}

/* V.92 9.10.3 (Amd.2): suspend both ends mid-transfer, carry line noise
 * through the hold, resume at a different rate.  The link must come back
 * without a second XID, without re-establishment, byte-exact, and promptly:
 * the frame cut off by the hold is recovered by the resume checkpoint, not
 * by waiting out T401.  `cut` moves the suspension across frame phases. */
static bool run_hold_case(int rate_before, int rate_after, int cut, int *resume_ms)
{
    endpoint_t c_ep, a_ep;
    v42_state_t *c, *a;
    const int len = 2048;
    uint64_t t, hold_at = 0, resumed_at = 0, back_at = 0;
    int c_rx_at_hold = 0, a_rx_at_hold = 0;
    uint32_t noise = 0x12345678U + (uint32_t)cut;
    bool ok;

    init_payload(&c_ep, len, 0x0BADF00DU);
    init_payload(&a_ep, len, 0x5EED1234U);
    c = v42_init(NULL, true, true, get_payload, put_payload, &c_ep);
    a = v42_init(NULL, false, true, get_payload, put_payload, &a_ep);
    v42_set_status_callback(c, status_changed, &c_ep);
    v42_set_status_callback(a, status_changed, &a_ep);
    v42_set_bit_rate(c, rate_before);
    v42_set_bit_rate(a, rate_before);
    v42_restart(c);
    v42_restart(a);

    for (t = 1; t < (uint64_t)rate_before * 60U; t++) {
        int cb, ab;

        if (!hold_at && c_ep.connected && a_ep.connected
            && c_ep.rx_len >= 512 + cut && a_ep.rx_len >= 512) {
            hold_at = t;
            c_rx_at_hold = c_ep.rx_len;
            a_rx_at_hold = a_ep.rx_len;
            v42_suspend(c);
            v42_suspend(a);
            /* The hold, then Phase 1-4 at the new rate: the line carries
             * ANSam/training, i.e. not LAPM.  Clock 30 s of it as noise --
             * longer than N400 x T401, so a stack whose acknowledgement
             * timers kept running would give up and disconnect. */
            for (int i = 0; i < rate_before * 30; i++) {
                noise = noise * 1103515245U + 12345U;
                v42_rx_bit(c, (noise >> 16) & 1);
                v42_rx_bit(a, (noise >> 17) & 1);
                if (v42_tx_bit(c) != 1 || v42_tx_bit(a) != 1)
                    return false;
            }
            if (!v42_is_suspended(c) || c_ep.disconnected || a_ep.disconnected)
                return false;
            v42_resume(c, rate_after);
            v42_resume(a, rate_after);
            resumed_at = t;
        }
        cb = v42_tx_bit(c);
        v42_rx_bit(a, cb);
        ab = v42_tx_bit(a);
        v42_rx_bit(c, ab);
        if (resumed_at && !back_at
            && c_ep.rx_len > c_rx_at_hold && a_ep.rx_len > a_rx_at_hold)
            back_at = t;
        if (c_ep.rx_len == len && a_ep.rx_len == len)
            break;
    }
    if (resume_ms)
        *resume_ms = back_at ? (int)((back_at - resumed_at) * 1000U / (uint64_t)rate_after) : -1;
    ok = hold_at && back_at
      && c_ep.xid_events == 1 && a_ep.xid_events == 1
      && c_ep.connected && a_ep.connected
      && !c_ep.disconnected && !a_ep.disconnected
      && !c_ep.link_error && !a_ep.link_error
      && v42_get_bit_rate(c) == rate_after
      && c_ep.rx_len == len && a_ep.rx_len == len
      && memcmp(c_ep.rx, a_ep.tx, len) == 0
      && memcmp(a_ep.rx, c_ep.tx, len) == 0;
    v42_free(c);
    v42_free(a);
    return ok;
}

/* V.90 9.6 / V.34 11.6: a renegotiation loses what is on the line both ways
 * while both ends go on sending, until the window is full.  With no new
 * I-frame there is no N(S) gap to draw a REJ, so the data comes back only by
 * the 8.4.8 enquiry: at once when the line is reported restored, else on
 * T401.  Returns the time to new data at the far end, in ms, or -1. */
static int line_loss_recovery_ms(int bit_rate, bool report)
{
    endpoint_t c_ep, a_ep;
    v42_state_t *c, *a;
    const int len = PAYLOAD_MAX;
    uint64_t t, cut_at = 0, restored_at = 0;
    int rx_at_cut = 0, ms = -1;

    init_payload(&c_ep, 0, 0x0BADF00DU);
    init_payload(&a_ep, len, 0x5EED1234U);
    c = v42_init(NULL, true, true, get_payload, put_payload, &c_ep);
    a = v42_init(NULL, false, true, get_payload, put_payload, &a_ep);
    v42_set_status_callback(c, status_changed, &c_ep);
    v42_set_status_callback(a, status_changed, &a_ep);
    v42_set_bit_rate(c, bit_rate);
    v42_set_bit_rate(a, bit_rate);
    v42_restart(c);
    v42_restart(a);
    for (t = 1; t < (uint64_t)bit_rate*30U; t++) {
        int cb = v42_tx_bit(c), ab = v42_tx_bit(a);
        bool cut;

        if (!cut_at && c_ep.rx_len >= 512)
            cut_at = t;
        cut = cut_at && t < cut_at + (uint64_t)bit_rate/2U;
        if (cut_at && !cut && !restored_at) {
            restored_at = t;
            rx_at_cut = c_ep.rx_len;
            if (report) {
                v42_line_restored(a);
                v42_line_restored(c);
            }
        }
        v42_rx_bit(a, cut ? 1 : cb);
        v42_rx_bit(c, cut ? 1 : ab);
        if (restored_at && ms < 0 && c_ep.rx_len > rx_at_cut)
            ms = (int)((t - restored_at)*1000U/(uint64_t)bit_rate);
        if (c_ep.rx_len == len)
            break;
    }
    if (c_ep.rx_len != len || memcmp(c_ep.rx, a_ep.tx, len) || c_ep.disconnected || a_ep.disconnected)
        ms = -1;
    v42_free(c);
    v42_free(a);
    return ms;
}

/* V.42 8.10's detection phase is optional: a far end that skips it opens
 * with LAPM flags (slmodemd's V.32bis originator does).  The end that is
 * detecting must take the flags as the answer instead of waiting out T400 and
 * falling back to buffered mode.  skip_caller picks which end skips. */
static bool run_one_sided_detection_case(int bit_rate, bool skip_caller)
{
    endpoint_t c_ep, a_ep;
    v42_state_t *c, *a;
    endpoint_t *det_ep = skip_caller ? &a_ep : &c_ep;
    bool ok;

    init_payload(&c_ep, 1024, 0x1234567U);
    init_payload(&a_ep, 1024, 0x7654321U);
    c = v42_init(NULL, true, !skip_caller, get_payload, put_payload, &c_ep);
    a = v42_init(NULL, false, skip_caller, get_payload, put_payload, &a_ep);
    if (!c || !a)
        return false;
    v42_set_status_callback(c, status_changed, &c_ep);
    v42_set_status_callback(a, status_changed, &a_ep);
    v42_set_bit_rate(c, bit_rate);
    v42_set_bit_rate(a, bit_rate);
    v42_restart(c);
    v42_restart(a);
    for (uint64_t tick = 1; tick < (uint64_t)bit_rate*20U; tick++) {
        c_ep.tick = a_ep.tick = tick;
        v42_rx_bit(a, v42_tx_bit(c));
        v42_rx_bit(c, v42_tx_bit(a));
        if (c_ep.rx_len == 1024 && a_ep.rx_len == 1024)
            break;
    }
    ok = det_ep->detecting && det_ep->detection_succeeded
      && !det_ep->detection_unsupported
      && c_ep.connected && a_ep.connected
      && c_ep.rx_len == 1024 && a_ep.rx_len == 1024
      && memcmp(c_ep.rx, a_ep.tx, 1024) == 0
      && memcmp(a_ep.rx, c_ep.tx, 1024) == 0;
    v42_free(c);
    v42_free(a);
    return ok;
}

/* V.42 7.2.1.3 detects the ODP from "four DC1s of alternating parity"; the
 * 8 to 16 ones of 7.2.1.2 are how an originator sends it, not part of the
 * answerer's test.  The Intel 537EP sends DC1-even and DC1-odd back to back
 * and then ~600 ones (measured on its V.90 upstream, 2026-11-30).  The
 * answerer must still find it (and send ADP), not fall back at T400.
 * ones_between/ones_after: the idle ones beyond each stop bit. */
static void put_async_char(v42_state_t *a, uint8_t c)
{
    v42_rx_bit(a, 0);
    for (int b = 0; b < 8; b++)
        v42_rx_bit(a, (c >> b) & 1);
    v42_rx_bit(a, 1);
}

static bool run_odp_spacing_case(int bit_rate, int ones_between, int ones_after)
{
    endpoint_t ep;
    v42_state_t *a;
    int adp_bits = 0;
    bool ok;

    init_payload(&ep, 0, 0);
    a = v42_init(NULL, false, true, get_payload, put_payload, &ep);
    if (!a)
        return false;
    v42_set_status_callback(a, status_changed, &ep);
    v42_set_bit_rate(a, bit_rate);
    v42_restart(a);
    for (int i = 0; i < 64; i++)
        v42_rx_bit(a, 1);
    for (int rep = 0; rep < 4; rep++) {
        put_async_char(a, 0x11);
        for (int i = 0; i < ones_between; i++)
            v42_rx_bit(a, 1);
        put_async_char(a, 0x91);
        for (int i = 0; i < ones_after; i++)
            v42_rx_bit(a, 1);
    }
    /* Detected, the answerer sends ADP ("E" and "C"): zeros in its marks. */
    for (int i = 0; i < 2000; i++) {
        int bit = v42_tx_bit(a);

        adp_bits += bit ? 0 : 1;
        v42_rx_bit(a, 1);
    }
    ok = ep.detecting && !ep.detection_unsupported && adp_bits > 0;
    v42_free(a);
    return ok;
}

/* Observe a real unanswered T401 series without changing LAPM recovery.
   Busy peers, idle links, ACK progress and a final response are distinct. */
static bool tx_recovery_observation(void)
{
    endpoint_t ep = {0};
    ack_wire_t w = {0};
    v42_state_t *rx = v42_init(NULL,false,false,get_payload,put_payload,&ep);
    hdlc_tx_state_t *peer = hdlc_tx_init(NULL,false,1,false,NULL,NULL);
    hdlc_rx_state_t *wire = hdlc_rx_init(NULL,false,false,1,capture_ack_wire,&w);
    bool ok = false;
    int ack = -1;
    if (!rx || !peer || !wire) goto done;
    v42_set_status_callback(rx,status_changed,&ep);
    v42_set_bit_rate(rx,9600);
    v42_set_n400(rx,20);
    v42_restart(rx);
    hdlc_tx_flags(peer,16);
    const uint8_t sabme[] = {3,0x7f};
    if (hdlc_tx_frame(peer,sabme,sizeof(sabme))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (!ep.connected || v42_tx_recovery_polls(rx,&ack)!=0 || ack!=0) goto done;
    ep.tx_len = 256;
    pump_ack_wire(rx,peer,wire,2800);
    if (w.info!=2 || v42_tx_recovery_polls(rx,&ack)!=0) goto done;
    pump_ack_wire(rx,peer,wire,9600*4);
    if (v42_tx_recovery_polls(rx,&ack)<3 || ack!=0) goto done;
    /* Peer commands still update V(A), but are not final responses. */
    const uint8_t progress[] = {3,1,3};
    if (hdlc_tx_frame(peer,progress,sizeof(progress))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (v42_tx_recovery_polls(rx,&ack)<3 || ack!=1) goto done;
    const uint8_t busy[] = {3,5,2};
    if (hdlc_tx_frame(peer,busy,sizeof(busy))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    if (v42_tx_recovery_polls(rx,&ack)!=0 || !v42_get_far_busy_status(rx)) goto done;
    const uint8_t final[] = {1,1,5}; /* F=1, ACK both I-frames */
    if (hdlc_tx_frame(peer,final,sizeof(final))) goto done;
    pump_ack_wire(rx,peer,wire,384);
    ok = v42_tx_recovery_polls(rx,&ack)==0 && ack==2
      && v42_tx_drained(rx) && ep.connected && !w.disc;
done:
    if (!ok) fprintf(stderr,"recovery observation: poll=%d ACK=%d I=%d\n",w.poll,ack,w.info);
    if (wire) hdlc_rx_free(wire);
    if (peer) hdlc_tx_free(peer);
    if (rx) v42_free(rx);
    return ok;
}

/* Repeat independent link-loss episodes, then model an endlessly failing
   renegotiation. Only real cumulative ACK progress renews the budget. */
static bool lapm_watch_budget(void)
{
    v92_lapm_watch_t w;
    v92_lapm_watch_init(&w);
    if (v92_lapm_watch_observe(&w,0,119,2)
        || v92_lapm_watch_observe(&w,1,119,2)
        || v92_lapm_watch_observe(&w,2,119,2)
        || !v92_lapm_watch_observe(&w,3,119,2)) return false;
    v92_lapm_watch_requested(&w);
    v92_lapm_watch_reset_poll(&w);
    /* Retry with no ACK progress; successful physical RN did not reset used. */
    if (v92_lapm_watch_observe(&w,4,119,2)
        || v92_lapm_watch_observe(&w,6,119,2)
        || !v92_lapm_watch_observe(&w,7,119,2)) return false;
    v92_lapm_watch_requested(&w);
    v92_lapm_watch_reset_poll(&w);
    if (v92_lapm_watch_observe(&w,0,119,2)
        || v92_lapm_watch_observe(&w,1,119,2)
        || v92_lapm_watch_observe(&w,9,119,2)) return false;
    /* Progress across modulo-128 wrap: 15 frames is not enough. */
    if (v92_lapm_watch_observe(&w,0,0,2)
        || v92_lapm_watch_observe(&w,0,6,2)
        || w.used!=2 || w.acked!=15) return false;
    if (v92_lapm_watch_observe(&w,0,7,2) || w.used!=0) return false;
    if (v92_lapm_watch_observe(&w,1,7,2)
        || v92_lapm_watch_observe(&w,2,7,2)
        || !v92_lapm_watch_observe(&w,3,7,2)) return false;
    /* ACK advance during poll 3 makes its old attempts stale. */
    if (v92_lapm_watch_observe(&w,3,8,2)
        || v92_lapm_watch_observe(&w,5,8,2)
        || !v92_lapm_watch_observe(&w,6,8,2)) return false;
    v92_lapm_watch_requested(&w);
    v92_lapm_watch_reset_poll(&w);
    if (w.used!=1 || v92_lapm_watch_observe(&w,9,-1,2)) return false;
    return !v92_lapm_watch_observe(&w,1,8,0)
        && !v92_lapm_watch_observe(&w,5,8,0);
}

int main(void)
{
    CHECK(lapm_watch_budget(), "V.92 stalled-LAPM recovery budget requires real ACK progress");
    CHECK(tx_recovery_observation(), "Observe T401 without changing LAPM and exclude far busy");
    static const int rates[] = { 2400, 9600, 28800, 33600 };
    char label[128];

    for (size_t i = 0; i < sizeof(rates)/sizeof(rates[0]); i++) {
        snprintf(label, sizeof(label),
                 "V.42 detects, connects, and transfers at %d bit/s", rates[i]);
        CHECK(run_link_case(rates[i], 1024, 0, false, false, 0), label);
        snprintf(label, sizeof(label),
                 "V.42 T400 is clocked at the configured %d bit/s", rates[i]);
        CHECK(run_detection_timeout_case(rates[i]), label);
    }
    CHECK(run_odp_spacing_case(31200, 8, 8),
          "V.42 answerer detects an ODP with 8 ones after each DC1");
    CHECK(run_odp_spacing_case(31200, 0, 600),
          "V.42 answerer detects the Intel's back-to-back DC1s with 600 ones after (7.2.1.3)");
    CHECK(run_one_sided_detection_case(14400, true),
          "V.42 answerer detecting takes a non-detecting originator's flags as LAPM");
    CHECK(run_one_sided_detection_case(14400, false),
          "V.42 originator detecting takes a non-detecting answerer's flags as LAPM");
    CHECK(run_link_case(9600, 2048, 5000, false, false, 0),
          "V.42 retransmits corrupted frames without payload corruption");
    CHECK(run_link_case(9600, 2048, 0, true, false, 0),
          "V.42 RNR/RR backpressure pauses and resumes byte-exact transfer");
    CHECK(run_link_case(9600, 1024, 0, false, true, 0),
          "V.42 DISC/UA release disconnects both endpoints cleanly");
    CHECK(establish_wire_case(0), "V.42 SABME ignores UA(F=0), retries, accepts UA(F=1)");
    {
        int waited = line_loss_recovery_ms(50666, false), polled = line_loss_recovery_ms(50666, true);

        printf("      renegotiation loss, 50666 bit/s: data back after %d ms on T401, %d ms polled\n",
               waited, polled);
        CHECK(waited > 300 && polled >= 0 && polled < 100,
              "V.42 8.4.8: enquiry on line restoration recovers without waiting out T401");
    }
    CHECK(establish_wire_case(1), "V.42 lost UA: supervisory frame completes establishment and stops T401");
    CHECK(establish_wire_case(2), "V.42 lost UA: I frame completes establishment and stops T401");
    CHECK(establish_wire_case(3), "V.42 SABME retry exhaustion stops after exactly N400 retransmissions");
    for (int i=0; i<5; i++) {
        snprintf(label,sizeof(label),"V.42 connected SABME case %d (8.4.9.1)",i);
        CHECK(connected_sabme_case(i),label);
    }
    for (int cmd=0; cmd<=1; cmd++) {
        for (int c=0x11; c<=0x1d; c+=4) {
            snprintf(label,sizeof(label),"V.42 undefined S control %02x cmd=%d (8.5.5)",c,cmd);
            CHECK(undefined_control_case(cmd,c,0),label);
        }
        CHECK(undefined_control_case(cmd,0x23,0),"V.42 undefined U control (8.5.5)");
        CHECK(undefined_control_case(cmd,0x01,4),"V.42 wrong-length S frame (8.5.5)");
        CHECK(undefined_control_case(cmd,cmd ? 0x7f : 0x73,3),
              "V.42 wrong-length SABME/UA (8.5.5)");
    }
    CHECK(fcs_wire_case(true,true,true,true),"V.42 caller XID16 selects SABME32 and UA32");
    CHECK(fcs_wire_case(true,true,false,false),"V.42 caller uses FCS16 if peer declines");
    CHECK(fcs_wire_case(false,true,true,true),"V.42 called dual-FCS accepts SABME32");
    CHECK(fcs_wire_case(false,true,true,false),"V.42 called dual-FCS accepts SABME16");
    CHECK(fcs_wire_case(false,false,true,false),"V.42 called declines extended FCS by default");
    CHECK(release_wire_case(0), "V.42 DISC ignores I/S and UA(F=0), accepts UA(F=1)");
    CHECK(release_wire_case(1), "V.42 DISC accepts DM(F=1)");
    CHECK(release_wire_case(2), "V.42 DISC retry exhaustion is not confirmation");
    CHECK(release_wire_case(3), "V.42 peer DISC reports release only after UA closing flag");
    CHECK(release_wire_case(4), "V.42 simultaneous DISC still transmits UA before release");
    CHECK(release_wire_case(5), "V.42 crossed DISC/SABME replies DM and preserves release (8.9.2)");
    CHECK(run_sustained_outage_case(2400),
          "V.42 sustained outage reaches explicit retry-exhaustion disconnect");
    CHECK(run_link_case(9600, 2048, 0, false, false, 3),
          "V.42 answerer detects a legacy command and carries exact data both ways");
    const char *proxy_cases[] = {"clean", "duplicate I", "lost I", "lost RR", "duplicate burst"};
    for (int k = 1; k <= 15; k += 14) {
        for (int scenario = 0; scenario < 5; scenario++) {
            for (int compat = 0; compat < 2; compat++) {
                snprintf(label,sizeof(label),"HDLC proxy %s k=%d compat=%d transfers exactly",proxy_cases[scenario],k,compat);
                CHECK(frame_proxy_case(scenario,k,compat != 0,16,127),label);
            }
        }
    }
    for (int n401=32; n401<=128; n401*=2)
        for (int k=3; k<=15; k+=4)
            for (int target=1; target<=15; target+=7) {
                snprintf(label,sizeof(label),"late ACK duplicate proxy n401=%d k=%d target=%d",n401,k,target);
                CHECK(frame_proxy_case(1,k,false,n401,target),label);
            }
    for (int k=3; k<=15; k+=4)
        for (int target=125; target<=127; target++) {
            snprintf(label,sizeof(label),"rewind across wrap n401=16 k=%d target=%d",k,target);
            CHECK(frame_proxy_case(1,k,false,16,target),label);
        }
    for (int n401=32; n401<=128; n401*=2)
        for (int k=3; k<=15; k+=6)
            for (int scenario=5; scenario<=6; scenario++) {
                snprintf(label,sizeof(label),"bidirectional frame faults scenario=%d n401=%d k=%d",scenario,n401,k);
                CHECK(frame_proxy_case(scenario,k,false,n401,8),label);
            }
    for (int offers=0; offers<=3; offers++)
        CHECK(srej_proxy_case(15,127,1,offers,false,false), "s-SREJ requires mutual XID agreement");
    CHECK(srej_proxy_case(1,127,1,3,false,false), "s-SREJ window=1 lost frame uses timer recovery");
    for (int k=7; k<=15; k+=4) {
        CHECK(srej_proxy_case(k,127,4,3,false,false), "s-SREJ simultaneous losses in both directions");
        for (int ns=125; ns<=127; ns++)
            CHECK(srej_proxy_case(k,ns,3,3,false,false), "s-SREJ three losses across wrap, only missing frames repeated");
        CHECK(srej_proxy_case(k,126,1,3,true,false), "s-SREJ busy clearance preserves payload");
        CHECK(srej_proxy_case(k,126,1,3,false,true), "lost s-SREJ recovered by T401");
    }
    CHECK(ack_overtakes_rewind(false), "late cumulative ACK advances rewind cursor, then newly queued I-frame");
    CHECK(ack_overtakes_rewind(true), "future ACK during rewind still sends DISC without consuming unsent data");
    for (int cmd=0; cmd<=1; cmd++)
        for (int control=1; control<=13; control+=4) {
            snprintf(label,sizeof(label),"invalid N(R) cmd=%d ctrl=%d retains DISC retry",cmd,control);
            CHECK(invalid_supervisory_release(cmd,control),label);
        }
    for (int cmd=0; cmd<=1; cmd++)
        for (int pf=0; pf<=1; pf++)
            CHECK(invalid_srej(cmd,pf), "negotiated s-SREJ rejects P/F=1 or unsent sequence");
    CHECK(invalid_srej(0,2), "s-SREJ response clears RNR without acknowledging earlier outstanding frames");
    CHECK(live_xid_limits(false), "live XID safely changes TX N401/k after drain, retaining RX allowance");
    CHECK(live_xid_limits(true), "live XID protects outstanding frames, then applies smaller TX limits");
    CHECK(busy_piggyback_ack(), "busy peer's I-frame acknowledgement preserves T401 enquiry");
    CHECK(duplicate_rr_guards(), "V.42 duplicate RR does not mask fresh-link gaps, polls, busy or active REJ");
    CHECK(repeated_reject(false), "V.42 renews REJ only on evidence of another pass across sequence wrap");
    CHECK(repeated_reject(true), "V.42 compatibility mode retains repeated REJ for real forward gaps");
    CHECK(legacy_link(XID_SILENT), "V.42 silent peer uses default k and N401");
    CHECK(legacy_link(XID_BAD_FIRST), "V.42 malformed reply followed by valid agreement recovers");
    CHECK(legacy_link(XID_BAD_ONLY), "V.42 malformed replies cannot trigger silent fallback");
    CHECK(legacy_link(XID_BAD_LIVE), "V.42 malformed command preserves active k and N401");
    CHECK(run_outgoing_xid(4),
          "V.42 transmits well-formed XID groups and explicit compression refusal");
    CHECK(run_outgoing_xid(3),
          "V.42 legacy XID encoding preserves private-group boundaries and refusal");
    CHECK(v42_set_xid_optional_functions_octets(NULL, 3) == -1,
          "V.42 XID length rejects a missing context");
    CHECK(run_xid_dialogue(0,3), "V.42 starts with three option octets (86Box PCTel)");
    CHECK(run_xid_dialogue(0,30), "V.42 uses three octets immediately (Ie030002)");
    CHECK(run_xid_dialogue(0,40), "V.42 retries with four after silence and resets to three on restart");
    CHECK(run_xid_dialogue(0,4), "V.42 modern XID establishes without a compatibility retry");
    CHECK(run_xid_dialogue(4,3), "V.42 forced four-octet XID bypasses automatic adaptation");
    CHECK(run_xid_dialogue(3,3), "V.42 forced three-octet XID needs no extra exchange");
    CHECK(run_xid_dialogue(0,2), "V.42 malformed option lengths cannot establish a link");
    CHECK(run_xid_dialogue(0,-3), "V.42 failed compatibility exchange reports retry exhaustion without establishment");
    CHECK(run_xid_dialogue(0,-4), "V.42 stale XID response cannot agree to an unrequested procedure or start SABME");
    for (int option = -5; option >= -8; option--)
        CHECK(run_xid_dialogue(0,option), "V.42 unrequested optional procedures exhaust negotiation without establishment");
    CHECK(run_peer_compression_request(),
          "V.42 declines a peer compression request without a V.42bis codec");
    xid_limits();
    CHECK(v44_xid_offer(), "V.44 Annex A outgoing XID user data has exact wire format");
    CHECK(v44_peer_xid(3,false,false,true), "V.44 accepts the captured CX93001 XID");
    CHECK(v44_peer_xid(1,false,false,true), "V.44 peer TX-only offer becomes local RX-only");
    CHECK(v44_peer_xid(3,true,false,true), "V.44 invalid dictionary limits reject the XID");
    CHECK(v44_peer_xid(3,false,true,true), "V.44 omitted parameters use corrected Table 10 defaults");
    CHECK(v44_peer_xid(3,false,false,false), "unsupported V.44 user data does not break plain LAPM negotiation");
    {
        int worst = 0, ms;
        bool all = true;
        for (int cut = 0; cut < 160; cut += 13) {
            all = all && run_hold_case(9600, 4800, cut, &ms);
            if (ms > worst) worst = ms;
        }
        CHECK(all, "V.92 9.10.3 hold: suspend mid-frame, noise, resume 9600->4800, no re-XID, byte-exact");
        CHECK(all && worst < 600, "V.92 9.10.3 hold: data flows again well inside T401 after resume");
        printf("      worst resume-to-data %d ms over 13 cut points\n", worst);
        CHECK(run_hold_case(4800, 28800, 40, NULL),
              "V.92 9.10.3 hold: resume at a faster rate");
    }
    CHECK(v42_set_bit_rate(NULL, 9600) == -1,
          "V.42 rejects a missing timer context");

    if (failures) {
        printf("v42_link_test: %d FAILURES\n", failures);
        return 1;
    }
    printf("v42_link_test: OK\n");
    return 0;
}
