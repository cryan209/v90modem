/*
 * sip_modem.c — PJSIP SIP user agent + G.711 media port
 *
 * Initialises pjsua as a minimal SIP UA:
 *   - Null audio device (audio handled entirely by this process)
 *   - G.711 a/µ-law (PCMA/U/8000) only; all other codecs disabled
 *   - Directly talks PCMA/U as transcoding will break V.90
 *   - Custom pjmedia_port that routes PCM samples to/from modem_engine
 *   - Detects ME_DIALING state and places the outgoing SIP call
 *   - Detects ME_HANGUP state and tears down the call
 *
 * Usage:
 *   ./sip_v90_modem [--sip-server <host>] [--username <user>]
 *                   [--password <pass>]  [--pty-link <path> | --control-link <p> --data-link <p>]
 *                   [--local-port <port>] [--rtp-port <port>] [--rtp-ptime <ms>]
 *                   [--bind-addr <ip>] [--mode v21|b103|b212|v23c|x2|x2-symm|k56|v22|v22-1200|v32|v32bis|v34|v90|v91|v92|\n"
        "          clear|clear56|v120|v120-56]
 *                   [--verbose]
 *
 * Unknown arguments are an error (usage, exit status 2).
 *
 * If --sip-server is omitted the UA starts in peer-to-peer mode and
 * waits for incoming calls on the specified local SIP port (default 5060).
 */

#include "modem_engine.h"
#include "dsvd_audio.h"
#include "line_supervisor.h"
#include "data_interface.h"
#include "v250_ctl.h"
#include "line_monitor.h"
#include "media_clock.h"
#include <fcntl.h>
#include <pthread.h>
#include <limits.h>

#include <pjsua-lib/pjsua.h>
#include <spandsp/telephony.h>
#include <spandsp/bit_operations.h>
#include <spandsp/g711.h>
#include <pjmedia-codec/passthrough.h>
#include <pjmedia-audiodev/audiodev.h>
#include <pjmedia/frame.h>

#include <pjmedia/rtp.h>
#include <pjmedia/transport.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <errno.h>
#include <signal.h>
#include <unistd.h>
#include <sys/socket.h>
#include <netdb.h>
#include <arpa/inet.h>
#include <time.h>

/* ------------------------------------------------------------------ */
/* Constants                                                           */
/* ------------------------------------------------------------------ */

#define SAMPLE_RATE     8000    /* G.711 / V.90 sample rate */
#define SAMPLES_PER_FRAME 160   /* 20 ms frame at 8000 Hz */

/* ------------------------------------------------------------------ */
/* Global state                                                        */
/* ------------------------------------------------------------------ */

static pj_pool_t       *g_pool       = NULL;
static pjsua_acc_id     g_acc_id     = PJSUA_INVALID_ID;
static pjsua_call_id    g_call_id    = PJSUA_INVALID_ID;
static volatile int     g_running    = 1;
/* --line-index (set by the line supervisor): this worker's line. */
static int              g_line_index = 0;
static int              g_answer_stagger = 0;   /* --answer-stagger, see ring_incoming() */
/* --exit-after-call (the supervisor's --recycle): leave once a call is over. */
static bool             g_exit_after_call = false;
static bool             g_had_call = false;
static pj_bool_t        g_media_connected = PJ_FALSE;
static pj_bool_t        g_passthrough_enabled = PJ_FALSE;

/* PCMU leg whose far-end codec is A-law (ME_PCMU_ALAW_BEARER=1).
 *
 * V.90 needs the digital modem's codewords to reach the analogue modem's
 * codec unchanged, and INFO0d bit 39 tells it which law that codec uses.
 * Where the gateway transcodes our PCMU to an A-law ISDN B channel, both
 * fail: an Eicon Diva V90A caller (2026-11-10) read its A-law B channel as
 * the mu-law we declared, so our Ri at mu-law 0xb1 arrived as A-law 0x98,
 * which as mu-law is 11900 rather than 3772. The card never reported Ri
 * detected (state 00c2) and repeated CPt until it retrained, on every call.
 * Its CPt also declared a mu-law codec (bit 35), echoing our declaration.
 *
 * The gateway on that path (measured on the Diva's received audio) converts
 * by decoding to linear and re-encoding, linear_to_alaw(ulaw_to_linear(u)),
 * not by Table 3/G.711: our mu-law 0xa1 arrived as A-law 0x88 where the
 * table gives 0x8b.  So the engine runs A-law and each A-law codeword goes
 * out as the mu-law codeword that THAT conversion returns to it; received
 * octets are mapped back the same way.  The engine, and its G.711 taps, see
 * A-law throughout; replay those taps as alaw. */
static pj_bool_t        g_pcmu_alaw_bearer = PJ_FALSE;
static uint8_t          g_bearer_a2u[256];   /* A-law we mean -> mu-law we send */
static uint8_t          g_bearer_u2a[256];   /* mu-law received -> A-law it was */

static void bearer_maps_init(void)
{
    static pj_bool_t done = PJ_FALSE;

    if (done)
        return;
    for (int a = 0; a < 256; a++) {
        int target = alaw_to_linear((uint8_t) a), best = -1, best_err = 0;

        for (int u = 0; u < 256; u++) {
            int lin = ulaw_to_linear((uint8_t) u);
            int err = abs(lin - target);

            if (linear_to_alaw((int16_t) lin) == a && (best < 0 || err < best_err)) {
                best = u;
                best_err = err;
            }
        }
        /* No mu-law codeword lands on it: the closest one is all we can do. */
        g_bearer_a2u[a] = (uint8_t) (best >= 0 ? best : linear_to_ulaw((int16_t) target));
    }
    for (int u = 0; u < 256; u++) {
        int target = ulaw_to_linear((uint8_t) u), best = -1, best_err = 0;

        for (int a = 0; a < 256; a++) {
            int lin = alaw_to_linear((uint8_t) a);
            int err = abs(lin - target);

            if (linear_to_ulaw((int16_t) lin) == u && (best < 0 || err < best_err)) {
                best = a;
                best_err = err;
            }
        }
        g_bearer_u2a[u] = (uint8_t) (best >= 0 ? best : linear_to_alaw((int16_t) target));
    }
    done = PJ_TRUE;
}

static void rx_g711(const uint8_t *octets, int count)
{
    static uint8_t conv[2048];

    if (g_pcmu_alaw_bearer && octets && count > 0
        && count <= (int) sizeof(conv)) {
        for (int i = 0; i < count; i++)
            conv[i] = g_bearer_u2a[octets[i]];
        octets = conv;
    }
    me_rx_g711(octets, count);
}

typedef struct modem_passthrough_port_s {
    pjmedia_port base;
    pj_pool_t *pool;
    pjmedia_port *downstream_port;
    pj_bool_t holds_downstream_ref;     /* see modem_passthrough_port_create */
    unsigned payload_samples_per_frame;
    uint8_t tx_payload[320];
    uint8_t tx_ext_buf[2048];
    uint8_t rx_ext_buf[2048];
} modem_passthrough_port_t;

static int16_t g_tx_linear[SAMPLES_PER_FRAME * 2];
/* Frames the receive path had nothing for and filled in rather than dropped.
   Reported with the RTP trace summary so loss concealment is visible next to
   the sequence gaps that caused it. */
static uint64_t g_rx_concealed_frames = 0;
static me_state_t g_last_logged_me_state = ME_IDLE;
static int g_last_logged_media_connected = 0;

static void log_modem_diag_snapshot(const char *reason);

/* Ring state for incoming calls — emulates S0 register auto-answer */
#define RING_INTERVAL_MS    6000    /* 6 seconds between rings (realistic cadence) */
#define LINE_ANSWER_STAGGER_MS 500  /* per --answer-stagger, see ring_incoming() */
#define AUTO_ANSWER_RINGS   2       /* default S0: answer after this many rings */
static pjsua_call_id   g_ringing_call = PJSUA_INVALID_ID;
/* A call that arrived mid-call under +PCW=1 (V.250 6.8.1, "hang up"): it is
 * sent 180 and rings to the DTE once the call it interrupted has gone. */
static pjsua_call_id   g_waiting_call = PJSUA_INVALID_ID;
static void ring_incoming(pjsua_call_id call_id);
static int             g_ring_count   = 0;
static pj_time_val     g_last_ring_time;

/* ------------------------------------------------------------------ */
/* Raw G.711 passthrough bridge between PJSIP and modem_engine        */
/* ------------------------------------------------------------------ */

static void clamp_linear_payload_samples(unsigned *count, unsigned max)
{
    if (*count == 0 || *count > max)
        *count = max;
}

/* Deferred transmit (loop timing only).  The bridge pass that produces a
 * frame also runs the receiver for the same tick, and it took 2-24 ms here
 * depending on the phase; sending at the end of it made every packet leave
 * that much after its tick.  When the work fell away at the start of V.90
 * TRN1d our packets arrived ~15 ms earlier than before, and the Cisco
 * (TopRouter, fixed 40 ms playout) deleted a sample 0.31 s into TRN1d: the
 * Diva lost Sd's frame alignment (V.90 8.4.4) and never took Jd.  So frames
 * leave at fixed instants on the media clock's own schedule, never when the
 * work that made them happens to end.
 *
 * Those instants are kept by a sender thread of their own, not by the
 * bridge thread.  When the bridge thread sent, a pass that ran long held up
 * the send as well: at V.90 B1 the T/3 template search takes 20-38 ms of
 * receive work inside one pass, and on the RasFinder (2026-12-20,
 * rf-20261220j-v70-p3-6311) a 38.4 ms pass left a 38.7 ms hole in our RTP.
 * The MP-114 concealed it, and the analogue modem -- whose transmitter is
 * timed from the downstream it receives -- put a timing step into the
 * upstream 1.0 s later; the call retrained and fell back.  Each frame is
 * now due ME_TX_LEAD_FRAMES (default 2) ticks after the tick that made it,
 * so a pass may run that many frame periods long before a packet leaves
 * late.  The extra 20 ms over the old one-tick deferral is a constant
 * latency from the first packet, which round-trip measurements absorb; what
 * a gateway cannot absorb is send instants that move (above). */
#define TX_QUEUE_LEN 8
typedef struct {
    pjmedia_port *dst;                 /* stream the frame goes to */
    int64_t due_ns;                    /* CLOCK_MONOTONIC send instant */
    uint8_t buf[2048];                 /* pjmedia_frame_ext */
} tx_queued_t;
static pthread_mutex_t g_tx_defer_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_tx_defer_cond = PTHREAD_COND_INITIALIZER;
static tx_queued_t g_tx_queue[TX_QUEUE_LEN];
static int g_tx_q_head, g_tx_q_count;
/* Set from the moment a call's stream starts to come down until the next
 * stream exists: no frame is held back for a stream that is going away, so
 * none goes out after the BYE.  The memory side of the same teardown is the
 * wrapper's reference on the stream (modem_passthrough_port_create). */
static int g_tx_defer_blocked;
static int64_t g_tx_due_ns;            /* due instant for the frame this tick makes */
static volatile int g_tx_sender_run;
static pthread_t g_tx_sender_thread;
static int tx_defer_enabled(void);
static int64_t mclock_now_ns(void);

/* Caller holds g_tx_defer_lock.  Sending under the lock is what lets
 * tx_defer_forget() promise the stream is no longer referenced. */
static void tx_queue_send_head_locked(void)
{
    tx_queued_t *q = &g_tx_queue[g_tx_q_head];

    if (q->dst)
        pjmedia_port_put_frame(q->dst, (pjmedia_frame *) q->buf);
    g_tx_q_head = (g_tx_q_head + 1) % TX_QUEUE_LEN;
    g_tx_q_count--;
}

static void tx_defer_push(pjmedia_port *dst, const uint8_t *frame_buf, size_t len)
{
    tx_queued_t *q;

    pthread_mutex_lock(&g_tx_defer_lock);
    if (g_tx_defer_blocked) {
        pthread_mutex_unlock(&g_tx_defer_lock);
        return;
    }
    /* Never stall the bridge: if the sender has fallen this far behind,
       the oldest frame is overdue anyway. */
    if (g_tx_q_count == TX_QUEUE_LEN)
        tx_queue_send_head_locked();
    q = &g_tx_queue[(g_tx_q_head + g_tx_q_count) % TX_QUEUE_LEN];
    q->dst = dst;
    q->due_ns = g_tx_due_ns;
    memcpy(q->buf, frame_buf, len < sizeof(q->buf) ? len : sizeof(q->buf));
    g_tx_q_count++;
    pthread_cond_signal(&g_tx_defer_cond);
    pthread_mutex_unlock(&g_tx_defer_lock);
}

static void *tx_sender_main(void *arg)
{
    pj_thread_desc desc;
    pj_thread_t *self = NULL;
    int64_t late_logged_ns = 0;

    (void) arg;
    pj_bzero(desc, sizeof(desc));
    pj_thread_register("txsend", desc, &self);
    if (self)
        pj_thread_set_prio(self, pj_thread_get_prio_max(self));
    pthread_mutex_lock(&g_tx_defer_lock);
    while (g_tx_sender_run) {
        int64_t now, due;

        if (g_tx_q_count == 0) {
            pthread_cond_wait(&g_tx_defer_cond, &g_tx_defer_lock);
            continue;
        }
        due = g_tx_queue[g_tx_q_head].due_ns;
        now = mclock_now_ns();
        if (now < due) {
            int64_t wait = due - now;
            struct timespec req = { (time_t) (wait / 1000000000LL), (long) (wait % 1000000000LL) };

            /* Not a timed cond wait: CLOCK_MONOTONIC condvars are not
               portable to the Mac build, and a frame queued meanwhile is
               due later than this one. */
            pthread_mutex_unlock(&g_tx_defer_lock);
            nanosleep(&req, NULL);
            pthread_mutex_lock(&g_tx_defer_lock);
            continue;
        }
        if (now - due > 5000000LL && now - late_logged_ns > 1000000000LL) {
            late_logged_ns = now;
            PJ_LOG(3, ("sip_modem", "TX send late: %.1f ms after its due instant (%d queued)",
                       (now - due) / 1e6, g_tx_q_count));
        }
        tx_queue_send_head_locked();
    }
    pthread_mutex_unlock(&g_tx_defer_lock);
    return NULL;
}

static void tx_sender_start(void)
{
    if (g_tx_sender_run)
        return;
    g_tx_sender_run = 1;
    if (pthread_create(&g_tx_sender_thread, NULL, tx_sender_main, NULL) != 0) {
        g_tx_sender_run = 0;
        PJ_LOG(1, ("sip_modem", "TX: cannot start the sender thread"));
    }
}

static void tx_sender_stop(void)
{
    if (!g_tx_sender_run)
        return;
    pthread_mutex_lock(&g_tx_defer_lock);
    g_tx_sender_run = 0;
    g_tx_q_count = 0;
    pthread_cond_signal(&g_tx_defer_cond);
    pthread_mutex_unlock(&g_tx_defer_lock);
    pthread_join(g_tx_sender_thread, NULL);
}

static void tx_defer_block(int on)
{
    pthread_mutex_lock(&g_tx_defer_lock);
    g_tx_defer_blocked = on;
    if (on)
        g_tx_q_count = 0;
    pthread_mutex_unlock(&g_tx_defer_lock);
}

static void tx_defer_forget(pjmedia_port *dst)
{
    pthread_mutex_lock(&g_tx_defer_lock);
    for (int i = 0; i < g_tx_q_count; i++) {
        tx_queued_t *q = &g_tx_queue[(g_tx_q_head + i) % TX_QUEUE_LEN];

        if (!dst || q->dst == dst)
            q->dst = NULL;
    }
    pthread_mutex_unlock(&g_tx_defer_lock);
}

static pj_status_t modem_passthrough_put_frame(pjmedia_port *this_port,
                                               pjmedia_frame *frame)
{
    modem_passthrough_port_t *port = (modem_passthrough_port_t *) this_port;
    pjmedia_frame_ext *tx_ext;
    pjmedia_frame audio_frame;
    unsigned count;

    PJ_UNUSED_ARG(frame);

    if (!port || !port->downstream_port)
        return PJ_EINVAL;

    count = port->payload_samples_per_frame;
    clamp_linear_payload_samples(&count, (unsigned) PJ_ARRAY_SIZE(g_tx_linear));

    if (!g_passthrough_enabled) {
        me_tx_audio(g_tx_linear, (int) count);
        audio_frame.type = PJMEDIA_FRAME_TYPE_AUDIO;
        audio_frame.buf = g_tx_linear;
        audio_frame.size = count * sizeof(int16_t);
        audio_frame.timestamp.u64 = 0;
        audio_frame.bit_info = 0;
        return pjmedia_port_put_frame(port->downstream_port, &audio_frame);
    }

    if (me_tx_g711(port->tx_payload, (int)count) != (int)count)
        return PJ_EBUG;
    if (g_pcmu_alaw_bearer)
        for (unsigned k = 0; k < count; k++)
            port->tx_payload[k] = g_bearer_a2u[port->tx_payload[k]];

    memset(port->tx_ext_buf, 0, sizeof(port->tx_ext_buf));
    tx_ext = (pjmedia_frame_ext *) port->tx_ext_buf;
    tx_ext->base.type = PJMEDIA_FRAME_TYPE_EXTENDED;
    pjmedia_frame_ext_append_subframe(tx_ext,
                                      port->tx_payload,
                                      port->payload_samples_per_frame * 8U,
                                      (pj_uint16_t) port->payload_samples_per_frame);

    if (tx_defer_enabled()) {
        tx_defer_push(port->downstream_port, port->tx_ext_buf, sizeof(port->tx_ext_buf));
        return PJ_SUCCESS;
    }
    return pjmedia_port_put_frame(port->downstream_port, (pjmedia_frame *) tx_ext);
}

static pj_status_t modem_passthrough_get_frame(pjmedia_port *this_port,
                                               pjmedia_frame *frame)
{
    modem_passthrough_port_t *port = (modem_passthrough_port_t *) this_port;
    pj_status_t st;
    pjmedia_frame_ext *rx_ext;
    unsigned i;
    pj_bool_t fed = PJ_FALSE;

    if (!port || !frame || !port->downstream_port)
        return PJ_EINVAL;

    if (!g_passthrough_enabled) {
        pjmedia_frame audio_in;
        unsigned byte_count;
        unsigned sample_count;
        static int16_t adj_buf[PJ_ARRAY_SIZE(g_tx_linear) + 1];

        pj_bzero(&audio_in, sizeof(audio_in));
        audio_in.type = PJMEDIA_FRAME_TYPE_AUDIO;
        audio_in.buf = g_tx_linear;
        audio_in.size = sizeof(g_tx_linear);

        st = pjmedia_port_get_frame(port->downstream_port, &audio_in);
        if (st == PJ_SUCCESS && audio_in.type == PJMEDIA_FRAME_TYPE_AUDIO
            && audio_in.buf && audio_in.size >= sizeof(int16_t)) {
            /* Same gate as the G.711 paths below -- see
               me_rx_g711_slip_permitted() in modem_engine.h for why a
               spliced sample costs the whole connection. */
            int adj = me_rx_g711_slip_permitted() ? me_cr_get_adjustment() : 0;

            byte_count = (unsigned) audio_in.size;
            if (byte_count > sizeof(g_tx_linear))
                byte_count = sizeof(g_tx_linear);
            sample_count = byte_count / sizeof(int16_t);
            if (sample_count > 0) {
                const int16_t *samples = (const int16_t *) audio_in.buf;

                /* Clock recovery slips are off by default: the receivers
                   downstream track the remote oscillator with their own
                   fractional timing loops, and a spliced sample is a step
                   they cannot absorb.  Measured, one of them ends the call's
                   useful life -- me_rx_g711_slip_permitted(). */
                if (adj > 0 && sample_count < PJ_ARRAY_SIZE(adj_buf)) {
                    memcpy(adj_buf, samples, sample_count * sizeof(int16_t));
                    adj_buf[sample_count] = samples[sample_count - 1];
                    me_rx_audio(adj_buf, (int) sample_count + 1);
                } else if (adj < 0 && sample_count > 1) {
                    me_rx_audio(samples, (int) sample_count - 1);
                } else {
                    me_rx_audio(samples, (int) sample_count);
                }
            }
        }

        frame->type = PJMEDIA_FRAME_TYPE_NONE;
        frame->size = 0;
        return PJ_SUCCESS;
    }

    rx_ext = (pjmedia_frame_ext *) port->rx_ext_buf;
    pj_bzero(rx_ext, sizeof(pjmedia_frame_ext));

    st = pjmedia_port_get_frame(port->downstream_port, (pjmedia_frame *) rx_ext);
    if (st == PJ_SUCCESS && rx_ext->base.type == PJMEDIA_FRAME_TYPE_EXTENDED) {
        /* Off by default — see me_rx_g711_slip_permitted(). */
        int adj = me_rx_g711_slip_permitted() ? me_cr_get_adjustment() : 0;
        static uint8_t adj_g711_buf[PJ_ARRAY_SIZE(g_tx_linear) + 1];

        for (i = 0; i < rx_ext->subframe_cnt; i++) {
            pjmedia_frame_ext_subframe *sf = pjmedia_frame_ext_get_subframe(rx_ext, i);
            unsigned sf_bytes;
            if (!sf)
                continue;
            sf_bytes = ((unsigned) sf->bitlen + 7U) >> 3;
            if (sf_bytes == 0 || sf_bytes > PJ_ARRAY_SIZE(g_tx_linear))
                continue;
            fed = PJ_TRUE;

            /* Apply at most one slip per pulled frame, on the first
               subframe (there is normally exactly one). */
            if (i == 0 && adj > 0 && sf_bytes < PJ_ARRAY_SIZE(adj_g711_buf)) {
                memcpy(adj_g711_buf, sf->data, sf_bytes);
                adj_g711_buf[sf_bytes] = ((const uint8_t *) sf->data)[sf_bytes - 1];
                rx_g711(adj_g711_buf, (int) sf_bytes + 1);
            } else if (i == 0 && adj < 0 && sf_bytes > 1) {
                rx_g711((const uint8_t *)sf->data, (int) sf_bytes - 1);
            } else {
                rx_g711((const uint8_t *)sf->data, (int)sf_bytes);
            }
        }
    } else if (st == PJ_SUCCESS && rx_ext->base.type == PJMEDIA_FRAME_TYPE_AUDIO
               && rx_ext->base.buf && rx_ext->base.size > 0) {
        int adj = me_rx_g711_slip_permitted() ? me_cr_get_adjustment() : 0;
        static uint8_t adj_g711_buf[PJ_ARRAY_SIZE(g_tx_linear) + 1];
        unsigned sz = (unsigned) rx_ext->base.size;

        if (sz > PJ_ARRAY_SIZE(g_tx_linear))
            sz = PJ_ARRAY_SIZE(g_tx_linear);
        fed = PJ_TRUE;

        if (adj > 0 && sz < PJ_ARRAY_SIZE(adj_g711_buf) && sz > 0) {
            memcpy(adj_g711_buf, rx_ext->base.buf, sz);
            adj_g711_buf[sz] = ((const uint8_t *) rx_ext->base.buf)[sz - 1];
            rx_g711(adj_g711_buf, (int) sz + 1);
        } else if (adj < 0 && sz > 1) {
            rx_g711((const uint8_t *)rx_ext->base.buf, (int) sz - 1);
        } else {
            rx_g711((const uint8_t *)rx_ext->base.buf, (int)sz);
        }
    }

    /* Nothing arrived for this frame -- a lost packet, or a jitter-buffer
       underrun (the buffer is deliberately near-zero, see media_cfg.jb_*).
       Feed a frame of fill rather than nothing, so the codeword stream the
       receiver consumes keeps its length.
       
       Feeding nothing DELETES those samples from the stream, and a deletion
       is a permanent timing offset, not a gap: 160 samples is a whole number
       of symbols only at some rates (64 at 3200 baud, 60 at 3000, 48 at
       2400), and at 2743 or 3429 baud it is a fractional-symbol step of
       exactly the kind measured to end a connection -- see
       me_rx_g711_slip_permitted() in modem_engine.h.  Replayed over a clean
       recorded call, losing one packet the way we do today costs 1% of the
       call and concealing it costs nothing (99% vs 100% clean;
       tools/inject_sample_slips.py --lose/--conceal).

       A lost packet only reaches here, in its own slot, because the vendored
       pjmedia jbuf.c keeps short sequence gaps when the buffer is empty
       (stock pjmedia dropped them -- a 160-sample deletion per loss at
       ME_JB_MS=40); jbuf_gap_test guards that. */
    if (!fed) {
        static uint8_t fill_buf[PJ_ARRAY_SIZE(g_tx_linear)];
        unsigned n = port->payload_samples_per_frame;
        /* Fill is a wire octet: rx_g711() maps a mu-law leg's 0xFF to A-law
           when the bearer behind it is A-law. */
        uint8_t fill = (me_get_law() == ME_LAW_ALAW && !g_pcmu_alaw_bearer)
                       ? 0xD5 : 0xFF;

        if (n > 0 && n <= PJ_ARRAY_SIZE(fill_buf)) {
            memset(fill_buf, fill, n);
            rx_g711(fill_buf, (int) n);
            g_rx_concealed_frames++;
        }
    }

    frame->type = PJMEDIA_FRAME_TYPE_NONE;
    frame->size = 0;
    return PJ_SUCCESS;
}

static pj_status_t modem_passthrough_on_destroy(pjmedia_port *this_port)
{
    modem_passthrough_port_t *port = (modem_passthrough_port_t *) this_port;
    if (port)
        tx_defer_forget(port->downstream_port);
    /* Only now, with no deferred frame left pointing at it, may the stream
     * go (see modem_passthrough_port_create). */
    if (port && port->holds_downstream_ref)
        pjmedia_port_dec_ref(port->downstream_port);
    if (port && port->pool)
        pj_pool_release(port->pool);
    return PJ_SUCCESS;
}

static pj_status_t modem_passthrough_port_create(const pjmedia_port *source_port,
                                                 unsigned payload_samples_per_frame,
                                                 pjmedia_port **p_port)
{
    pjmedia_endpt *endpt = pjsua_get_pjmedia_endpt();
    pj_pool_t *pool;
    modem_passthrough_port_t *port;

    if (!source_port || !p_port || !endpt)
        return PJ_EINVAL;
    if (payload_samples_per_frame == 0 || payload_samples_per_frame > 320)
        return PJ_EINVAL;

    pool = pjmedia_endpt_create_pool(endpt, "modem-pass-port", 1024, 1024);
    if (!pool)
        return PJ_ENOMEM;

    port = PJ_POOL_ZALLOC_T(pool, modem_passthrough_port_t);
    port->pool = pool;
    port->downstream_port = (pjmedia_port *) source_port;
    /* Keep the stream alive for as long as this wrapper.  The bridge holds a
     * reference on the wrapper and drops it only when the media clock thread
     * runs the queued removal (conference.c handle_op_queue), so our
     * on_destroy -- and its tx_defer_forget -- comes a tick after
     * pjsua_aud_stop_stream has already destroyed the stream.  Without this
     * reference the deferred send put the held frame into the freed stream
     * (SIGSEGV in pjmedia_port_put_frame, issue #3). */
    if (source_port->grp_lock
        && pjmedia_port_add_ref((pjmedia_port *) source_port) == PJ_SUCCESS)
        port->holds_downstream_ref = PJ_TRUE;
    port->payload_samples_per_frame = payload_samples_per_frame;
    port->base.info = source_port->info;
    port->base.put_frame = &modem_passthrough_put_frame;
    port->base.get_frame = &modem_passthrough_get_frame;
    port->base.on_destroy = &modem_passthrough_on_destroy;
    *p_port = &port->base;
    return PJ_SUCCESS;
}

/* ------------------------------------------------------------------ */
/* Loop-timed media clock (media_clock.h)                              */
/*                                                                      */
/* pjsua's null sound device ticks the conference bridge off this      */
/* host's oscillator, so our transmit stream ran at OUR 8000 Hz and    */
/* the far gateway's playout buffer absorbed the difference with       */
/* 10 ms insertions -- each one a step in the upstream the far modem   */
/* had to retrain over.  With loop timing we drive the bridge          */
/* ourselves, one frame per tick, at the rate the far end's RTP        */
/* arrives (V.90 5.2: the PCM stream is timed from the network).       */
/* ME_TX_LOOP_TIMING=0 restores the null sound device.                 */
/* ------------------------------------------------------------------ */

static int g_loop_timing = 1;
static media_clock_t g_mclock;
static pthread_mutex_t g_mclock_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_t g_mclock_thread;
static volatile int g_mclock_run;
static pjmedia_port *g_mclock_conf;
static int g_tx_defer = 1;   /* ME_TX_DEFER=0 sends at the end of the bridge pass */
static int g_tx_lead_frames = 2; /* ME_TX_LEAD_FRAMES: ticks from making a frame to sending it */

static int tx_defer_enabled(void)
{
    return g_loop_timing && g_mclock_run && g_tx_defer && g_tx_sender_run;
}
static int64_t g_mclock_last_log_ns;

static int64_t mclock_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t) ts.tv_sec * 1000000000LL + (int64_t) ts.tv_nsec;
}

/* The far end's clock, remembered per caller.  The loop needs ~80 s to
   acquire from 0 ppm, and V.90 Phase 3 runs inside that: on the Eicon rig we
   sent at +86 ppm against the Cisco's +60 through TRN1d/Jd (the integrator's
   overshoot), and the Diva's received PCM lost a sample every ~3.7 s there
   (48375 -> 48372).  A gateway's offset is stable from call to call (+62.3
   +/- 0.4 ppm over 25 calls), so start each call where the last call from
   the same number converged (V.90 5.2: the PCM is network-timed from its
   first sample).  An unknown caller starts at 0 ppm as before. */
static void caller_from_remote(const pj_str_t *remote, char *number, size_t nlen,
                               char *name, size_t namelen);
#define MCLOCK_SEEDS 64
#define MCLOCK_SEED_MIN_WINDOWS 90  /* ~1 s windows: past acquisition */
static char g_mclock_caller[64];

/* `--recycle` runs each call in a fresh process, so the seeds live in a
   file: ME_TX_CLOCK_SEED_FILE, default $TMPDIR/sip_v90_modem-tx-clock.tsv,
   one "caller<TAB>ppm" line each.  Lines race harmlessly: the worst case is
   a seed one call older. */
static void mclock_seed_path(char *path, size_t len)
{
    const char *f = getenv("ME_TX_CLOCK_SEED_FILE");
    const char *dir = getenv("TMPDIR");

    if (f && *f)
        snprintf(path, len, "%s", f);
    else
        snprintf(path, len, "%s/sip_v90_modem-tx-clock.tsv", dir && *dir ? dir : "/tmp");
}

static int mclock_seed_load(const char *caller, double *ppm)
{
    char path[512], line[160], who[64];
    double v;
    int found = 0;
    FILE *f;

    if (!caller || !*caller)
        return 0;
    mclock_seed_path(path, sizeof(path));
    if (!(f = fopen(path, "r")))
        return 0;
    while (fgets(line, sizeof(line), f))
        if (sscanf(line, "%63[^\t]\t%lf", who, &v) == 2 && !strcmp(who, caller)) {
            *ppm = v;
            found = 1;
        }
    fclose(f);
    return found;
}

static void mclock_seed_store(const char *caller, double ppm)
{
    char path[512], tmp[540], line[160], who[MCLOCK_SEEDS][64];
    double val[MCLOCK_SEEDS], v;
    int n = 0, i;
    FILE *f;

    if (!caller || !*caller)
        return;
    mclock_seed_path(path, sizeof(path));
    if ((f = fopen(path, "r"))) {
        while (n < MCLOCK_SEEDS - 1 && fgets(line, sizeof(line), f))
            if (sscanf(line, "%63[^\t]\t%lf", who[n], &v) == 2 && strcmp(who[n], caller))
                val[n++] = v;
        fclose(f);
    }
    snprintf(who[n], sizeof(who[n]), "%s", caller);
    val[n++] = ppm;
    snprintf(tmp, sizeof(tmp), "%s.%d", path, (int) getpid());
    if (!(f = fopen(tmp, "w")))
        return;
    for (i = 0; i < n; i++)
        fprintf(f, "%s\t%.3f\n", who[i], val[i]);
    if (fclose(f) == 0)
        rename(tmp, path);
    else
        remove(tmp);
}

/* A new call from `caller` (may be empty): reset, then seed from this
   caller's last converged clock. */
static void mclock_reset(const char *caller)
{
    double seed = 0.0;
    int have = 0;

    if (!g_loop_timing)
        return;
    have = mclock_seed_load(caller, &seed);
    pthread_mutex_lock(&g_mclock_lock);
    media_clock_reset(&g_mclock);
    snprintf(g_mclock_caller, sizeof(g_mclock_caller), "%s", caller ? caller : "");
    if (have)
        media_clock_seed(&g_mclock, seed);
    pthread_mutex_unlock(&g_mclock_lock);
    if (have)
        PJ_LOG(3, ("sip_modem", "TX loop timing: seeded %+.2f ppm from caller %s's last call",
                   seed, caller));
}

static void mclock_rx(uint32_t rtp_ts, int64_t now_ns)
{
    if (!g_loop_timing)
        return;
    pthread_mutex_lock(&g_mclock_lock);
    media_clock_rx(&g_mclock, rtp_ts, now_ns);
    pthread_mutex_unlock(&g_mclock_lock);
}

static void *mclock_main(void *arg)
{
    pj_thread_desc desc;
    pj_thread_t *self = NULL;
    unsigned fsz = PJMEDIA_PIA_AVG_FSZ(&g_mclock_conf->info);
    unsigned spf = PJMEDIA_PIA_SPF(&g_mclock_conf->info);
    void *buf = calloc(1, fsz ? fsz : 320);
    void *silence = calloc(1, fsz ? fsz : 320);
    double next;

    (void) arg;
    pj_bzero(desc, sizeof(desc));
    pj_thread_register("mclock", desc, &self);
    if (self)
        pj_thread_set_prio(self, pj_thread_get_prio_max(self));
    next = (double) mclock_now_ns();
    while (g_mclock_run) {
        int64_t now = mclock_now_ns();
        double period;
        pjmedia_frame f;

        if ((double) now < next) {
            int64_t wait = (int64_t) (next - (double) now);
            struct timespec req = { (time_t) (wait / 1000000000LL), (long) (wait % 1000000000LL) };
            nanosleep(&req, NULL);
            continue;
        }
        /* Behind by more than a second (suspended, debugger): resync rather
           than burst.  Shorter stalls catch up tick by tick, as
           pjmedia_clock does, so no frame is skipped. */
        if ((double) now - next > 1e9)
            next = (double) now;

        pthread_mutex_lock(&g_mclock_lock);
        media_clock_tick(&g_mclock, now);
        period = media_clock_period_ns(&g_mclock);
        int store = 0;
        double store_ppm = 0.0;
        char store_caller[64];
        if (now - g_mclock_last_log_ns >= 30000000000LL && g_mclock.windows > 0) {
            g_mclock_last_log_ns = now;
            PJ_LOG(4, ("sip_modem", "TX loop timing: %+.2f ppm (fill error %+.1f samples)",
                       media_clock_ppm(&g_mclock), g_mclock.last_err));
            if (g_mclock.windows >= MCLOCK_SEED_MIN_WINDOWS && g_mclock_caller[0]) {
                store = 1;
                store_ppm = media_clock_freq_ppm(&g_mclock);
                snprintf(store_caller, sizeof(store_caller), "%s", g_mclock_caller);
            }
        }
        pthread_mutex_unlock(&g_mclock_lock);
        if (store)
            mclock_seed_store(store_caller, store_ppm);

        /* The frame this tick makes is due g_tx_lead_frames periods after
           the tick's scheduled instant, on the sender thread (see
           g_tx_defer_lock).  Scheduled, not actual: a late tick does not
           move the send. */
        g_tx_due_ns = (int64_t) (next + g_tx_lead_frames * period);

        /* What pjmedia_master_port's clock_callback does with a null port:
           silence into port 0, then pull port 0 -- which runs the bridge,
           receiving and transmitting every connected call. */
        pj_bzero(&f, sizeof(f));
        f.type = PJMEDIA_FRAME_TYPE_AUDIO;
        f.buf = silence;
        f.size = fsz;
        f.timestamp.u64 = (pj_uint64_t) g_mclock.ticks * spf;
        pjmedia_port_put_frame(g_mclock_conf, &f);
        pj_bzero(&f, sizeof(f));
        f.buf = buf;
        f.size = fsz;
        f.timestamp.u64 = (pj_uint64_t) g_mclock.ticks * spf;
        {
            /* A tick that starts late or a bridge pass that runs long delays
               the RTP send; a gateway with fixed playout (TopRouter, 40 ms)
               conceals any gap past its buffer, inside the far modem's
               training.  Report both so a stall can be placed. */
            int64_t t_bridge = mclock_now_ns();
            int64_t late_ns = now - (int64_t) next;
            int64_t bridge_ns;

            pjmedia_port_get_frame(g_mclock_conf, &f);
            bridge_ns = mclock_now_ns() - t_bridge;
            if (late_ns + bridge_ns > 25000000LL)
                PJ_LOG(3, ("sip_modem", "TX tick stall: started %.1f ms late, bridge pass %.1f ms",
                           late_ns / 1e6, bridge_ns / 1e6));
        }

        next += period;
    }
    free(buf);
    free(silence);
    return NULL;
}

/* Replaces pjsua_set_null_snd_dev(); returns its status. */
static pj_status_t mclock_install(void)
{
    /* 0 transmits on the host clock (null sound device); default 1 paces sends to the received RTP clock */
    const char *v = getenv("ME_TX_LOOP_TIMING");

    if (v && *v)
        g_loop_timing = atoi(v) != 0;
    /* 0 sends each frame at the end of the bridge pass that made it; default 1 sends it from the TX sender thread at a fixed media-clock instant */
    v = getenv("ME_TX_DEFER");
    if (v && *v)
        g_tx_defer = atoi(v) != 0;
    /* ticks from the tick that makes a frame to its send instant (1-6, default 2); a bridge pass may run that many 20 ms periods before a packet leaves late */
    v = getenv("ME_TX_LEAD_FRAMES");
    if (v && *v) {
        int n = atoi(v);
        g_tx_lead_frames = n < 1 ? 1 : n > TX_QUEUE_LEN - 2 ? TX_QUEUE_LEN - 2 : n;
    }
    if (!g_loop_timing) {
        PJ_LOG(3, ("sip_modem", "TX timing: host clock (null sound device)"));
        return pjsua_set_null_snd_dev();
    }
    g_mclock_conf = pjsua_set_no_snd_dev();
    if (!g_mclock_conf)
        return PJ_ENOTFOUND;
    media_clock_init(&g_mclock, (int) PJMEDIA_PIA_SRATE(&g_mclock_conf->info),
                     (int) PJMEDIA_PIA_SPF(&g_mclock_conf->info));
    PJ_LOG(3, ("sip_modem", "TX timing: loop-timed to the received RTP clock"));
    return PJ_SUCCESS;
}

static void mclock_start(void)
{
    if (!g_loop_timing || g_mclock_run)
        return;
    if (g_tx_defer) {
        tx_sender_start();
        PJ_LOG(3, ("sip_modem", "TX: frames leave %d ticks after the tick that makes them",
                   g_tx_lead_frames));
    }
    g_mclock_run = 1;
    if (pthread_create(&g_mclock_thread, NULL, mclock_main, NULL) != 0) {
        g_mclock_run = 0;
        PJ_LOG(1, ("sip_modem", "TX loop timing: cannot start the media clock thread"));
    }
}

/* Before pjsua_destroy(): the thread drives the conference bridge. */
static void mclock_stop(void)
{
    if (!g_mclock_run)
        return;
    g_mclock_run = 0;
    pthread_join(g_mclock_thread, NULL);
    tx_sender_stop();
}

/* ------------------------------------------------------------------ */
/* RTP timing tap — feeds clock_recovery.c's DPLL                     */
/*                                                                      */
/* modem_passthrough_get_frame() pulls audio through PJSIP's own       */
/* jitter buffer, which we've deliberately shrunk to near-zero         */
/* (see media_cfg.jb_* below) because adaptive jitter buffering        */
/* disrupts V.34/V.90 phase continuity. But two independent 8 kHz      */
/* clocks (ours and the far modem's) will always drift apart, and      */
/* nothing was compensating for that drift. This transport wraps the   */
/* real UDP transport purely to observe each inbound RTP packet's      */
/* timestamp against our wall clock, feeding modem_engine's DPLL       */
/* (me_cr_update). It never modifies the packet stream.                */
/* ------------------------------------------------------------------ */

typedef struct rtp_trace_state_s {
    FILE *file;
    pj_bool_t initialized;
    uint16_t last_seq;
    uint32_t last_ts;
    int64_t last_ns;
    uint64_t packets;
    uint64_t sequence_gaps;
    uint64_t timestamp_discontinuities;
} rtp_trace_state_t;

typedef struct rtp_tap_transport_s {
    pjmedia_transport base;
    pj_pool_t *pool;
    pjmedia_transport *slave_tp;

    void *stream_user_data;
    void (*stream_rtp_cb)(void *user_data, void *pkt, pj_ssize_t size);
    void (*stream_rtp_cb2)(pjmedia_tp_cb_param *param);
    void (*stream_rtcp_cb)(void *user_data, void *pkt, pj_ssize_t size);
    rtp_trace_state_t rx_trace;
    rtp_trace_state_t tx_trace;
} rtp_tap_transport_t;

static int64_t rtp_tap_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t) ts.tv_sec * 1000000000LL + (int64_t) ts.tv_nsec;
}

static void rtp_trace_open(rtp_trace_state_t *trace, const char *name)
{
    const char *dir = getenv("VPCM_G711_TAP_DIR");
    char path[1024];

    if (!trace || !dir || !*dir)
        return;
    if (snprintf(path, sizeof(path), "%s/%s", dir, name) >= (int)sizeof(path)) {
        PJ_LOG(2, ("sip_modem", "RTP trace path is too long; %s disabled", name));
        return;
    }
    trace->file = fopen(path, "w");
    if (!trace->file) {
        PJ_LOG(2, ("sip_modem", "Cannot open RTP trace %s: %s", path, strerror(errno)));
        return;
    }
    setvbuf(trace->file, NULL, _IOFBF, 64 * 1024);
    fprintf(trace->file,
            "monotonic_ns,seq,timestamp,marker,payload_type,packet_bytes,ssrc,seq_delta,ts_delta,wall_delta_ns\n");
}

static void rtp_trace_packet(rtp_trace_state_t *trace, const void *pkt,
                             pj_size_t size, int64_t now_ns)
{
    const pjmedia_rtp_hdr *hdr;
    uint16_t seq;
    uint32_t ts;
    int seq_delta = 0;
    int32_t ts_delta = 0;
    int64_t wall_delta = 0;

    if (!trace || size < sizeof(pjmedia_rtp_hdr))
        return;
    hdr = (const pjmedia_rtp_hdr *) pkt;
    seq = pj_ntohs(hdr->seq);
    ts = pj_ntohl(hdr->ts);
    if (trace->initialized) {
        seq_delta = (int)(uint16_t)(seq - trace->last_seq);
        ts_delta = (int32_t)(ts - trace->last_ts);
        wall_delta = now_ns - trace->last_ns;
        if (seq_delta != 1)
            trace->sequence_gaps++;
        /* G.711 is normally one 160-sample packet. A marker may legitimately
           restart a talkspurt/timestamp run, so only count an unexpected RTP
           timestamp step when sequence continuity says this is the next packet. */
        if (seq_delta == 1 && !hdr->m && ts_delta != 160)
            trace->timestamp_discontinuities++;
    }
    if (trace->file) {
        fprintf(trace->file, "%lld,%u,%u,%u,%u,%lu,%u,%d,%d,%lld\n",
                (long long)now_ns, (unsigned)seq, (unsigned)ts,
                (unsigned)hdr->m, (unsigned)hdr->pt, (unsigned long)size,
                (unsigned)pj_ntohl(hdr->ssrc), seq_delta, (int)ts_delta,
                (long long)wall_delta);
    }
    trace->initialized = PJ_TRUE;
    trace->last_seq = seq;
    trace->last_ts = ts;
    trace->last_ns = now_ns;
    trace->packets++;
}

static void rtp_tap_observe(rtp_tap_transport_t *tap, const void *pkt,
                            pj_ssize_t size)
{
    const pjmedia_rtp_hdr *hdr;
    int64_t now_ns;

    if (!tap || size < (pj_ssize_t) sizeof(pjmedia_rtp_hdr))
        return;
    hdr = (const pjmedia_rtp_hdr *) pkt;
    now_ns = rtp_tap_now_ns();
    rtp_trace_packet(&tap->rx_trace, pkt, (pj_size_t)size, now_ns);
    me_cr_update(pj_ntohl(hdr->ts), now_ns);
    mclock_rx(pj_ntohl(hdr->ts), now_ns);
}

static void rtp_tap_rtp_cb2(pjmedia_tp_cb_param *param)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) param->user_data;

    rtp_tap_observe(tap, param->pkt, param->size);

    if (tap->stream_rtp_cb2) {
        pjmedia_tp_cb_param cbparam;
        pj_memcpy(&cbparam, param, sizeof(cbparam));
        cbparam.user_data = tap->stream_user_data;
        tap->stream_rtp_cb2(&cbparam);
    } else if (tap->stream_rtp_cb) {
        tap->stream_rtp_cb(tap->stream_user_data, param->pkt, param->size);
    }
}

static void rtp_tap_rtcp_cb(void *user_data, void *pkt, pj_ssize_t size)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) user_data;
    if (tap->stream_rtcp_cb)
        tap->stream_rtcp_cb(tap->stream_user_data, pkt, size);
}

static pj_status_t rtp_tap_get_info(pjmedia_transport *tp,
                                    pjmedia_transport_info *info)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    return pjmedia_transport_get_info(tap->slave_tp, info);
}

static pj_status_t rtp_tap_attach2(pjmedia_transport *tp,
                                   pjmedia_transport_attach_param *att_param)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    pj_status_t status;

    tap->stream_user_data = att_param->user_data;
    tap->stream_rtp_cb2 = att_param->rtp_cb2;
    tap->stream_rtp_cb = att_param->rtp_cb;
    tap->stream_rtcp_cb = att_param->rtcp_cb;

    att_param->rtp_cb2 = &rtp_tap_rtp_cb2;
    att_param->rtp_cb = NULL;
    att_param->rtcp_cb = &rtp_tap_rtcp_cb;
    att_param->user_data = tap;

    status = pjmedia_transport_attach2(tap->slave_tp, att_param);
    if (status != PJ_SUCCESS) {
        tap->stream_user_data = NULL;
        tap->stream_rtp_cb = NULL;
        tap->stream_rtp_cb2 = NULL;
        tap->stream_rtcp_cb = NULL;
    }
    return status;
}

static void rtp_tap_detach(pjmedia_transport *tp, void *strm)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    PJ_UNUSED_ARG(strm);
    if (tap->stream_user_data) {
        pjmedia_transport_detach(tap->slave_tp, tap);
        tap->stream_user_data = NULL;
        tap->stream_rtp_cb = NULL;
        tap->stream_rtp_cb2 = NULL;
        tap->stream_rtcp_cb = NULL;
    }
}

static pj_status_t rtp_tap_send_rtp(pjmedia_transport *tp, const void *pkt,
                                    pj_size_t size)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    rtp_trace_packet(&tap->tx_trace, pkt, size, rtp_tap_now_ns());
    return pjmedia_transport_send_rtp(tap->slave_tp, pkt, size);
}

static pj_status_t rtp_tap_send_rtcp(pjmedia_transport *tp, const void *pkt,
                                     pj_size_t size)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    return pjmedia_transport_send_rtcp(tap->slave_tp, pkt, size);
}

static pj_status_t rtp_tap_send_rtcp2(pjmedia_transport *tp,
                                      const pj_sockaddr_t *addr,
                                      unsigned addr_len, const void *pkt,
                                      pj_size_t size)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    return pjmedia_transport_send_rtcp2(tap->slave_tp, addr, addr_len, pkt, size);
}

static pj_status_t rtp_tap_media_create(pjmedia_transport *tp,
                                        pj_pool_t *sdp_pool, unsigned options,
                                        const pjmedia_sdp_session *rem_sdp,
                                        unsigned media_index)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    return pjmedia_transport_media_create(tap->slave_tp, sdp_pool, options,
                                          rem_sdp, media_index);
}

static pj_status_t rtp_tap_encode_sdp(pjmedia_transport *tp,
                                      pj_pool_t *sdp_pool,
                                      pjmedia_sdp_session *local_sdp,
                                      const pjmedia_sdp_session *rem_sdp,
                                      unsigned media_index)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    return pjmedia_transport_encode_sdp(tap->slave_tp, sdp_pool, local_sdp,
                                        rem_sdp, media_index);
}

static pj_status_t rtp_tap_media_start(pjmedia_transport *tp, pj_pool_t *pool,
                                       const pjmedia_sdp_session *local_sdp,
                                       const pjmedia_sdp_session *rem_sdp,
                                       unsigned media_index)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    return pjmedia_transport_media_start(tap->slave_tp, pool, local_sdp,
                                         rem_sdp, media_index);
}

static pj_status_t rtp_tap_media_stop(pjmedia_transport *tp)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    return pjmedia_transport_media_stop(tap->slave_tp);
}

static pj_status_t rtp_tap_simulate_lost(pjmedia_transport *tp,
                                         pjmedia_dir dir, unsigned pct_lost)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    return pjmedia_transport_simulate_lost(tap->slave_tp, dir, pct_lost);
}

static void rtp_trace_close(const char *direction, rtp_trace_state_t *trace)
{
    if (!trace)
        return;
    if (trace->file) {
        fclose(trace->file);
        trace->file = NULL;
    }
    PJ_LOG(3, ("sip_modem",
               "RTP %s trace: packets=%llu sequence_gaps=%llu "
               "timestamp_discontinuities=%llu concealed_frames=%llu",
               direction, (unsigned long long)trace->packets,
               (unsigned long long)trace->sequence_gaps,
               (unsigned long long)trace->timestamp_discontinuities,
               (unsigned long long)g_rx_concealed_frames));
}

static void rtp_tap_on_destroy(void *arg)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) arg;
    rtp_trace_close("RX", &tap->rx_trace);
    rtp_trace_close("TX", &tap->tx_trace);
    if (tap->pool)
        pj_pool_release(tap->pool);
}

static pj_status_t rtp_tap_destroy(pjmedia_transport *tp)
{
    rtp_tap_transport_t *tap = (rtp_tap_transport_t *) tp;
    /* Slave transport (base_tp from on_create_media_transport) is owned
       and destroyed by pjsua itself; we only release our own wrapper. Actual
       pool release happens in rtp_tap_on_destroy(), invoked by the group
       lock once every ref (including the one we added below) is gone. */
    if (tap->base.grp_lock)
        pj_grp_lock_dec_ref(tap->base.grp_lock);
    else
        rtp_tap_on_destroy(tap);
    return PJ_SUCCESS;
}

static pjmedia_transport_op rtp_tap_op = {
    &rtp_tap_get_info,
    NULL,
    &rtp_tap_detach,
    &rtp_tap_send_rtp,
    &rtp_tap_send_rtcp,
    &rtp_tap_send_rtcp2,
    &rtp_tap_media_create,
    &rtp_tap_encode_sdp,
    &rtp_tap_media_start,
    &rtp_tap_media_stop,
    &rtp_tap_simulate_lost,
    &rtp_tap_destroy,
    &rtp_tap_attach2,
};

static pjmedia_transport *on_create_media_transport(pjsua_call_id call_id,
                                                    unsigned media_idx,
                                                    pjmedia_transport *base_tp,
                                                    unsigned flags)
{
    pj_pool_t *pool;
    rtp_tap_transport_t *tap;

    PJ_UNUSED_ARG(flags);

    if (!base_tp)
        return base_tp;

    pool = pjmedia_endpt_create_pool(pjsua_get_pjmedia_endpt(),
                                     "rtp-tap", 512, 512);
    if (!pool)
        return base_tp;

    tap = PJ_POOL_ZALLOC_T(pool, rtp_tap_transport_t);
    tap->pool = pool;
    pj_ansi_strxcpy(tap->base.name, pool->obj_name, sizeof(tap->base.name));
    tap->base.type = base_tp->type;
    tap->base.op = &rtp_tap_op;
    tap->slave_tp = base_tp;
    rtp_trace_open(&tap->rx_trace, "rtp-rx.csv");
    rtp_trace_open(&tap->tx_trace, "rtp-tx.csv");

    if (base_tp->grp_lock) {
        tap->base.grp_lock = base_tp->grp_lock;
        pj_grp_lock_add_ref(base_tp->grp_lock);
        pj_grp_lock_add_handler(base_tp->grp_lock, pool, tap, &rtp_tap_on_destroy);
    }

    {
        /* A new call is a new far-end clock; seed it if this caller's
           gateway is known. */
        pjsua_call_info ci;
        char number[64] = "", name[64];

        if (pjsua_call_get_info(call_id, &ci) == PJ_SUCCESS)
            caller_from_remote(&ci.remote_info, number, sizeof(number), name, sizeof(name));
        mclock_reset(number);
    }
    PJ_LOG(3, ("sip_modem", "RTP clock-recovery tap installed on call %d media %d",
               call_id, media_idx));
    return &tap->base;
}

/* Hang a call up ourselves.  pjsua does not call on_stream_destroyed for a
 * call it is hanging up (pjsua_aud.c, pjsua_aud_stop_stream), so stop holding
 * frames back for its stream first. */
static void sip_hangup(pjsua_call_id call_id)
{
    tx_defer_block(1);
    pjsua_call_hangup(call_id, 0, NULL, NULL);
}

/* The far end's BYE, a re-INVITE, or any other teardown pjsua reports. */
static void on_stream_destroyed(pjsua_call_id call_id, pjmedia_stream *strm,
                                unsigned stream_idx)
{
    PJ_UNUSED_ARG(call_id);
    PJ_UNUSED_ARG(strm);
    if (stream_idx == 0)
        tx_defer_block(1);
}

static void on_stream_created2(pjsua_call_id call_id,
                               pjsua_on_stream_created_param *param)
{
    pjmedia_port *pass_port = NULL;
    unsigned payload_samples_per_frame = SAMPLES_PER_FRAME;

    if (!param || call_id != g_call_id || param->stream_idx != 0)
        return;
    tx_defer_block(0);      /* a new stream: frames may be held for it again */

    if (param->port
        && param->port->info.fmt.type == PJMEDIA_TYPE_AUDIO
        && param->port->info.fmt.detail_type == PJMEDIA_FORMAT_DETAIL_AUDIO
        && PJMEDIA_PIA_SPF(&param->port->info) > 0
        && PJMEDIA_PIA_SPF(&param->port->info) <= 320) {
        payload_samples_per_frame = PJMEDIA_PIA_SPF(&param->port->info);
    }

    if (param->port
        && modem_passthrough_port_create(param->port,
                                         payload_samples_per_frame,
                                         &pass_port) == PJ_SUCCESS) {
        param->port = pass_port;
        param->destroy_port = PJ_TRUE;
        PJ_LOG(3, ("sip_modem", "Installed G.711 passthrough stream wrapper (%u samples/frame)",
                   payload_samples_per_frame));
    }
}

/* ------------------------------------------------------------------ */
/* PJSUA callbacks                                                     */
/* ------------------------------------------------------------------ */

static void on_call_media_state(pjsua_call_id call_id);

static void on_call_state(pjsua_call_id call_id, pjsip_event *e)
{
    (void)e;
    pjsua_call_info ci;
    pjsua_call_get_info(call_id, &ci);

    PJ_LOG(3, ("sip_modem", "Call %d state: %.*s",
               call_id, (int)ci.state_text.slen, ci.state_text.ptr));

    if (ci.state == PJSIP_INV_STATE_CONFIRMED && !g_media_connected) {
        /* Outgoing call answered after early media: start the engine now if
           the media is already active (see on_call_media_state). */
        on_call_media_state(call_id);
    } else if (ci.state == PJSIP_INV_STATE_CONFIRMED) {
        /* Already running on early media: restart V.8's clock at the answer. */
        me_on_sip_answered();
    }

    if (ci.state == PJSIP_INV_STATE_DISCONNECTED) {
        /* Cancel ringing if the caller hung up before we answered */
        if (call_id == g_ringing_call) {
            PJ_LOG(3, ("sip_modem", "Caller hung up during ringing"));
            g_ringing_call = PJSUA_INVALID_ID;
            g_ring_count   = 0;
        }
        if (call_id == g_waiting_call) {
            PJ_LOG(3, ("sip_modem", "Waiting caller hung up"));
            g_waiting_call = PJSUA_INVALID_ID;
        }
        if (call_id == g_call_id) {
            /* A rejected or failed outgoing INVITE can disconnect before the
             * media callback ever runs.  The engine is still in ME_DIALING in
             * that case; leaving it there makes the main loop immediately
             * place the same call again, eventually exhausting PJSUA's call
             * slots.  Teardown is valid for both pre-media and active calls. */
            me_on_sip_disconnected_status(ci.last_status);
            if (g_media_connected) {
                g_media_connected = PJ_FALSE;
            }
            g_call_id = PJSUA_INVALID_ID;
            if (g_waiting_call != PJSUA_INVALID_ID) {
                pjsua_call_id waiting = g_waiting_call;

                g_waiting_call = PJSUA_INVALID_ID;
                ring_incoming(waiting);
            }
        }
    }
}

/* Seconds of RTP silence on a connected call before we hang it up. */
#define RTP_IDLE_HANGUP_SEC 20
static uint64_t     g_last_rtp_rx_octets = 0;
static pj_time_val  g_last_rtp_rx_time = {0, 0};


/* ME_PCMU_ALAW_BEARER: "1" for every PCMU call, or a comma list of caller
 * numbers whose PCMU leg is transcoded to an A-law codec. */
static pj_bool_t pcmu_alaw_bearer_for(const pj_str_t *remote)
{
    const char *ab = getenv("ME_PCMU_ALAW_BEARER");
    char number[64], name[64], list[256];

    if (!ab || !*ab || !strcmp(ab, "0"))
        return PJ_FALSE;
    if (!strcmp(ab, "1"))
        return PJ_TRUE;
    caller_from_remote(remote, number, sizeof(number), name, sizeof(name));
    snprintf(list, sizeof(list), "%s", ab);
    for (char *tok = strtok(list, ","); tok; tok = strtok(NULL, ","))
        if (number[0] && !strcmp(tok, number))
            return PJ_TRUE;
    return PJ_FALSE;
}

static void on_call_media_state(pjsua_call_id call_id)
{
    pjsua_call_info ci;
    pjsua_call_get_info(call_id, &ci);

    for (unsigned i = 0; i < ci.media_cnt; i++) {
        pjsua_stream_info si;

        if (ci.media[i].type == PJMEDIA_TYPE_AUDIO &&
            ci.media[i].status == PJSUA_CALL_MEDIA_ACTIVE) {
            pjsua_conf_port_id conf_port;

            g_call_id = call_id;
            if (pjsua_call_get_stream_info(call_id, i, &si) == PJ_SUCCESS &&
                si.type == PJMEDIA_TYPE_AUDIO) {
                pj_str_t pcma_name = pj_str("PCMA");
                g_pcmu_alaw_bearer = PJ_FALSE;
                if (pj_stricmp(&si.info.aud.fmt.encoding_name, &pcma_name) == 0) {
                    me_set_law(ME_LAW_ALAW);
                    PJ_LOG(3, ("sip_modem", "Codec: PCMA (A-law passthrough)"));
                } else if (pj_stricmp2(&si.info.aud.fmt.encoding_name, "CLEARMODE") == 0) {
                    me_set_law(ME_LAW_ULAW);   /* octets are opaque; fill value only */
                    PJ_LOG(3, ("sip_modem", "Codec: CLEARMODE (RFC 4040, octets passed unmodified)"));
                } else {
                    g_pcmu_alaw_bearer = pcmu_alaw_bearer_for(&ci.remote_info);
                    if (g_pcmu_alaw_bearer) {
                        bearer_maps_init();
                        me_set_law(ME_LAW_ALAW);
                        PJ_LOG(3, ("sip_modem", "Codec: PCMU carrying an A-law bearer "
                                   "(engine runs A-law, octets mapped per G.711)"));
                    } else {
                        me_set_law(ME_LAW_ULAW);
                        PJ_LOG(3, ("sip_modem", "Codec: PCMU (u-law passthrough)"));
                    }
                }
            }
            /* The null sound device supplies the media clock, but PJSUA does
             * not connect a call to it automatically.  Clock both directions
             * so the passthrough port's get/put callbacks actually run. */
            conf_port = pjsua_call_get_conf_port(call_id);
            if (conf_port != PJSUA_INVALID_ID) {
                pj_status_t tx_st = pjsua_conf_connect(0, conf_port);
                pj_status_t rx_st = pjsua_conf_connect(conf_port, 0);

                if (tx_st != PJ_SUCCESS || rx_st != PJ_SUCCESS)
                    PJ_LOG(2, ("sip_modem", "Media clock wiring failed: conf=%d tx=%d rx=%d",
                               conf_port, tx_st, rx_st));
                else
                    PJ_LOG(3, ("sip_modem", "Media clock wired: conf %d <-> 0", conf_port));
            }
            /* An outgoing call gets early media (ringback) at 183, long before
               anyone answers.  A real modem starts V.8 there and sends CI
               through the ringing, so that is the default; what had to change
               was V.8's ten-repetition CI cap (spandsp v8.c), which gave up
               after 10 s of ringback on the RasFinder hunt group 3999.
               ME_V8_ON_EARLY_MEDIA=0 waits for 200 OK instead, and the
               on_call_state CONFIRMED branch then starts the engine. */
            if (ci.role == PJSIP_ROLE_UAC
                && ci.state != PJSIP_INV_STATE_CONFIRMED
                && getenv("ME_V8_ON_EARLY_MEDIA")
                && atoi(getenv("ME_V8_ON_EARLY_MEDIA")) == 0) {
                PJ_LOG(3, ("sip_modem", "Early media on outgoing call; waiting for answer before V.8"));
                break;
            }
            if (!g_media_connected) {
                me_on_sip_connected();
                if (ci.role == PJSIP_ROLE_UAC && ci.state != PJSIP_INV_STATE_CONFIRMED)
                    me_on_sip_early_media();
                g_media_connected = PJ_TRUE;
                me_line_busy_mark(g_line_index, true);
                g_last_logged_media_connected = 1;
                log_modem_diag_snapshot("media-connected");
            }
            break;
        }
    }
}

static void log_modem_diag_snapshot(const char *reason)
{
    me_diag_snapshot_t snapshot;

    me_get_diag_snapshot(&snapshot);
    PJ_LOG(
        3,
        ("sip_modem",
         "ME trace (%s): state=%s mod=%s law=%s role=%s media=%s phase_ms=%llu "
         "v34_rx=%d v34_tx=%d v90_rx=%d v90_tx=%d v90_event=%d phase3=%d s_events=%d dil=%d "
         "cp_bits=%llu cp_valid=%u cp_rejected=%u "
         "v92=%d trn2u=%d trn2u_symbols=%llu trn2u_ones=%u cpu_bits=%llu cpu_valid=%u cpu_rejected=%u "
         "g711_rx=%llu g711_tx=%llu raw_v90_tx=%llu linear_tx=%llu",
         reason,
         me_state_to_str(snapshot.state),
         me_modulation_to_str(snapshot.modulation),
         me_law_to_str(snapshot.law),
         snapshot.calling_party ? "caller" : "answerer",
         g_media_connected ? "up" : "down",
         (unsigned long long) snapshot.phase_elapsed_ms,
         snapshot.v34_rx_stage,
         snapshot.v34_tx_stage,
         snapshot.v90_bridge_rx_stage,
         snapshot.v90_bridge_tx_stage,
         snapshot.v90_bridge_rx_event,
         snapshot.v90_phase3_started,
         snapshot.v90_phase3_s_events,
         snapshot.v90_dil_valid,
         (unsigned long long)snapshot.v90_cp_input_bits,
         snapshot.v90_cp_valid_frames,
         snapshot.v90_cp_rejected_frames,
         snapshot.v92_active,
         snapshot.v92_trn2u_active,
         (unsigned long long)snapshot.v92_trn2u_symbols,
         snapshot.v92_trn2u_longest_ones,
         (unsigned long long)snapshot.v92_cp_input_bits,
         snapshot.v92_cp_valid_frames,
         snapshot.v92_cp_rejected_frames,
         (unsigned long long)snapshot.g711_rx_octets,
         (unsigned long long)snapshot.g711_tx_octets,
         (unsigned long long)snapshot.g711_raw_v90_tx_octets,
         (unsigned long long)snapshot.g711_linear_tx_octets));
}

/* The caller from a SIP remote URI: '"Display" <sip:user@host>', '<sip:user@
 * host>' or 'sip:user@host'.  The user part is the number (V.253 Table 13's
 * NMBR); "anonymous" -- RFC 3323's privacy form -- is reported as P. */
static void caller_from_remote(const pj_str_t *remote, char *number, size_t nlen,
                               char *name, size_t namelen)
{
    char buf[256];
    const char *p;
    const char *q;
    size_t len = (size_t) remote->slen < sizeof(buf) - 1 ? (size_t) remote->slen : sizeof(buf) - 1;

    memcpy(buf, remote->ptr, len);
    buf[len] = '\0';
    number[0] = name[0] = '\0';
    if ((p = strchr(buf, '"')) && (q = strchr(p + 1, '"')))
        snprintf(name, namelen, "%.*s", (int) (q - p - 1), p + 1);
    if ((p = strstr(buf, "sip:")) || (p = strstr(buf, "sips:")) || (p = strstr(buf, "tel:"))) {
        p = strchr(p, ':') + 1;
        q = p + strcspn(p, "@;>");
        snprintf(number, nlen, "%.*s", (int) (q - p), p);
    }
    if (!strcasecmp(number, "anonymous"))
        snprintf(number, nlen, "P");
}

static void on_incoming_call(pjsua_acc_id acc_id, pjsua_call_id call_id,
                              pjsip_rx_data *rdata)
{
    (void)acc_id; (void)rdata;
    pjsua_call_info ci;

    pjsua_call_get_info(call_id, &ci);

    PJ_LOG(3, ("sip_modem", "Incoming call from %.*s",
               (int)ci.remote_info.slen, ci.remote_info.ptr));

    /* A second call while this modem is busy is call waiting, and V.250 6.8.1
     * +PCW says what to do: 1 hangs up the call in progress so the new one
     * can ring, 2 ignores the new one -- 486 Busy Here, so its caller is not
     * left ringing.  A call that is only ringing is not interrupted. */
    if (g_call_id != PJSUA_INVALID_ID || g_ringing_call != PJSUA_INVALID_ID
        || g_waiting_call != PJSUA_INVALID_ID) {
        v250_ctl_t cfg;

        di_get_v250_settings(&cfg);
        if (cfg.pcw == 1 && g_call_id != PJSUA_INVALID_ID
            && g_ringing_call == PJSUA_INVALID_ID && g_waiting_call == PJSUA_INVALID_ID) {
            PJ_LOG(3, ("sip_modem", "Call waiting (+PCW=1): hanging up for the new call"));
            pjsua_call_answer(call_id, 180, NULL, NULL);
            g_waiting_call = call_id;
            me_hangup();
        } else {
            PJ_LOG(3, ("sip_modem", "Call waiting (+PCW=%d): busy", cfg.pcw));
            pjsua_call_answer(call_id, 486, NULL, NULL);
        }
        return;
    }

    /* Send 180 Ringing to the caller — don't answer yet */
    pjsua_call_answer(call_id, 180, NULL, NULL);
    ring_incoming(call_id);
}

/* The ring sequence for a call that has been sent 180. */
static void ring_incoming(pjsua_call_id call_id)
{
    pjsua_call_info ci;
    char number[64];
    char name[64];

    pjsua_call_get_info(call_id, &ci);

    /* Start the ring sequence.  Answering is the AT interpreter's: S0 rings
     * (set by --auto-answer) or the DTE's ATA, both through on_answer(). */
    g_ringing_call = call_id;
    g_ring_count   = 1;
    pj_gettimeofday(&g_last_ring_time);
    /* Under --lines every idle worker registered on one account rings for a
     * forked INVITE; stagger the ring cadence so the lowest idle line
     * reaches S0 first and the PBX cancels the others before they answer.
     * The supervisor counts only lower lines on the SAME account: a line with
     * its own number gets no fork, and a 4.5 s stagger on line 9 made Cisco
     * FXS callers give up 0.3 s after our 200 OK (Win95 error 676). */
    if (g_answer_stagger > 0) {
        g_last_ring_time.msec += g_answer_stagger * LINE_ANSWER_STAGGER_MS;
        pj_time_val_normalize(&g_last_ring_time);
    }

    caller_from_remote(&ci.remote_info, number, sizeof(number), name, sizeof(name));
    di_set_caller_id(number, name);
    /* First RING to the PTY */
    di_on_ring();
    PJ_LOG(3, ("sip_modem", "RING 1 (caller %s)", number[0] ? number : "unknown"));
}

/* ------------------------------------------------------------------ */
/* Codec setup — G.711 µ-law only                                      */
/* ------------------------------------------------------------------ */

/* RFC 4040 CLEARMODE for the digital-bearer modes (CLEAR, V.110, V.120).
 * Opt-in (ME_CLEARMODE=1): offered ahead of PCMU/PCMA when the engine's
 * offer is one of them, so a gateway that speaks it carries the DS0 octets
 * as a 64 kbit/s unrestricted bearer with no companding, pads or echo
 * cancellation; one that does not simply picks PCMU as before.  Called
 * before every INVITE we send and every answer, because the offer is set
 * by AT+MS after the codecs were first configured. */
static void restrict_to_g711(void);

static void apply_bearer_codecs(void)
{
    const char *e = getenv("ME_CLEARMODE");
    pj_str_t cm = pj_str("CLEARMODE/8000");
    pj_str_t pcmu = pj_str("PCMU/8000");
    pj_str_t pcma = pj_str("PCMA/8000");
    pj_bool_t on = e && *e == '1' && me_offer_is_digital_bearer();
    const char *fu = getenv("SIP_FORCE_PCMU"), *fa = getenv("SIP_FORCE_PCMA");

    restrict_to_g711();                        /* back to the G.711 baseline */
    if (!on) {
        pjsua_codec_set_priority(&cm, PJMEDIA_CODEC_PRIO_DISABLED);
        return;
    }
    pjsua_codec_set_priority(&cm, PJMEDIA_CODEC_PRIO_HIGHEST);
    /* G.711 stays as the fallback, in the order restrict_to_g711() chose. */
    if (!(fa && *fa && strcmp(fa, "0")))
        pjsua_codec_set_priority(&pcmu, PJMEDIA_CODEC_PRIO_NEXT_HIGHER);
    if (!(fu && *fu && strcmp(fu, "0")))
        pjsua_codec_set_priority(&pcma, (fa && *fa && strcmp(fa, "0"))
                                        ? PJMEDIA_CODEC_PRIO_NEXT_HIGHER
                                        : PJMEDIA_CODEC_PRIO_NORMAL);
    PJ_LOG(3, ("sip_modem", "CLEARMODE offered first, G.711 behind it"));
}

static void restrict_to_g711(void)
{
    pj_str_t pcmu = pj_str("PCMU/8000");
    pj_str_t pcma = pj_str("PCMA/8000");
    const char *force_pcmu = getenv("SIP_FORCE_PCMU");
    const char *force_pcma = getenv("SIP_FORCE_PCMA");
    pj_bool_t pcmu_only = (force_pcmu && force_pcmu[0] && strcmp(force_pcmu, "0") != 0);
    pj_bool_t pcma_only = (force_pcma && force_pcma[0] && strcmp(force_pcma, "0") != 0);

    /* The negotiated law must match the far-end D/A converter's law with no
       transcoding anywhere in the path; SIP_FORCE_PCMA pins A-law for ATAs
       whose FXS codec runs A-law (e.g. AudioCodes in A-law countries). */
    if (pcma_only) {
        pjsua_codec_set_priority(&pcma, PJMEDIA_CODEC_PRIO_HIGHEST);
        pjsua_codec_set_priority(&pcmu, PJMEDIA_CODEC_PRIO_DISABLED);
    } else {
        /* Raise PCMU to highest priority */
        pjsua_codec_set_priority(&pcmu, PJMEDIA_CODEC_PRIO_HIGHEST);
        /* Allow PCMA as second choice (some ATAs only offer A-law) */
        pjsua_codec_set_priority(&pcma,
                                 pcmu_only ? PJMEDIA_CODEC_PRIO_DISABLED
                                           : PJMEDIA_CODEC_PRIO_NEXT_HIGHER);
    }

    /* Disable all other codecs */
    const char *disable[] = {
        "speex/8000", "speex/16000", "speex/32000",
        "iLBC/8000",  "GSM/8000",    "G722/16000",
        "G7221/16000","G7221/32000", "opus/48000",
        NULL
    };
    for (int i = 0; disable[i]; i++) {
        pj_str_t id = pj_str((char *)disable[i]);
        pjsua_codec_set_priority(&id, PJMEDIA_CODEC_PRIO_DISABLED);
    }
}

static pj_status_t register_g711_passthrough(void)
{
#if PJMEDIA_HAS_PASSTHROUGH_CODECS
    pjmedia_codec_passthrough_setting setting;
    pjmedia_format fmts[3];
#endif

#if !PJMEDIA_HAS_PASSTHROUGH_CODECS
    g_passthrough_enabled = PJ_FALSE;
    return PJ_ENOTSUP;
#else
    memset(&setting, 0, sizeof(setting));
    memset(fmts, 0, sizeof(fmts));

    pjmedia_format_init_audio(&fmts[0], PJMEDIA_FORMAT_PCMU, 8000, 1, 8, 20000, 64000, 64000);
    pjmedia_format_init_audio(&fmts[1], PJMEDIA_FORMAT_PCMA, 8000, 1, 8, 20000, 64000, 64000);

    pjmedia_format_init_audio(&fmts[2], PJMEDIA_FORMAT_CLEARMODE, 8000, 1, 8, 20000, 64000, 64000);

    setting.fmt_cnt = 3;
    setting.fmts = fmts;
    setting.ilbc_mode = 20;

    pjmedia_codec_passthrough_deinit();
    if (pjmedia_codec_passthrough_init2(pjsua_get_pjmedia_endpt(), &setting) == PJ_SUCCESS) {
        g_passthrough_enabled = PJ_TRUE;
        return PJ_SUCCESS;
    }
    g_passthrough_enabled = PJ_FALSE;
    return PJ_ENOTSUP;
#endif
}

/* ------------------------------------------------------------------ */
/* Modem engine callbacks (called from data_interface)                 */
/* ------------------------------------------------------------------ */

static void on_dial(const char *number, void *user_data)
{
    (void)user_data;
    /* ATD received: store URI in modem engine, let the poll loop call pjsua */
    me_dial(number);
}

/* ATA, or S0 reached (the interpreter answers on its own ring count).  ATA
 * arrives on the PTY reader thread, and pjsua asserts when called from a
 * thread pjlib does not know, so the answer is posted to the SIP loop, which
 * carries it out in answer_ringing_call(). */
static volatile int g_answer_requested = 0;

static void on_answer(void *user_data)
{
    (void)user_data;
    g_answer_requested = 1;
}

/* A ringing call is the one to answer; g_call_id is only set once it is. */
static void answer_ringing_call(void)
{
    if (g_ringing_call != PJSUA_INVALID_ID) {
        PJ_LOG(3, ("sip_modem", "Answering after %d ring(s)", g_ring_count));
        g_call_id      = g_ringing_call;
        g_ringing_call = PJSUA_INVALID_ID;
        g_ring_count   = 0;
        /* Set g_call_id before pjsua_call_answer(): stream-created callbacks
         * may run synchronously from the answer call. */
        apply_bearer_codecs();
        pjsua_call_answer(g_call_id, 200, NULL, NULL);
    } else if (g_call_id != PJSUA_INVALID_ID) {
        apply_bearer_codecs();
        pjsua_call_answer(g_call_id, 200, NULL, NULL);
    }
}

static void on_hangup(void *user_data)
{
    (void)user_data;
    me_hangup();
}

/* ------------------------------------------------------------------ */
/* Signal handler for clean shutdown                                   */
/* ------------------------------------------------------------------ */

static void sig_handler(int sig)
{
    (void)sig;
    g_running = 0;
}

/* ------------------------------------------------------------------ */
/* Main                                                                */
/* ------------------------------------------------------------------ */

/* On a multihomed host pjsua's default-IP guess can pick an interface
 * that does not route to the SIP server, so the SDP c= line advertises
 * an address the peer never sends to (and strict-RTP peers then drop
 * our media as well).  Resolve the outbound interface the kernel would
 * use to reach the server and bind SIP+RTP to it. */
static int detect_local_ip_for_host(const char *host, char *buf, size_t buflen)
{
    struct addrinfo hints, *res = NULL;
    int fd, rc = -1;

    memset(&hints, 0, sizeof(hints));
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    if (getaddrinfo(host, "5060", &hints, &res) != 0 || !res)
        return -1;

    fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd >= 0) {
        if (connect(fd, res->ai_addr, (socklen_t)res->ai_addrlen) == 0) {
            struct sockaddr_in local;
            socklen_t len = sizeof(local);
            if (getsockname(fd, (struct sockaddr *)&local, &len) == 0 &&
                inet_ntop(AF_INET, &local.sin_addr, buf, (socklen_t)buflen))
                rc = 0;
        }
        close(fd);
    }
    freeaddrinfo(res);
    return rc;
}

/* The GUI receives passive snapshots over a loopback UDP socket. Sending is
 * nonblocking and happens in the control loop, never on the media clock. */
static int gui_socket = -1;
static struct sockaddr_in gui_dest;
static void gui_start_monitor(void)
{
    const char *port = getenv("ME_GUI_PORT");
    if (!port) return;
    int n = atoi(port);
    if (n < 1 || n > 65535) return;
    gui_socket = socket(AF_INET, SOCK_DGRAM, 0);
    if (gui_socket < 0) return;
    int send_buffer = 65536;
    setsockopt(gui_socket, SOL_SOCKET, SO_SNDBUF, &send_buffer, sizeof(send_buffer));
    fcntl(gui_socket, F_SETFL, O_NONBLOCK);
    gui_dest.sin_family = AF_INET;
    gui_dest.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    gui_dest.sin_port = htons(n);
}

/* Local single-endpoint ATA registrar, RFC 3261 §§10.2, 10.3, 22.2.
 * No proxy routing: registered devices call this modem directly. */
static int ata_server;
static pjsip_auth_srv ata_auth;
static pj_str_t ata_nonce;
static const char *ata_user, *ata_password;
static pthread_mutex_t ata_lock = PTHREAD_MUTEX_INITIALIZER;
static char ata_peer[64], ata_contact[512];
static time_t ata_expiry;
static unsigned ata_registrations, ata_rejections;

static pj_status_t ata_lookup(pj_pool_t *pool, const pj_str_t *realm,
                              const pj_str_t *name, pjsip_cred_info *cred)
{
    if (!ata_user || pj_strcmp2(name, ata_user)) return PJSIP_EAUTHACCNOTFOUND;
    memset(cred, 0, sizeof *cred);
    pj_strdup(pool, &cred->realm, realm);
    cred->scheme = pj_str("digest");
    pj_strdup(pool, &cred->username, name);
    cred->data_type = PJSIP_CRED_DATA_PLAIN_PASSWD;
    pj_strdup2(pool, &cred->data, ata_password);
    return PJ_SUCCESS;
}

static pj_bool_t ata_request(pjsip_rx_data *rdata)
{
    pjsip_msg *msg = rdata->msg_info.msg;
    int registration = msg->line.req.method.id == PJSIP_REGISTER_METHOD;
    int invite = msg->line.req.method.id == PJSIP_INVITE_METHOD;
    if (!registration && !invite) return PJ_FALSE;
    pjsip_endpoint *endpt = pjsua_get_pjsip_endpt();
    if (ata_password && *ata_password) {
        int status = 401;
        pjsip_authorization_hdr *auth = pjsip_msg_find_hdr(msg, PJSIP_H_AUTHORIZATION, NULL);
        int nonce_ok = auth && !pj_stricmp2(&auth->scheme, "digest") &&
                       !pj_strcmp(&auth->credential.digest.nonce, &ata_nonce);
        if (!nonce_ok || pjsip_auth_srv_verify(&ata_auth, rdata, &status) != PJ_SUCCESS) {
            pjsip_tx_data *response;
            pthread_mutex_lock(&ata_lock); ata_rejections++; pthread_mutex_unlock(&ata_lock);
            if (pjsip_endpt_create_response(endpt, rdata, 401, NULL, &response) == PJ_SUCCESS) {
                pjsip_auth_srv_challenge(&ata_auth, NULL, &ata_nonce, NULL, PJ_FALSE, response);
                pjsip_endpt_send_response2(endpt, rdata, response, NULL, NULL);
            }
            return PJ_TRUE;
        }
    }
    if (invite) return PJ_FALSE; /* Existing pjsua incoming-call machinery. */
    pjsip_contact_hdr *contact = pjsip_msg_find_hdr(msg, PJSIP_H_CONTACT, NULL);
    if (contact && pjsip_msg_find_hdr(msg, PJSIP_H_CONTACT, contact->next)) {
        pjsip_endpt_respond_stateless(endpt, rdata, 400, NULL, NULL, NULL);
        return PJ_TRUE; /* One binding, bounded storage. */
    }
    char contact_uri[512] = "";
    if (contact && !contact->star) {
        int length = pjsip_uri_print(PJSIP_URI_IN_CONTACT_HDR, contact->uri, contact_uri, sizeof contact_uri-1);
        if (length < 0) {
            pjsip_endpt_respond_stateless(endpt, rdata, 400, NULL, NULL, NULL);
            return PJ_TRUE;
        }
        contact_uri[length] = 0;
    }
    pjsip_expires_hdr *expires = pjsip_msg_find_hdr(msg, PJSIP_H_EXPIRES, NULL);
    int seconds = expires ? expires->ivalue : 300;
    if (contact && contact->expires != PJSIP_EXPIRES_NOT_SPECIFIED) seconds = contact->expires;
    if (seconds < 0) seconds = 300;
    if (seconds > 3600) seconds = 3600;
    if (contact && contact->star && seconds != 0) {
        pjsip_endpt_respond_stateless(endpt, rdata, 400, NULL, NULL, NULL);
        return PJ_TRUE;
    }
    pjsip_tx_data *response;
    if (pjsip_endpt_create_response(endpt, rdata, 200, NULL, &response) != PJ_SUCCESS) return PJ_TRUE;
    if (contact) {
        pthread_mutex_lock(&ata_lock);
        snprintf(ata_peer, sizeof ata_peer, "%s:%d", rdata->pkt_info.src_name, rdata->pkt_info.src_port);
        ata_expiry = seconds ? time(NULL)+seconds : 0;
        snprintf(ata_contact, sizeof ata_contact, "%s", seconds ? contact_uri : "");
        ata_registrations++;
        pthread_mutex_unlock(&ata_lock);
        if (!contact->star && seconds) {
            pjsip_contact_hdr *copy = pjsip_hdr_clone(response->pool, contact);
            copy->expires = seconds;
            pjsip_msg_add_hdr(response->msg, (pjsip_hdr *)copy);
        }
    }
    if (!contact) {
        pthread_mutex_lock(&ata_lock);
        seconds = ata_expiry > time(NULL) ? (int)(ata_expiry-time(NULL)) : 0;
        snprintf(contact_uri, sizeof contact_uri, "%s", ata_contact);
        pthread_mutex_unlock(&ata_lock);
        if (seconds && *contact_uri) {
            char *text = pj_pool_alloc(response->pool, strlen(contact_uri)+1);
            strcpy(text, contact_uri);
            pjsip_contact_hdr *binding = pjsip_contact_hdr_create(response->pool);
            binding->uri = pjsip_parse_uri(response->pool, text, strlen(text), 0);
            binding->expires = seconds;
            if (binding->uri) pjsip_msg_add_hdr(response->msg, (pjsip_hdr *)binding);
        }
    }
    pjsip_msg_add_hdr(response->msg, (pjsip_hdr *)pjsip_expires_hdr_create(response->pool, seconds));
    pjsip_endpt_send_response2(endpt, rdata, response, NULL, NULL);
    return PJ_TRUE;
}
static pjsip_module ata_module = {
    .name = {"mod-ata-test", 12}, .id = -1,
    .priority = PJSIP_MOD_PRIORITY_UA_PROXY_LAYER-1, .on_rx_request = ata_request
};

static void gui_publish(void)
{
    static uint64_t last;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    uint64_t now = (uint64_t)ts.tv_sec*1000 + ts.tv_nsec/1000000;
    if (gui_socket < 0 || now-last < 100) return;
    last = now;
    me_diag_snapshot_t d;
    me_get_diag_snapshot(&d);
    char buf[60000];
    int n = snprintf(buf, sizeof(buf),
        "{\"state\":%d,\"modulation\":%d,\"v92\":%d,\"law\":%d,"
        "\"rx_signal\":\"%s\",\"tx_signal\":\"%s\",\"rx_baud\":%d,\"tx_baud\":%d,"
        "\"rx_pcm\":%d,\"tx_pcm\":%d,\"rx_carrier\":%.3f,\"tx_carrier\":%.3f,\"data_ready\":%d,\"elapsed\":%llu,", d.state, d.modulation, d.v92_active, d.law,
        d.rx_signal, d.tx_signal, d.rx_baud, d.tx_baud, d.rx_pcm, d.tx_pcm, d.rx_carrier, d.tx_carrier, d.data_ready,
        (unsigned long long)d.phase_elapsed_ms);
    int extra = lm_gui_json(buf+n, sizeof(buf)-(size_t)n-2);
    if (extra < 0) return;
    n += extra;
    if (ata_server) {
        char peer[512] = "", codec[32] = "", call_state[32] = "idle";
        pjsua_call_id call = g_call_id != PJSUA_INVALID_ID ? g_call_id : g_ringing_call;
        pjsua_call_info ci;
        pjsua_stream_stat stats; memset(&stats, 0, sizeof stats);
        if (call != PJSUA_INVALID_ID && pjsua_call_get_info(call, &ci) == PJ_SUCCESS) {
            size_t at = 0;
            for (int i = 0; i < ci.remote_info.slen && at < sizeof peer-3; i++) {
                unsigned char c = ci.remote_info.ptr[i];
                if (c == '"' || c == '\\') peer[at++] = '\\';
                peer[at++] = c >= 32 && c < 127 ? c : '?';
            }
            peer[at] = 0;
            snprintf(call_state, sizeof call_state, "%.*s", (int)ci.state_text.slen, ci.state_text.ptr);
            for (unsigned i = 0; i < ci.media_cnt; i++) {
                pjsua_stream_info si;
                if (ci.media[i].type == PJMEDIA_TYPE_AUDIO &&
                    pjsua_call_get_stream_info(call, i, &si) == PJ_SUCCESS && si.type == PJMEDIA_TYPE_AUDIO) {
                    snprintf(codec, sizeof codec, "%.*s/%u", (int)si.info.aud.fmt.encoding_name.slen,
                             si.info.aud.fmt.encoding_name.ptr, si.info.aud.fmt.clock_rate);
                    pjsua_call_get_stream_stat(call, i, &stats);
                    break;
                }
            }
        }
        int media_added = snprintf(buf+n, sizeof(buf)-(size_t)n,
            ",\"ata_call\":{\"peer\":\"%s\",\"state\":\"%s\",\"codec\":\"%s\",\"rx_packets\":%u,\"tx_packets\":%u,\"rx_loss\":%u,\"rx_jitter_ms\":%.3f}",
            peer, call_state, codec, stats.rtcp.rx.pkt, stats.rtcp.tx.pkt, stats.rtcp.rx.loss, stats.rtcp.rx.jitter.mean/1000.0);
        if (media_added < 0 || (size_t)media_added >= sizeof(buf)-(size_t)n-1) return;
        n += media_added;
        pthread_mutex_lock(&ata_lock);
        long remaining = ata_expiry > time(NULL) ? (long)(ata_expiry-time(NULL)) : 0;
        int added = snprintf(buf+n, sizeof(buf)-(size_t)n,
            ",\"ata_registration\":{\"peer\":\"%s\",\"expires\":%ld,\"accepted\":%u,\"challenges\":%u}",
            ata_peer, remaining, ata_registrations, ata_rejections);
        pthread_mutex_unlock(&ata_lock);
        if (added < 0 || (size_t)added >= sizeof(buf)-(size_t)n-1) return;
        n += added;
    }
    buf[n++] = '}';
    sendto(gui_socket, buf, n, 0, (struct sockaddr *)&gui_dest, sizeof(gui_dest));
}

static void print_usage(FILE *f, const char *argv0)
{
    fprintf(f,
        "Usage: %s [--sip-server host] [--username u] [--password p] [--no-register]\n"
        "          [--pty-link path | --control-link path --data-link path]\n"
        "          [--gui | --gui-web | --gui-loopback] (native macOS / browser signal monitor)\n"
        "          [--local-port port] [--rtp-port port] [--rtp-ptime 10|20]\n"
        "          [--bind-addr ip] [--mode v21|b103|b212|v23c|x2|x2-symm|k56|v22|v22-1200|v32|v32bis|v34|v90|v91|v92] [--verbose]\n"
        "          [--auto-answer rings] [--connect-timeout seconds] [--profile file]\n"
        "          [--voice-mic name|default] [--voice-speaker name|default]\n"
        "          [--lines N [--recycle]]\n"
        "\n"
        "--gui-loopback runs a local echo peer with selectable test profiles.\n"
        "Use --gui-web --loopback for the browser version.\n\n"
        "--auto-answer sets S0's power-on and factory value (default 2; 0 answers\n"
        "only on ATA). AT+VCID=1 reports the SIP caller after the first RING.\n"
        "--profile keeps the AT&W0/&W1 stored profiles, the &Y power-on choice\n"
        "and the stored numbers in file: Cisco-style text, or JSON if the name\n"
        "ends .json (docs/at_stored_profiles.md). Loaded at start-up, rewritten\n"
        "by AT&W/AT&Y; without it they last until exit.\n"
        "--connect-timeout sets S7 likewise (default 120 s, 1-255): a dial or\n"
        "answer that has not reached CONNECT by then ends with NO CARRIER.\n"
        "\n"
        "--voice-mic and --voice-speaker give AT+DSVD voice sound devices, by part of\n"
        "their name; a wrong name lists them. The microphone is live only while the\n"
        "handset is up by command, AT+DSVD=1,1 (docs/dsvd.md).\n"
        "\n"
        "--ata-server enables a local single-endpoint registrar; optional auth via\n"
        "ATA_TEST_USER and ATA_TEST_PASSWORD (realm modem-test).\n"
        "--lines N runs N lines, one worker process each: SIP port local-port+i,\n"
        "RTP port rtp-port+100*i, console <link>.i, profile <file>.i, and the i-th\n"
        "of a comma-separated --username/--password (docs/multi_line.md).\n"
        "--recycle gives every call a fresh worker process.\n"
        "--no-register retains outbound SIP authentication without registering a\n"
        "new Contact (useful for diagnostics alongside an existing registered line).\n"
        "--rtp-ptime sets G.711 packetization in milliseconds (default 20).\n"
        "\n"
        "--mode sets the power-on V.8 offer (same as ME_MODE); AT+MS on the\n"
        "PTY changes it for later calls and ATZ/AT&F restore it.\n"
        "\n"
        "Console: --pty-link is the classic combined console (commands and data on\n"
        "one port, +++ / ATO). --control-link and --data-link together give a\n"
        "control console (always AT; RING/CONNECT/NO CARRIER and mid-call commands)\n"
        "plus a data console carrying only payload. ATO there prints the data PTY.\n", argv0);
}

int main(int argc, char *argv[])
{
    /* stdout is fully block-buffered (not line-buffered) whenever it's
       redirected to a file/pipe, as the interop test harness always does —
       PJ_LOG output then sits in a ~4KB buffer and never reaches the log
       file for short/quiet runs (e.g. a call that never connects), even
       though the process is running fine. Force line buffering so live
       debugging actually sees output as it happens. */
    setvbuf(stdout, NULL, _IOLBF, 0);

    {
        bool recycle;
        int lines = line_supervisor_parse(argc, argv, &recycle);

        if (lines < 0) {
            fprintf(stderr, "%s: --lines takes 1 to %d\n", argv[0], LINE_SUPERVISOR_MAX_LINES);
            return 2;
        }
        if (lines > 0 || recycle) {
            /* Help belongs to the supervisor, not N workers that would
               repeatedly exit and get restarted. No engine/SIP threads yet. */
            for (int i = 1; i < argc; i++)
                if (!strcmp(argv[i], "--help") || !strcmp(argv[i], "-h")) {
                    print_usage(stdout, argv[0]);
                    return 0;
                }
            return line_supervisor_run(argc, argv, lines > 0 ? lines : 1, recycle);
        }
    }

    const char *sip_server  = NULL;
    const char *username    = NULL;
    const char *password    = NULL;
    bool        no_register = false;
    const char *pty_link    = "/tmp/modem0";
    const char *control_link = NULL;
    const char *data_link    = NULL;
    bool        pty_link_given = false;
    const char *bind_addr   = NULL;
    const char *modem_mode  = NULL;
    int auto_answer = AUTO_ANSWER_RINGS;
    /* S7: V.90 against the rigs can take several 15 s retrain cycles before
     * CONNECT, so 60 s would cut calls that complete. */
    int connect_timeout = 120;
    const char *profile = NULL;
    const char *voice_mic = NULL, *voice_speaker = NULL;
    char        bind_addr_buf[64];
    int         local_port  = 5060;
    int         rtp_port    = 0;
    unsigned    rtp_ptime   = 20;
    pj_bool_t   aud_subsys_inited = PJ_FALSE;

    /* Hand GUI ownership to the local launcher before starting SIP threads. */
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--gui") && strcmp(argv[i], "--gui-web") && strcmp(argv[i], "--gui-loopback")) continue;
        char executable[PATH_MAX], script[PATH_MAX];
        if (!realpath(argv[0], executable)) { perror("--gui executable"); return 2; }
        char *slash = strrchr(executable, '/');
        if (!slash) return 2;
        *slash = 0;
        snprintf(script, sizeof(script), "%s/tools/modem_gui.py", executable);
        char **args = calloc((size_t)argc+4, sizeof(char *));
        if (!args) return 2;
        args[0] = "python3"; args[1] = script;
        int at = 2;
        if (!strcmp(argv[i], "--gui-web")) args[at++] = "--web";
        for (int j = 0; j < argc; j++) if (j != i) args[at++] = argv[j];
        if (!strcmp(argv[i], "--gui-loopback")) args[at++] = "--loopback";
        execvp(args[0], args);
        perror("--gui python3 launcher"); free(args); return 2;
    }

    /* Parse command-line arguments.  An unknown flag, or one missing its
       value, is an error: silently ignoring them is how --pty (for
       --pty-link) used to fall back to /tmp/modem0 without a word. */
    for (int i = 1; i < argc; i++) {
        const char *a = argv[i];
        bool has_val = i + 1 < argc;

        if (!strcmp(a, "--verbose") || !strcmp(a, "-v")) {
            me_set_verbose(1);
        } else if (!strcmp(a, "--help") || !strcmp(a, "-h")) {
            print_usage(stdout, argv[0]);
            return 0;
        } else if (!strcmp(a, "--no-register")) {
            no_register = true;
        } else if (!strcmp(a, "--ata-server")) {
            ata_server = 1;
        } else if (!strcmp(a, "--sip-server") && has_val) {
            sip_server = argv[++i];
        } else if (!strcmp(a, "--username") && has_val) {
            username = argv[++i];
        } else if (!strcmp(a, "--password") && has_val) {
            password = argv[++i];
        } else if (!strcmp(a, "--pty-link") && has_val) {
            pty_link = argv[++i];
            pty_link_given = true;
        } else if (!strcmp(a, "--control-link") && has_val) {
            control_link = argv[++i];
        } else if (!strcmp(a, "--data-link") && has_val) {
            data_link = argv[++i];
        } else if (!strcmp(a, "--local-port") && has_val) {
            local_port = atoi(argv[++i]);
        } else if (!strcmp(a, "--rtp-port") && has_val) {
            rtp_port = atoi(argv[++i]);
        } else if (!strcmp(a, "--rtp-ptime") && has_val) {
            const char *value = argv[++i];
            if (strcmp(value, "10") != 0 && strcmp(value, "20") != 0) {
                fprintf(stderr, "--rtp-ptime takes 10 or 20 milliseconds\n");
                return 2;
            }
            rtp_ptime = (unsigned) atoi(value);
        } else if (!strcmp(a, "--bind-addr") && has_val) {
            bind_addr = argv[++i];
        } else if (!strcmp(a, "--auto-answer") && has_val) {
            auto_answer = atoi(argv[++i]);
            if (auto_answer < 0 || auto_answer > 255) {
                fprintf(stderr, "--auto-answer takes 0 to 255 rings\n");
                return 2;
            }
        } else if (!strcmp(a, "--profile") && has_val) {
            profile = argv[++i];
        } else if (!strcmp(a, "--voice-mic") && has_val) {
            voice_mic = argv[++i];
        } else if (!strcmp(a, "--voice-speaker") && has_val) {
            voice_speaker = argv[++i];
        } else if (!strcmp(a, "--connect-timeout") && has_val) {
            connect_timeout = atoi(argv[++i]);
            if (connect_timeout < 1 || connect_timeout > 255) {
                fprintf(stderr, "--connect-timeout takes 1 to 255 seconds\n");
                return 2;
            }
        } else if (!strcmp(a, "--mode") && has_val) {
            modem_mode = argv[++i];
        } else if (!strcmp(a, "--line-index") && has_val) {
            g_line_index = atoi(argv[++i]);
        } else if (!strcmp(a, "--answer-stagger") && has_val) {
            g_answer_stagger = atoi(argv[++i]);
        } else if (!strcmp(a, "--exit-after-call")) {
            g_exit_after_call = true;
        } else {
            static const char *const takes_value[] = {
                "--sip-server", "--username", "--password", "--pty-link",
                "--control-link", "--data-link",
                "--local-port", "--rtp-port", "--rtp-ptime", "--bind-addr", "--mode",
                "--line-index", "--answer-stagger",
                "--voice-mic", "--voice-speaker"
            };
            bool missing = false;

            for (size_t k = 0; k < sizeof(takes_value) / sizeof(takes_value[0]); k++)
                if (!strcmp(a, takes_value[k]))
                    missing = true;
            fprintf(stderr, missing ? "%s: %s needs a value\n"
                                    : "%s: unknown argument '%s'\n", argv[0], a);
            print_usage(stderr, argv[0]);
            return 2;
        }
    }

    if ((control_link != NULL) != (data_link != NULL)) {
        fprintf(stderr, "%s: --control-link and --data-link go together\n", argv[0]);
        return 2;
    }
    if (control_link && pty_link_given) {
        fprintf(stderr, "%s: --pty-link (combined console) cannot be used with "
                        "--control-link/--data-link (split console)\n", argv[0]);
        return 2;
    }

    if (modem_mode && !me_mode_name_valid(modem_mode)) {
        fprintf(stderr, "Invalid --mode '%s' (expected v21, b103, b212, v23c, v22, v22-1200, v32, "
                        "v32bis, v34, v90, v91, v92, k56, x2, x2-symm, clear, clear56, "
                        "v120, v120-56 or v110)\n", modem_mode);
        return 2;
    }
    if (modem_mode)
        setenv("ME_MODE", modem_mode, 1);

    if (!bind_addr && sip_server &&
        detect_local_ip_for_host(sip_server, bind_addr_buf,
                                 sizeof(bind_addr_buf)) == 0) {
        bind_addr = bind_addr_buf;
    }

    signal(SIGINT,  sig_handler);
    signal(SIGTERM, sig_handler);

    /* ── Initialise modem engine ──────────────────────────────────── */
    me_init();

    /* ── Initialise PJSUA ────────────────────────────────────────── */
    pj_status_t status = pjsua_create();
    if (status != PJ_SUCCESS) {
        PJ_LOG(1, ("sip_modem", "pjsua_create failed"));
        me_destroy();
        return 1;
    }

    status = pjmedia_aud_subsys_init(pjsua_get_pool_factory());
    if (status != PJ_SUCCESS) {
        PJ_LOG(2, ("sip_modem", "Audio subsystem init failed (continuing): %d", status));
    } else {
        aud_subsys_inited = PJ_TRUE;
    }

    /* UA config */
    pjsua_config ua_cfg;
    pjsua_config_default(&ua_cfg);
    ua_cfg.cb.on_call_state       = on_call_state;
    ua_cfg.cb.on_call_media_state = on_call_media_state;
    ua_cfg.cb.on_incoming_call    = on_incoming_call;
    ua_cfg.cb.on_stream_created2  = on_stream_created2;
    ua_cfg.cb.on_stream_destroyed = on_stream_destroyed;
    ua_cfg.cb.on_create_media_transport = on_create_media_transport;
    ua_cfg.max_calls              = 1;

    /* Logging */
    pjsua_logging_config log_cfg;
    pjsua_logging_config_default(&log_cfg);
    log_cfg.console_level = 3;
    {
        /* SIP_LOG_LEVEL=5 exposes SIP message traces and spandsp FLOW logs
           without a rebuild — used by the interop debugging workflow. */
        const char *lvl = getenv("SIP_LOG_LEVEL");
        if (lvl && *lvl)
            log_cfg.console_level = atoi(lvl);
    }

    /* Media config — disable all AEC, AGC, NR (modem signals must be clean) */
    pjsua_media_config media_cfg;
    pjsua_media_config_default(&media_cfg);
    media_cfg.clock_rate      = SAMPLE_RATE;
    media_cfg.channel_count   = 1;
    media_cfg.audio_frame_ptime = rtp_ptime;
    /* With 10 ms bridge ticks, send one 80-codeword G.711 frame per packet.
       The default uses the codec's usual two frames per packet. */
    if (rtp_ptime == 10)
        media_cfg.ptime = rtp_ptime;
    media_cfg.enable_ice      = PJ_FALSE;
    media_cfg.ec_tail_len     = 0;      /* No echo cancellation */
    media_cfg.no_vad          = PJ_TRUE; /* No voice activity detection */
    /* For modem pass-through, adaptive jitter buffering can destroy
       phase continuity needed by V.34 training. Keep playout fixed. */
    /* That intent was never what the settings did.  Zero means "default"
       to pjmedia's stream.c, which gave an ADAPTIVE buffer (prefetch 0,
       min 1 frame, max 400 ms) with the default discard algorithm: every
       network arrival spike longer than one frame ran it dry, and the
       frames of fill inserted then were followed by the late audio itself
       -- an insertion, not a loss.  Measured on the RasFinder path
       (2026-09-29): 149 ms arrival gaps with zero packet loss, 160-1440
       samples of inserted silence in most calls that day and in none of
       the 09-28 calls, and V.8 failing with the peer's JM plainly present
       because 20 ms inserted into its V.21 sync broke the framing
       (reference-data/artifacts/rf-0929s-trim-3).  An inserted frame is a permanent
       timing step for every later phase too.  So make playout genuinely
       FIXED: a constant prefetch deep enough to ride out the spikes, and no
       discard, so nothing is ever inserted or deleted while packets keep
       arriving.  ME_JB_MS=0 restores the old configuration. */
    {
        int jb_ms = 200;
        const char *v = getenv("ME_JB_MS");

        if (v && *v)
            jb_ms = atoi(v);
        if (jb_ms > 0) {
            media_cfg.jb_init         = jb_ms;
            media_cfg.jb_min_pre      = jb_ms;
            media_cfg.jb_max_pre      = jb_ms;
            media_cfg.jb_max          = jb_ms + 800;
            media_cfg.jb_discard_algo = PJMEDIA_JB_DISCARD_NONE;
        } else {
            media_cfg.jb_init         = 0;
            media_cfg.jb_min_pre      = 0;
            media_cfg.jb_max_pre      = 0;
            media_cfg.jb_max          = 0;
        }
        PJ_LOG(3, ("sip_modem", "RX jitter buffer: %s %d ms",
                   jb_ms > 0 ? "fixed" : "legacy adaptive", jb_ms));
    }

    status = pjsua_init(&ua_cfg, &log_cfg, &media_cfg);
    if (status != PJ_SUCCESS) {
        PJ_LOG(1, ("sip_modem", "pjsua_init failed"));
        if (aud_subsys_inited)
            pjmedia_aud_subsys_shutdown();
        pjsua_destroy();
        me_destroy();
        return 1;
    }

    /* Memory pool */
    g_pool = pjsua_pool_create("sip_modem", 4000, 4000);

    /* Transport */
    pjsua_transport_config trans_cfg;
    pjsua_transport_config_default(&trans_cfg);
    trans_cfg.port = (unsigned)local_port;
    if (bind_addr) {
        trans_cfg.bound_addr = pj_str((char *)bind_addr);
        PJ_LOG(3, ("sip_modem", "Binding SIP/RTP to local address %s",
                   bind_addr));
    }
    /* RFC 3261 18.1.1: PJSIP switches large requests to TCP (e.g. an
     * authenticated audio+fax INVITE). Without a TCP transport factory it
     * fails with PJSIP_EUNSUPTRANSPORT before reaching the peer. Keep UDP
     * available for ordinary requests; neither choice alters RTP/G.711. */
    const pjsip_transport_type_e sip_transports[] = {
        PJSIP_TRANSPORT_UDP, PJSIP_TRANSPORT_TCP
    };
    for (unsigned i = 0; i < sizeof(sip_transports)/sizeof(sip_transports[0]); ++i) {
        status = pjsua_transport_create(sip_transports[i], &trans_cfg, NULL);
        if (status != PJ_SUCCESS) {
            PJ_LOG(1, ("sip_modem", "%s transport create failed: %d",
                       i ? "TCP" : "UDP", status));
            if (aud_subsys_inited)
                pjmedia_aud_subsys_shutdown();
            pjsua_destroy();
            me_destroy();
            return 1;
        }
    }

    /* No sound device -- audio is handled by our media port, clocked by
       mclock (loop-timed) or the null sound device. */
    status = mclock_install();
    if (status != PJ_SUCCESS)
        PJ_LOG(1, ("sip_modem", "media clock setup failed: %d", status));

    if (ata_server) {
        if (sip_server) { fprintf(stderr, "ATA server cannot use an upstream SIP server\n"); return 2; }
        ata_user = getenv("ATA_TEST_USER"); ata_password = getenv("ATA_TEST_PASSWORD");
        if (ata_password && *ata_password && (!ata_user || !*ata_user)) {
            fprintf(stderr, "ATA_TEST_PASSWORD requires ATA_TEST_USER\n"); return 2;
        }
        pj_str_t realm = pj_str("modem-test");
        pj_create_unique_string(g_pool, &ata_nonce);
        pjsip_auth_srv_init(g_pool, &ata_auth, &realm, ata_lookup, 0);
        status = pjsip_endpt_register_module(pjsua_get_pjsip_endpt(), &ata_module);
        if (status != PJ_SUCCESS) { fprintf(stderr, "ATA registrar initialization failed\n"); return 1; }
    }
    if (voice_mic || voice_speaker) {
        dsvd_audio_t *voice = dsvd_audio_open(pjsua_get_pool_factory(), voice_mic, voice_speaker);

        if (!voice) {
            if (aud_subsys_inited)
                pjmedia_aud_subsys_shutdown();
            pjsua_destroy();
            me_destroy();
            return 2;
        }
        me_set_voice_audio(voice);
    }

    status = pjsua_start();
    if (status != PJ_SUCCESS) {
        PJ_LOG(1, ("sip_modem", "pjsua_start failed"));
        dsvd_audio_close();
        if (aud_subsys_inited)
            pjmedia_aud_subsys_shutdown();
        pjsua_destroy();
        me_destroy();
        return 1;
    }

    status = register_g711_passthrough();
    if (status != PJ_SUCCESS) {
        PJ_LOG(2, ("sip_modem",
                   "G.711 passthrough unavailable; falling back to linear PCM bridge for softmodem debugging"));
    } else {
        PJ_LOG(3, ("sip_modem", "G.711 passthrough enabled"));
    }

    /* Restrict to G.711 */
    restrict_to_g711();

    /* ── Initialise PTY/AT interface after PJSUA media init ─────── */
    di_set_callbacks(on_dial, on_answer, on_hangup, NULL);
    if ((control_link ? di_open_split(control_link, data_link)
                      : di_open(pty_link)) < 0) {
        fprintf(stderr, "Failed to open PTY\n");
        if (aud_subsys_inited)
            pjmedia_aud_subsys_shutdown();
        pjsua_destroy();
        me_destroy();
        return 1;
    }
    di_set_auto_answer(auto_answer);
    mclock_start();
    di_set_connect_timeout(connect_timeout);
    di_load_profile(profile);

    /* ── Optional SIP account registration ──────────────────────── */
    if (sip_server && username) {
        pjsua_acc_config acc_cfg;
        pjsua_acc_config_default(&acc_cfg);

        char id_buf[256], reg_buf[256];
        snprintf(id_buf,  sizeof(id_buf),  "sip:%s@%s", username, sip_server);
        snprintf(reg_buf, sizeof(reg_buf), "sip:%s",     sip_server);

        acc_cfg.id            = pj_str(id_buf);
        /* RFC 3261 sections 10 and 22: registration and request
         * authentication are independent. A diagnostic call must not
         * replace another running line's registered Contact. */
        acc_cfg.reg_uri       = pj_str(no_register ? "" : reg_buf);
        if (bind_addr)
            acc_cfg.rtp_cfg.bound_addr = pj_str((char *)bind_addr);
        acc_cfg.cred_count    = 1;
        acc_cfg.cred_info[0].realm  = pj_str("*");
        acc_cfg.cred_info[0].scheme = pj_str("digest");
        acc_cfg.cred_info[0].username = pj_str((char *)username);
        acc_cfg.cred_info[0].data_type = PJSIP_CRED_DATA_PLAIN_PASSWD;
        acc_cfg.cred_info[0].data      = pj_str((char *)password ? (char *)password : "");
        if (rtp_port > 0) {
            acc_cfg.rtp_cfg.port = (unsigned)rtp_port;
            PJ_LOG(3, ("sip_modem", "RTP media base port: %d", rtp_port));
        }

        status = pjsua_acc_add(&acc_cfg, PJ_TRUE, &g_acc_id);
        if (status != PJ_SUCCESS)
            PJ_LOG(2, ("sip_modem", "Account registration failed (continuing)"));
    } else {
        /* Create a local-only account for peer-to-peer calls */
        pjsua_acc_config acc_cfg;
        pjsua_acc_config_default(&acc_cfg);
        char id_buf[64];
        snprintf(id_buf, sizeof(id_buf), "sip:modem@127.0.0.1:%d", local_port);
        acc_cfg.id = pj_str(id_buf);
        if (bind_addr)
            acc_cfg.rtp_cfg.bound_addr = pj_str((char *)bind_addr);
        if (rtp_port > 0) {
            acc_cfg.rtp_cfg.port = (unsigned)rtp_port;
            PJ_LOG(3, ("sip_modem", "RTP media base port: %d", rtp_port));
        }
        pjsua_acc_add(&acc_cfg, PJ_TRUE, &g_acc_id);
    }

    if (control_link)
        PJ_LOG(3, ("sip_modem", "SIP V.90 modem ready. Control link: %s, data link: %s",
                   control_link, data_link));
    else
        PJ_LOG(3, ("sip_modem", "SIP V.90 modem ready. PTY link: %s", pty_link));
    log_modem_diag_snapshot("startup");

    /* ── Main event loop ─────────────────────────────────────────── */
    gui_start_monitor();
    while (g_running) {
        gui_publish();
        me_state_t state_now;

        /* Poll for PJSIP events (10 ms tick) */
        pjsua_handle_events(10);

        /* Move online serial payload into the modem engine.  The PTY reader
         * owns AT/escape handling; only bytes exposed by di_read_data() are
         * connection payload. */
        (void) me_pump_dte();

        state_now = me_get_state();
        if (state_now != g_last_logged_me_state) {
            g_last_logged_me_state = state_now;
            log_modem_diag_snapshot("state-change");
        }
        if ((g_media_connected ? 1 : 0) != g_last_logged_media_connected) {
            g_last_logged_media_connected = g_media_connected ? 1 : 0;
            log_modem_diag_snapshot(g_media_connected ? "media-up" : "media-down");
            if (!g_media_connected)
                me_line_busy_mark(g_line_index, false);
            if (!g_media_connected)
                me_flush_g711_taps();   /* off the media clock; see header */
            if (!g_media_connected)
                me_flush_io_schedule();
        }

        /* ── ATA / S0, posted from whichever thread raised it ── */
        if (g_answer_requested) {
            g_answer_requested = 0;
            answer_ringing_call();
        }

        /* ── Ring timer: RING to the DTE every interval.  The interpreter
         * answers when its ring count reaches S0 (or the DTE sends ATA); it
         * used to be answered here after two rings whatever S0 said, and ATA
         * could never answer a ringing call at all. ── */
        if (g_ringing_call != PJSUA_INVALID_ID) {
            pj_time_val now;
            pj_gettimeofday(&now);
            long elapsed_ms = (now.sec - g_last_ring_time.sec) * 1000
                            + (now.msec - g_last_ring_time.msec);

            if (elapsed_ms >= RING_INTERVAL_MS) {
                g_ring_count++;
                g_last_ring_time = now;
                PJ_LOG(3, ("sip_modem", "RING %d", g_ring_count));
                di_on_ring();
            }
        }

        /* Answering a call can synchronously activate media and move the
         * modem engine from a previous HANGUP state into V8.  Do not act on
         * the snapshot taken before pjsua_call_answer(), or the newly
         * answered call is torn down immediately by the HANGUP check below. */
        state_now = me_get_state();

        /* Check if ATD has put us into DIALING state */
        if (state_now == ME_DIALING && g_call_id == PJSUA_INVALID_ID) {
            const char *uri = me_get_dial_uri();
            if (uri && uri[0]) {
                char dial_uri[512];
                const char *resolved_uri = uri;

                /* Hayes dial strings are normally numeric and SpanDSP's AT
                 * parser deliberately rejects SIP punctuation. Resolve a DTE
                 * number against --sip-server while still accepting a full
                 * URI from non-AT callers of me_dial(). */
                if (strncmp(uri, "sip:", 4) != 0 && sip_server && sip_server[0]) {
                    char digits[256];
                    size_t nd = 0;

                    /* V.250 6.3.1.2's comma is a pause in a dial string, which a
                     * SIP call has no use for; left in, it reached the INVITE as
                     * part of the user name. */
                    for (const char *c = uri; *c && nd + 1 < sizeof(digits); c++)
                        if (*c != ',')
                            digits[nd++] = *c;
                    digits[nd] = '\0';
                    snprintf(dial_uri, sizeof(dial_uri), "sip:%s@%s", digits, sip_server);
                    resolved_uri = dial_uri;
                }
                pj_str_t dst = pj_str((char *)resolved_uri);
                pjsua_call_setting opt;
                pjsua_call_setting_default(&opt);
                apply_bearer_codecs();
                status = pjsua_call_make_call(g_acc_id, &dst, &opt,
                                              NULL, NULL, &g_call_id);
                if (status != PJ_SUCCESS) {
                    PJ_LOG(2, ("sip_modem", "Call to %s failed", resolved_uri));
                    /* No INVITE left: report it now (NO DIALTONE / NO CARRIER).
                     * me_hangup() here left the engine in ME_HANGUP with no call
                     * to clear, which the loop below never left, so every later
                     * ATD was ignored. */
                    me_on_sip_disconnected_status(0);
                } else {
                    PJ_LOG(3, ("sip_modem", "Outgoing call to %s", resolved_uri));
                }
            }
        }

        /* Drop a call whose RTP has stopped.  Without this, a peer that
         * disappears without a BYE (the soak rig kills slmodemd outright)
         * leaves the single call slot occupied for the life of the process
         * and every later INVITE is refused with "too many calls". */
        if (g_call_id != PJSUA_INVALID_ID && g_media_connected) {
            me_diag_snapshot_t rtp_snap;
            pj_time_val rtp_now;

            me_get_diag_snapshot(&rtp_snap);
            pj_gettimeofday(&rtp_now);
            if (rtp_snap.g711_rx_octets != g_last_rtp_rx_octets) {
                g_last_rtp_rx_octets = rtp_snap.g711_rx_octets;
                g_last_rtp_rx_time = rtp_now;
            } else if (g_last_rtp_rx_time.sec != 0
                       && rtp_now.sec - g_last_rtp_rx_time.sec
                            >= RTP_IDLE_HANGUP_SEC) {
                PJ_LOG(2, ("sip_modem",
                           "No RTP for %d s; hanging up the stalled call",
                           RTP_IDLE_HANGUP_SEC));
                sip_hangup(g_call_id);
                g_last_rtp_rx_time.sec = 0;
            }
        } else {
            g_last_rtp_rx_time.sec = 0;
            g_last_rtp_rx_octets = 0;
        }

        /* --exit-after-call: once a call has had media and everything is
         * back to idle, leave; the supervisor starts a fresh worker. */
        if (g_media_connected)
            g_had_call = true;
        if (g_exit_after_call && g_had_call && g_call_id == PJSUA_INVALID_ID
            && g_ringing_call == PJSUA_INVALID_ID && g_waiting_call == PJSUA_INVALID_ID
            && me_get_state() == ME_IDLE) {
            PJ_LOG(3, ("sip_modem", "Call over; exiting for a fresh worker (--exit-after-call)"));
            g_running = 0;
        }

        /* Check if the modem engine requested a hang-up */
        if (state_now == ME_HANGUP && g_call_id != PJSUA_INVALID_ID) {
            sip_hangup(g_call_id);
            /* on_call_state DISCONNECTED will clean up */
        } else if (state_now == ME_HANGUP) {
            /* A hang-up with no SIP call to clear (ATH or an abort while the
             * dial was still queued): nothing will call back, so return the
             * engine to idle here. */
            me_on_sip_disconnected();
        }
    }

    /* ── Shutdown ─────────────────────────────────────────────────── */
    PJ_LOG(3, ("sip_modem", "Shutting down..."));

    if (g_call_id != PJSUA_INVALID_ID)
        sip_hangup(g_call_id);

    pjsua_handle_events(200); /* flush pending events */
    mclock_stop();
    /* The audio subsystem was initialized with PJSUA's pool factory.
     * Destroy its CoreAudio factories before pjsua_destroy() invalidates
     * that factory and the mutexes allocated from it.  The error paths above
     * use the same ordering. */
    dsvd_audio_close();
    if (aud_subsys_inited)
        pjmedia_aud_subsys_shutdown();
    pjsua_destroy();

    if (gui_socket >= 0) close(gui_socket);
    di_close();
    me_destroy();

    return 0;
}
