/*
 * data_interface.c — PTY virtual serial port(s) and AT command interpreter
 *
 * Mode A (classic): one PTY carries AT commands and data inline. In online
 * data mode a "+++" sequence with 1 s guard times (TIES) escapes back to
 * command mode; ATO resumes the data connection.
 *
 * Mode B (split): a control PTY that always speaks AT — commands work
 * mid-call and unsolicited result codes (RING, CONNECT, NO CARRIER) appear
 * here — plus a separate data PTY carrying only connection payload.
 *
 * SpanDSP's at_state_t handles the Hayes AT command set:
 *   ATZ, ATE, ATH, ATD, ATA, ATQ, ATV, ATS, ATO, AT+FCLASS, AT&F, etc.
 *
 * PTY limitation: pseudo-terminals carry no modem-control lines, so DCD/DTR
 * semantics are emulated only as result codes and hangup on close. Dial-in
 * software must treat the port as CLOCAL.
 */

#include "data_interface.h"
#include "modem_engine.h"
#include "fax_class2.h"
#include "at_ms.h"
#include "v250_ctl.h"
#include "at_test.h"
#include "at_help.h"
#include "line_monitor.h"
#include "profile_file.h"
#include "build_version.h"

#include <spandsp.h>
#include <spandsp/private/logging.h>
#include <spandsp/private/at_interpreter.h>

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <pthread.h>
#include <time.h>
#include <sys/ioctl.h>
#include <poll.h>
#if defined(__APPLE__)
#include <util.h>   /* openpty() on macOS */
#elif defined(__linux__)
#include <pty.h>    /* openpty() on Linux */
#endif
#include <termios.h>

/* ------------------------------------------------------------------ */
/* Ring buffer for upstream data (PTY → modem engine)                 */
/* ------------------------------------------------------------------ */

#define RING_SIZE 8192

typedef struct {
    uint8_t  buf[RING_SIZE];
    volatile int head;  /* write pointer */
    volatile int tail;  /* read pointer  */
    pthread_mutex_t mtx;
} ring_t;

static void ring_init(ring_t *r) {
    r->head = r->tail = 0;
    pthread_mutex_init(&r->mtx, NULL);
}

static int ring_write(ring_t *r, const uint8_t *data, int len) {
    pthread_mutex_lock(&r->mtx);
    int written = 0;
    for (int i = 0; i < len; i++) {
        int next = (r->head + 1) % RING_SIZE;
        if (next == r->tail) break; /* full */
        r->buf[r->head] = data[i];
        r->head = next;
        written++;
    }
    pthread_mutex_unlock(&r->mtx);
    return written;
}

static int ring_space(ring_t *r) {
    pthread_mutex_lock(&r->mtx);
    int used = (r->head - r->tail + RING_SIZE) % RING_SIZE;
    pthread_mutex_unlock(&r->mtx);
    return RING_SIZE - 1 - used;
}

static int ring_read(ring_t *r, uint8_t *buf, int max) {
    pthread_mutex_lock(&r->mtx);
    int n = 0;
    while (n < max && r->tail != r->head) {
        buf[n++] = r->buf[r->tail];
        r->tail = (r->tail + 1) % RING_SIZE;
    }
    pthread_mutex_unlock(&r->mtx);
    return n;
}

/* Peek/consume keeps local-loop output queued across a short PTY write. */
static int ring_peek(ring_t *r, uint8_t *buf, int max)
{
    pthread_mutex_lock(&r->mtx);
    int pos=r->tail,n=0;
    while(n<max && pos!=r->head) {buf[n++]=r->buf[pos];pos=(pos+1)%RING_SIZE;}
    pthread_mutex_unlock(&r->mtx);
    return n;
}
static void ring_consume(ring_t *r, int n)
{
    pthread_mutex_lock(&r->mtx);
    r->tail=(r->tail+n)%RING_SIZE;
    pthread_mutex_unlock(&r->mtx);
}
static void ring_clear(ring_t *r)
{
    pthread_mutex_lock(&r->mtx);
    r->head=r->tail=0;
    pthread_mutex_unlock(&r->mtx);
}

/* ------------------------------------------------------------------ */
/* Module state                                                        */
/* ------------------------------------------------------------------ */

typedef struct {
    int  master_fd;
    int  slave_hold_fd;     /* kept open so the raw termios survives */
    char slave_name[256];
    char symlink_path[256];
} di_pty_t;

static di_pty_t     ctrl_pty  = { .master_fd = -1, .slave_hold_fd = -1 };
static di_pty_t     data_pty  = { .master_fd = -1, .slave_hold_fd = -1 };

/* Defined with the other PTY helpers below; used by the reader thread. */
static void di_pty_dte_attached(di_pty_t *p);
static void di_pty_rehold(di_pty_t *p);
static int          split_mode = 0;

/*
 * The AT interpreter is SpanDSP's T.31 fax modem (T.31 8.2/8.3), whose own
 * at_state_t carries the Hayes command set.  Running it here rather than a
 * bare at_init() is what makes the +F command set work: the class 1 action
 * commands (+FTM/+FRM/+FTH/+FRH/+FTS/+FRS) are dispatched by
 * process_class1_cmd() to a class 1 handler, and T.31 supplies one along with
 * the V.21/V.27ter/V.29/V.17 fax datapumps it drives.  With no such handler
 * every one of those commands answers ERROR.
 *
 * AT+FCLASS=0 leaves the data path exactly as before -- T.31 is then only an
 * AT parser and the engine owns the audio.  A non-zero FCLASS makes the fax
 * datapumps the audio path instead; see di_fax_active().
 */
static t31_state_t *t31        = NULL;
static at_state_t  *at         = NULL;
/* T.31 owns both the DTE command parser and the fax datapumps.  The PTY
 * reader issues +F commands while the RTP media callbacks call t31_rx/tx;
 * SpanDSP's state machine is not re-entrant across that boundary. */
static pthread_mutex_t t31_mtx = PTHREAD_MUTEX_INITIALIZER;
static int          di_mode    = 0; /* Mode A: 0=command, 1=online data */
static volatile int connected  = 0; /* carrier is up */
/* The DTE ended this call itself (ATH): its teardown is answered by OK, so the
 * engine's later report that the call is gone must not add a NO CARRIER. */
static volatile int local_hangup = 0;
/* ATD/ATA issued, not yet CONNECTed or ended: V.250 5.6.1 lets the DTE abort
 * it with any character, S7 (6.3.10) bounds it, and ATH ends it. */
static volatile int call_pending = 0;
static int64_t      call_pending_ms;
static volatile int running    = 0;
static pthread_t    reader_tid;
static ring_t       upstream_ring;
static ring_t       local_loop_ring;
static at_test_t    diagnostics;
/* Leaf lock: t31_mtx or g_state_mtx may be above it. Never call the engine,
 * T.31 or a blocking PTY writer while holding it. Ring locks are below it. */
static pthread_mutex_t test_mtx=PTHREAD_MUTEX_INITIALIZER;
static int test_rate=9600;
static int64_t test_last_ms;
static uint64_t test_bit_fraction;


/* AT+MS: the engine owns the modulation offer, the rates live here. */
static di_ms_set_cb_t   ms_set_cb;
static di_ms_limits_cb_t ms_limits_cb;

void di_set_modulation_limits_op(di_ms_limits_cb_t cb)
{
    ms_limits_cb = cb;
}

/* A +MS setting to the engine: mode, automode and, where the engine takes
 * them, the 6.4.1 rate bounds (tx then rx, this DCE's side). */
static int ms_apply(const char *mode, const at_ms_settings_t *ms)
{
    if (ms_limits_cb)
        return ms_limits_cb(mode, ms->automode != 0, ms->min_tx_rate, ms->max_tx_rate,
                            ms->min_rx_rate, ms->max_rx_rate);
    return ms_set_cb(mode, ms->automode != 0);
}
static di_ms_get_cb_t   ms_get_cb;
static di_ms_reset_cb_t ms_reset_cb;
/* What the last accepted AT+MS said, so +MS? can report the carrier name and
 * rates as given (V32B, not the V.22bis offer it maps to).  Reported only
 * while the engine still holds the mode it mapped to. */
static at_ms_settings_t ms_cur;
static bool             ms_cur_valid;

/* V.250 +MR/+ES/+ER/+DS/+DR.  Written by the AT interpreter (under t31_mtx),
 * read by the engine thread when it sets up a call, so it has a leaf lock of
 * its own: nothing is called while holding it. */
static v250_ctl_t        v250;
static pthread_mutex_t   v250_mtx = PTHREAD_MUTEX_INITIALIZER;
static di_connect_info_cb_t connect_info_cb;

/* ATI6/ATI11: the current or last call, as a DTE asks about it after NO
 * CARRIER.  Under test_mtx -- a leaf the AT path already takes, and the lock
 * di_read_data()/di_write_data() hold when they count the octets. */
typedef struct {
    bool valid;             /* a call has connected or failed since power-on */
    bool active;
    bool failed;            /* it ended before CONNECT */
    bool originate;
    bool fax;
    int64_t start_ms;
    int64_t end_ms;
    int rate;               /* the CONNECT rate */
    char carrier[16];
    char ec[8];
    int tx_rate;
    int rx_rate;
    int dc_scheme;
    bool dc_tx;
    bool dc_rx;
    uint64_t to_line;       /* DTE octets handed to the engine */
    uint64_t to_dte;        /* line octets delivered to the DTE */
    char cause[64];
    char state[16];         /* live: "data", "retraining" */
    int64_t updated_ms;     /* last engine push */
    char detail[1024];      /* the engine's ATI11 text */
} di_link_t;
static di_link_t link_now;
static bool link_next_originate;
static di_link_detail_cb_t link_detail_cb;
/* at_interpreter.c's private NO_RESULT_CODES (ATQ1). */
#define DI_NO_RESULT_CODES 3

/*
 * Class 2.0 (T.32) line assembly.  T.31 does its own line buffering, but in
 * class 2.0 the +F commands are ours, so a line has to be complete before it
 * can be offered to fax_class2.c -- and what is not a +F command goes on to
 * the T.31 interpreter, which owns the S registers, echo and result codes.
 */
#define FC2_LINE_MAX 512
static char fc2_line[FC2_LINE_MAX];
static int  fc2_line_len;

/* TIES escape state (Mode A online data mode) */
#define ESCAPE_GUARD_MS 1000
static int      esc_count = 0;
static int64_t  last_data_byte_ms = 0;

/* Callbacks registered by the modem engine */
static di_dial_cb_t   dial_cb   = NULL;
static di_dial_plan_cb_t dial_plan_cb;
static char physical_dial_plan[104];
static di_answer_cb_t answer_cb = NULL;
static di_hangup_cb_t hangup_cb = NULL;
static void          *cb_user_data = NULL;

/*
 * Lock order: g_state_mtx (modem_engine.c) before t31_mtx.  The media thread
 * takes t31_mtx under g_state_mtx (di_fax_active(), di_fax_rx/tx, the
 * di_fax_v34hdx_* calls), so nothing may take g_state_mtx while t31_mtx is
 * held.  The engine's dial and hangup do (me_dial(), me_hangup()), and the AT
 * interpreter asks for them, and for answer, from inside t31_at_rx(), under
 * t31_mtx (V.250 6.3.1 D, 6.3.5 A, 6.3.6 H).  An ATH on a V.34 data call
 * deadlocked that way against the T.30 Annex F control-channel check in
 * me_rx_audio().
 *
 * So while the PTY thread is inside the interpreter (at_from_pty, under
 * t31_mtx), the handler queues these engine calls and the PTY thread makes
 * them, in order, once it has released t31_mtx: dte_at_rx_done().  The DCE
 * state the handler keeps (call_pending, local_hangup, the ATI record)
 * still changes inside the command, so the result code is the same.  The
 * interpreter's other callers (S0 auto-answer from di_on_ring(), a remote
 * teardown reported as HANGUP) keep calling straight through, as before.
 * fax_class2.c drops fc2_mtx around the same calls for the same reason.
 */
typedef enum { DTE_CALL_DIAL, DTE_CALL_ANSWER, DTE_CALL_HANGUP } dte_call_op_t;
typedef struct {
    dte_call_op_t op;
    char number[256];
} dte_call_t;
static int        at_from_pty;     /* under t31_mtx */
static dte_call_t dte_calls[4];    /* under t31_mtx */
static int        dte_call_count;  /* under t31_mtx */

static void dte_engine_call_now(dte_call_op_t op, const char *number)
{
    switch (op) {
    case DTE_CALL_DIAL:   if (dial_cb) dial_cb(number, cb_user_data); break;
    case DTE_CALL_ANSWER: if (answer_cb) answer_cb(cb_user_data); break;
    case DTE_CALL_HANGUP: if (hangup_cb) hangup_cb(cb_user_data); break;
    }
}

/* From the AT handler: make the engine call now, or queue it if the PTY
 * thread holds t31_mtx around the interpreter. */
static void dte_engine_call(dte_call_op_t op, const char *number)
{
    if (at_from_pty && dte_call_count < (int)(sizeof(dte_calls) / sizeof(dte_calls[0]))) {
        dte_calls[dte_call_count].op = op;
        snprintf(dte_calls[dte_call_count].number, sizeof(dte_calls[0].number),
                 "%s", number ? number : "");
        dte_call_count++;
        return;
    }
    dte_engine_call_now(op, number);
}

/* The PTY thread's t31_at_rx(): caller holds t31_mtx, and calls
 * dte_at_rx_done() once it has released it. */
static void dte_at_rx(const char *buf, int n)
{
    at_from_pty = 1;
    t31_at_rx(t31, buf, n);
    at_from_pty = 0;
}

/* t31_mtx released: the engine calls the command line asked for. */
static void dte_at_rx_done(void)
{
    dte_call_t calls[sizeof(dte_calls) / sizeof(dte_calls[0])];
    int count;

    pthread_mutex_lock(&t31_mtx);
    count = dte_call_count;
    memcpy(calls, dte_calls, sizeof(calls));
    dte_call_count = 0;
    pthread_mutex_unlock(&t31_mtx);
    for (int i = 0; i < count; i++)
        dte_engine_call_now(calls[i].op, calls[i].number);
}

static int64_t now_ms(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t) ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int data_port_active(void)
{
    if (split_mode)
        return connected;
    return di_mode == 1;
}

static int data_master_fd(void)
{
    return split_mode ? data_pty.master_fd : ctrl_pty.master_fd;
}

static void diagnostic_reset(bool power_on)
{
    pthread_mutex_lock(&test_mtx);
    if(power_on)at_test_reset(&diagnostics);
    else at_test_disconnect(&diagnostics);
    ring_clear(&local_loop_ring);
    test_bit_fraction=0;
    test_last_ms=now_ms();
    pthread_mutex_unlock(&test_mtx);
}

/* Common payload seam, after escape handling in Mode A. +TLDL is V.250
 * 6.7.2.13's DTE->DTE loop; it must never send these bytes to the peer. */
static void dte_payload(const uint8_t *buf,int n)
{
    pthread_mutex_lock(&test_mtx);
    if(connected && !local_hangup) {
        if(diagnostics.local_loop) {
            if(!diagnostics.type)ring_write(&local_loop_ring,buf,n);
        } else ring_write(&upstream_ring,buf,n);
    }
    pthread_mutex_unlock(&test_mtx);
}

static bool payload_has_room(int n)
{
    pthread_mutex_lock(&test_mtx);
    bool room=diagnostics.local_loop
        ? diagnostics.type || ring_space(&local_loop_ring)>=n
        : ring_space(&upstream_ring)>=n;
    pthread_mutex_unlock(&test_mtx);
    return room;
}

static void diagnostic_poll(void)
{
    uint8_t buf[256];
    int64_t now=now_ms();
    pthread_mutex_lock(&test_mtx);
    int64_t elapsed=now-test_last_ms;
    test_last_ms=now;
    /* This is a software interface-loop clock. No PCM stream accounting is
     * changed. Don't invent hours of checked bits after machine suspension. */
    if(elapsed>1000)elapsed=1000;
    if(elapsed>0 && diagnostics.type) {
        test_bit_fraction+=(uint64_t)elapsed*(unsigned)test_rate;
        at_test_clock_local(&diagnostics,test_bit_fraction/1000);
        test_bit_fraction%=1000;
    }
    if(diagnostics.local_loop && !diagnostics.type && data_port_active()) {
        int n=ring_peek(&local_loop_ring,buf,sizeof(buf));
        if(n>0) {
            int written=(int)write(data_master_fd(),buf,(size_t)n);
            if(written>0)ring_consume(&local_loop_ring,written);
        }
    }
    pthread_mutex_unlock(&test_mtx);
}

/* ------------------------------------------------------------------ */
/* SpanDSP AT callbacks                                               */
/* ------------------------------------------------------------------ */

/* Command-state text to the DTE.  The master is non-blocking and a pty holds
 * about 1 KB, so a plain write() of a long response kept the first kilobyte
 * and dropped the rest: AT+MS$'s help (1.6 KB) arrived cut off mid-table and
 * at_ms_test failed on it.  Wait for the DTE to read, bounded so a DTE that
 * never reads cannot stall the reader thread for long. */
static void ctrl_write(const void *buf, size_t len)
{
    const uint8_t *p = buf;
    int waited_ms = 0;

    while (len > 0 && ctrl_pty.master_fd >= 0) {
        ssize_t n = write(ctrl_pty.master_fd, p, len);

        if (n > 0) {
            p += n;
            len -= (size_t) n;
            continue;
        }
        if (n < 0 && errno == EINTR)
            continue;
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
            return;
        if (waited_ms >= 500)
            return;
        {
            struct pollfd pfd = { .fd = ctrl_pty.master_fd, .events = POLLOUT };

            poll(&pfd, 1, 20);
        }
        waited_ms += 20;
    }
}

/* Called by SpanDSP to write response text back to the terminal */
/* Set while a stored profile is replayed into the interpreter at power-on:
 * its OKs are not the DTE's business. */
static int profile_quiet = 0;

static void replay_capture(const uint8_t *buf, size_t len);

static int at_tx_handler(void *user_data,
                         const uint8_t *buf, size_t len)
{
    (void)user_data;
    if (profile_quiet) {
        replay_capture(buf, len);
        return 0;
    }
    ctrl_write(buf, len);
    return 0;
}

/*
 * Called by SpanDSP when an AT command requires modem action.
 * op  — one of the AT_MODEM_CONTROL_* enum values
 * num — dial string (for CALL), or NULL
 */
/* V.250 6.4.1 +MS.  args is the text after "+MS", or NULL for ATZ/AT&F.
 * Runs inside the AT interpreter, so at_put_response() lands before the
 * final OK.  Returns <0 for ERROR. */
/* What +MS? reports: the last AT+MS as given while the engine still holds
 * the mode it mapped to, otherwise the engine's mode with no rate limits. */
static void plus_ms_current(at_ms_settings_t *ms)
{
    char mode[16];
    bool automode;
    const char *carrier;
    const char *want;

    ms_get_cb(mode, sizeof(mode), &automode);
    want = ms_cur_valid ? at_ms_settings_to_mode(&ms_cur) : NULL;
    if (want && !strcmp(want, mode) && (ms_cur.automode != 0) == automode) {
        *ms = ms_cur;
        return;
    }
    memset(ms, 0, sizeof(*ms));
    carrier = at_ms_mode_to_carrier(mode);
    snprintf(ms->carrier, sizeof(ms->carrier), "%s", carrier ? carrier : "V90");
    ms->automode = automode ? 1 : 0;
}

static int handle_plus_ms(const char *args)
{
    at_ms_settings_t ms;
    char buf[4096];
    const char *want;

    if (!args) {
        /* ATZ / AT&F: the whole V.250 profile this module owns goes back to its
         * defaults, whether or not an engine has registered +MS. */
        pthread_mutex_lock(&v250_mtx);
        v250_ctl_reset(&v250);
        pthread_mutex_unlock(&v250_mtx);
        if (ms_reset_cb)
            ms_reset_cb();
        ms_cur_valid = false;
        return 0;
    }
    if (!ms_set_cb || !ms_get_cb || !ms_reset_cb)
        return -1;
    switch (at_ms_parse(args, &ms)) {
    case AT_MS_SET:
        want = at_ms_settings_to_mode(&ms);
        if (!want || ms_apply(want, &ms) < 0)
            return -1;
        ms_cur = ms;
        ms_cur_valid = true;
        return 0;
    case AT_MS_READ:
        plus_ms_current(&ms);
        at_ms_format_read(&ms, buf, sizeof(buf));
        at_put_response(at, buf);
        return 0;
    case AT_MS_TEST:
        at_ms_format_test(buf, sizeof(buf));
        at_put_response(at, buf);
        return 0;
    case AT_MS_HELP:
        plus_ms_current(&ms);
        at_ms_format_help(&ms, buf, sizeof(buf));
        at_put_response(at, buf);
        return 0;
    default:
        return -1;
    }
}

/* V.250 6.4.3, 6.5.1, 6.5.5, 6.6.1, 6.6.3: see v250_ctl.c. */
static di_pmhr_cb_t pmhr_cb;

void di_set_pmhr_cb(di_pmhr_cb_t cb)
{
    pmhr_cb = cb;
}

/* V.250 6.8.4: "+PMHR: <value>", delayed until the far end has answered. */
void di_report_pmhr(int value)
{
    char line[32];
    int n;

    if (!at)
        return;
    n = snprintf(line, sizeof(line), "%s+PMHR: %d\r\n", at->p.verbose ? "\r\n" : "", value);
    ctrl_write(line, (size_t) n);
}

static di_break_cb_t break_cb;
void di_set_break_cb(di_break_cb_t cb) { break_cb = cb; }
static di_loop3_cb_t loop3_cb;
void di_set_loop3_cb(di_loop3_cb_t cb) { loop3_cb = cb; }

static int handle_v250_parameter(const char *text)
{
    char info[160];
    v250_ctl_result_t r;

    /* 6.8.4: "ERROR if Modem on Hold is not enabled or if the DCE is in an
     * idle condition"; otherwise OK now and +PMHR: <value> once answered.
     * The engine checks both without taking its lock (this path holds
     * t31_mtx and must not). */
    if (!strcasecmp(text, "PMHR"))
        return pmhr_cb && pmhr_cb() >= 0 ? 0 : -1;

    /* Hayes/Courier \B<n>: break of n x 100 ms to the far end.  ERROR where
     * the framing has no break (V.34/V.90 datapumps, CLEAR). */
    if (text[0] == '\\' && (text[1] == 'B' || text[1] == 'b'))
        return break_cb && break_cb(atoi(text + 2) * 100) == 0 ? 0 : -1;

    /* AT&T0 ends and AT&T3 starts V.54 loop 3.  The other &T values are
     * analogue loops and remote requests, which this DCE does not have. */
    if (text[0] == '&' && (text[1] == 'T' || text[1] == 't')) {
        int v = text[2] ? atoi(text + 2) : 0;

        if ((v != 0 && v != 3) || !loop3_cb)
            return -1;
        return loop3_cb(v == 3) == 0 ? 0 : -1;
    }

    pthread_mutex_lock(&v250_mtx);
    info[0] = '\0';
    if (text[0] == '&' || text[0] == '\\' || text[0] == '%')
        r = v250_ctl_alias(&v250, text);    /* Courier/Rockwell spelling */
    else
        r = v250_ctl_command(&v250, text, info, sizeof(info));
    pthread_mutex_unlock(&v250_mtx);
    if (r != V250_CTL_OK)
        return -1;
    if (info[0])
        at_put_response(at, info);
    return 0;
}

void di_get_v250_settings(v250_ctl_t *out)
{
    pthread_mutex_lock(&v250_mtx);
    *out = v250;
    pthread_mutex_unlock(&v250_mtx);
}

void di_set_connect_info_cb(di_connect_info_cb_t cb)
{
    connect_info_cb = cb;
}

void di_set_modulation_ops(di_ms_set_cb_t set, di_ms_get_cb_t get,
                           di_ms_reset_cb_t reset)
{
    ms_set_cb = set;
    ms_get_cb = get;
    ms_reset_cb = reset;
}

static int handle_diagnostic(const char *command)
{
    char response[256];
    bool online=connected && at && at->fclass_mode==0 && !fc2_active()
        && at->at_rx_mode==AT_MODE_OFFHOOK_COMMAND;
    if(!command)return -1;
    pthread_mutex_lock(&test_mtx);
    bool was_loop=diagnostics.local_loop;
    int result=at_test_command(&diagnostics,command,online,response,sizeof(response));
    if(result==0) {
        /* Entering/stopping a loop cannot leak test bytes into later calls.
         * Starting a BERT discards pending local echo, per 6.7.2.13. */
        bool bert_action=!strncmp(command,"+TTER=",6) && command[6]!='?';
        if(was_loop!=diagnostics.local_loop || bert_action) {
            ring_clear(&local_loop_ring);
            test_last_ms=now_ms();test_bit_fraction=0;
        }
    }
    pthread_mutex_unlock(&test_mtx);
    if(result==0 && response[0])at_put_response(at,response);
    return result;
}

/* ------------------------------------------------------------------ */
/* "$" help and ATI pages                                              */
/* ------------------------------------------------------------------ */

void di_update_link(const v250_connect_report_t *rep, const char *detail, const char *state)
{
    pthread_mutex_lock(&test_mtx);
    if (link_now.active && !link_now.fax) {
        if (rep) {
            if (rep->carrier)
                snprintf(link_now.carrier, sizeof(link_now.carrier), "%s", rep->carrier);
            snprintf(link_now.ec, sizeof(link_now.ec), "%s", rep->ec ? rep->ec : "NONE");
            if (rep->tx_rate > 0) {
                link_now.tx_rate = rep->tx_rate;
                link_now.rx_rate = rep->rx_rate;
            }
            link_now.dc_scheme = rep->dc_scheme;
            link_now.dc_tx = rep->dc_tx;
            link_now.dc_rx = rep->dc_rx;
        }
        if (detail)
            snprintf(link_now.detail, sizeof(link_now.detail), "%s", detail);
        if (state)
            snprintf(link_now.state, sizeof(link_now.state), "%s", state);
        link_now.updated_ms = now_ms();
    }
    pthread_mutex_unlock(&test_mtx);
}

/* The engine's capture modes hold a call that will never CONNECT on purpose
 * (a sounder, a voice capture, a Phase 3 or V.8 failure kept up for the
 * taps); S7 would end them at 60 s, so it stands down while one is set. */
static bool measurement_hold(void)
{
    static int cached = -1;

    if (cached < 0) {
        static const char *const vars[] = {
            "ME_SOUNDER", "ME_VOICE_CAPTURE_HOLD", "ME_V90_ANALOGUE_HOLD",
            "ME_V90_V8_FAIL_HOLD", "ME_DATA_HOLD"
        };

        cached = 0;
        for (size_t i = 0; i < sizeof(vars) / sizeof(vars[0]); i++) {
            const char *v = getenv(vars[i]);

            if (v && v[0] && strcmp(v, "0") != 0)
                cached = 1;
        }
    }
    return cached == 1;
}

/* A call that ended before CONNECT, for ATI6. */
static void link_record_failure(const char *cause, int originate)
{
    pthread_mutex_lock(&test_mtx);
    memset(&link_now, 0, sizeof(link_now));
    link_now.valid = true;
    link_now.failed = true;
    link_now.originate = originate >= 0 ? originate != 0 : link_next_originate;
    link_now.start_ms = link_now.end_ms = now_ms();
    snprintf(link_now.carrier, sizeof(link_now.carrier), "-");
    snprintf(link_now.ec, sizeof(link_now.ec), "NONE");
    snprintf(link_now.cause, sizeof(link_now.cause), "%s", cause);
    pthread_mutex_unlock(&test_mtx);
}

/* End a dial or answer that has not CONNECTed (5.6.1 abort, S7 timeout) and
 * give the DTE its final result code. */
static void abort_pending_call(int code, const char *cause)
{
    if (!call_pending)
        return;
    call_pending = 0;
    link_record_failure(cause, -1);
    local_hangup = 1;
    if (hangup_cb)
        hangup_cb(cb_user_data);
    pthread_mutex_lock(&t31_mtx);
    at_set_at_rx_mode(at, AT_MODE_ONHOOK_COMMAND);
    at_put_response_code(at, code);
    pthread_mutex_unlock(&t31_mtx);
}

void di_on_call_failed(int sip_status)
{
    int x = at ? at->result_code_mode : 4;
    int code = AT_RESPONSE_CODE_NO_CARRIER;
    char cause[64];

    call_pending = 0;
    if (local_hangup) {
        /* The DTE ended it (ATH, abort, S7); its result code is given. */
        local_hangup = 0;
        return;
    }
    connected = 0;
    if (sip_status == 486 || sip_status == 600) {
        snprintf(cause, sizeof(cause), "Busy (SIP %d)", sip_status);
        if (x >= 3)
            code = AT_RESPONSE_CODE_BUSY;
    } else if (sip_status == 0 || sip_status == 500 || sip_status == 502
               || sip_status == 503 || sip_status == 504) {
        /* The network would not take the call: the nearest thing a SIP
         * line has to no dial tone. */
        snprintf(cause, sizeof(cause), "Network unavailable (SIP %d)", sip_status);
        if (x == 2 || x == 4)
            code = AT_RESPONSE_CODE_NO_DIALTONE;
    } else if (sip_status == 408 || sip_status == 480 || sip_status == 487) {
        snprintf(cause, sizeof(cause), "No answer (SIP %d)", sip_status);
        /* Table 8: NO ANSWER belongs to the @ modifier. */
        if (at && at->silent_dial)
            code = AT_RESPONSE_CODE_NO_ANSWER;
    } else if (sip_status > 0) {
        snprintf(cause, sizeof(cause), "Call rejected (SIP %d)", sip_status);
    } else {
        snprintf(cause, sizeof(cause), "Call not completed");
    }
    link_record_failure(cause, 1);
    if (fc2_active()) {
        fc2_on_disconnected();
        return;
    }
    pthread_mutex_lock(&t31_mtx);
    at_set_at_rx_mode(at, AT_MODE_ONHOOK_COMMAND);
    at_put_response_code(at, code);
    pthread_mutex_unlock(&t31_mtx);
}

/* Power-on: ATI6/ATI11 have no call to report until one connects. */
static void profile_forget(void);

static void link_reset(void)
{
    /* Power-on: no ATH is owed its OK instead of NO CARRIER. */
    local_hangup = 0;
    profile_forget();
    pthread_mutex_lock(&test_mtx);
    memset(&link_now, 0, sizeof(link_now));
    link_next_originate = false;
    pthread_mutex_unlock(&test_mtx);
}

/* ------------------------------------------------------------------ */
/* Stored profiles: &Wn, Zn, &Yn, --profile                            */
/* ------------------------------------------------------------------ */

/* Hayes: two stored profiles, 0 and 1.  The file syntax carries ten. */
#define DI_PROFILES 2

/* What &Wn keeps and Zn puts back.  The stored numbers (&Z, +ASTO) are not
 * in it: as on a Hayes modem they are kept beside the profiles, Z and &F
 * leave them alone, and &W saves them with everything else. */
typedef struct {
    bool valid;
    at_profile_t p;
    int result_code_mode;
    int rlsd;
    int dtr;
    int vcid;
    v250_ctl_t v250;
    bool ms_valid;
    at_ms_settings_t ms;
} di_profile_t;

static di_profile_t stored_profile[DI_PROFILES];
static int power_on_profile;            /* &Y */
static char profile_path[512];
/* The file exists and did not parse: &W must not overwrite what the user
 * wrote, so it is ERROR until the file is fixed and the modem restarted. */
static bool profile_file_bad;
/* Both under t31_mtx: a pf_doc_t is ~130 KB. */
static pf_doc_t profile_doc;
static char profile_text[65536];

/* Power-on (di_open): no stored profile until one is loaded or written. */
static void profile_forget(void)
{
    memset(stored_profile, 0, sizeof(stored_profile));
    power_on_profile = 0;
    profile_path[0] = '\0';
    profile_file_bad = false;
}

/* Under t31_mtx (inside the interpreter, or the power-on load). */
static void profile_snapshot(di_profile_t *sp)
{
    memset(sp, 0, sizeof(*sp));
    sp->valid = true;
    sp->p = at->p;
    sp->result_code_mode = at->result_code_mode;
    sp->rlsd = at->rlsd_behaviour;
    sp->dtr = at->dtr_behaviour;
    sp->vcid = at->display_call_info;
    di_get_v250_settings(&sp->v250);
    if (ms_get_cb) {
        plus_ms_current(&sp->ms);
        sp->ms_valid = true;
    }
}

static void profile_apply(const di_profile_t *sp)
{
    if (!sp->valid)
        return;
    at->p = sp->p;
    at->result_code_mode = sp->result_code_mode;
    at->rlsd_behaviour = sp->rlsd;
    at->dtr_behaviour = sp->dtr;
    at->display_call_info = sp->vcid;
    pthread_mutex_lock(&v250_mtx);
    v250 = sp->v250;
    pthread_mutex_unlock(&v250_mtx);
    if (sp->ms_valid && ms_set_cb) {
        const char *mode = at_ms_settings_to_mode(&sp->ms);

        if (mode && ms_apply(mode, &sp->ms) == 0) {
            ms_cur = sp->ms;
            ms_cur_valid = true;
        }
    }
}

/* A profile as profile_file.h's settings, each one AT command. */
static void profile_settings(const di_profile_t *sp, pf_profile_t *out)
{
    static const char *const params[] = {
        "MR", "ER", "DR", "ES", "DS", "DS44", "MNP5", "EB", "EFCS", "ETBM", "EWIND", "EFRAM",
        "IPR", "ICF", "IFC", "ILRR", "MSC", "PCW", "PMH", "PMHT", "PIG", "PQC", "PSS", "DSVD"
    };
    static const int sregs[] = { 0, 2, 3, 4, 5, 6, 7, 8, 10, 12 };
    char info[160];

    out->present = true;
    pf_add(out, 0, "%secho", sp->p.echo ? "" : "no ");
    pf_add(out, 0, "%squiet", sp->p.result_code_format == DI_NO_RESULT_CODES ? "" : "no ");
    pf_add(out, 0, "%sverbose", sp->p.verbose ? "" : "no ");
    pf_add(out, 0, "result-codes %d", sp->result_code_mode);
    pf_add(out, 0, "dcd %d", sp->rlsd);
    pf_add(out, 0, "dtr %d", sp->dtr);
    pf_add(out, 0, "dial %s", sp->p.pulse_dial ? "pulse" : "tone");
    for (size_t i = 0; i < sizeof(sregs) / sizeof(sregs[0]); i++)
        pf_add(out, 0, "s-register %d %d", sregs[i], sp->p.s_regs[sregs[i]]);
    pf_add(out, 0, "connect-suffix %d", sp->v250.arq);
    pf_add(out, 0, "+VCID %d", sp->vcid);
    if (sp->ms_valid) {
        at_ms_format_read(&sp->ms, info, sizeof(info));
        if (!strncmp(info, "+MS: ", 5))
            pf_add(out, 0, "+MS %s", info + 5);
    }
    for (size_t i = 0; i < sizeof(params) / sizeof(params[0]); i++) {
        v250_ctl_t copy = sp->v250;
        char cmd[16];
        const char *colon;

        snprintf(cmd, sizeof(cmd), "%s?", params[i]);
        if (v250_ctl_command(&copy, cmd, info, sizeof(info)) == V250_CTL_OK
            && (colon = strstr(info, ": ")))
            pf_add(out, 0, "+%s %s", params[i], colon + 2);
    }
}

/* The whole file: the stored profiles, &Y, and the numbers as they are now. */
static void profile_build_doc(pf_doc_t *doc)
{
    pf_doc_init(doc);
    doc->power_on = power_on_profile;
    for (int i = 0; i < 10; i++) {
        char q[100];
        size_t k = 0;

        if (!at->stored_dial[i][0])
            continue;
        q[k++] = '"';
        for (const char *c = at->stored_dial[i]; *c && k < sizeof(q) - 5; c++) {
            if (*c == '"') {
                memcpy(q + k, "\\22", 3);
                k += 3;
            } else {
                q[k++] = *c;
            }
        }
        q[k++] = '"';
        q[k] = '\0';
        pf_add(&doc->global, 0, "number %d %s", i, q);
    }
    for (int n = 0; n < DI_PROFILES; n++) {
        if (stored_profile[n].valid)
            profile_settings(&stored_profile[n], &doc->profile[n]);
    }
}

static int profile_write_file(void)
{
    char tmp[600];
    int len;
    FILE *f;

    if (!profile_path[0])
        return 0;
    if (profile_file_bad)
        return -1;
    profile_build_doc(&profile_doc);
    len = pf_render(&profile_doc, pf_path_is_json(profile_path), profile_text, sizeof(profile_text));
    if (len < 0)
        return -1;
    snprintf(tmp, sizeof(tmp), "%s.tmp", profile_path);
    if (!(f = fopen(tmp, "w")))
        return -1;
    if (fwrite(profile_text, 1, (size_t) len, f) != (size_t) len) {
        fclose(f);
        unlink(tmp);
        return -1;
    }
    if (fclose(f) != 0 || rename(tmp, profile_path) != 0) {
        unlink(tmp);
        return -1;
    }
    return 0;
}

/* AT_MODEM_CONTROL_PROFILE.  Inside the interpreter, under t31_mtx. */
static int handle_profile(const char *op)
{
    int n;

    if (!op || !at)
        return -1;
    if (!strcmp(op, "N"))
        return DI_PROFILES;
    n = atoi(op + 1);
    if (n < 0 || n >= DI_PROFILES)
        return -1;
    if (op[0] == 'W') {
        di_profile_t old = stored_profile[n];

        profile_snapshot(&stored_profile[n]);
        /* An &W that could not be kept is ERROR, and what is in memory stays
         * what the file says. */
        if (profile_write_file() < 0) {
            stored_profile[n] = old;
            return -1;
        }
        return 0;
    }
    if (op[0] == 'Y') {
        int old = power_on_profile;

        power_on_profile = n;
        if (profile_write_file() < 0) {
            power_on_profile = old;
            return -1;
        }
        return 0;
    }
    if (op[0] == 'Z') {
        profile_apply(&stored_profile[n]);
        return 0;
    }
    return -1;
}

/* What the interpreter said while a profile is replayed: the last line is
 * its result code. */
static char replay_out[1024];
static size_t replay_len;

static void replay_capture(const uint8_t *buf, size_t len)
{
    if (replay_len + len >= sizeof(replay_out))
        replay_len = 0;          /* only the end matters */
    if (len >= sizeof(replay_out))
        return;
    memcpy(replay_out + replay_len, buf, len);
    replay_len += len;
    replay_out[replay_len] = '\0';
}

/* One command through the interpreter, as the DTE would type it.  False
 * when it answered ERROR.  Q1 would hide that, so result codes are on for
 * the duration -- unless the command is the one that turns them off. */
static bool profile_replay(const char *cmd)
{
    char line[PF_LINE + 8];
    int fmt = at->p.result_code_format;
    int forced = -1;
    char *tail;
    int n;

    if (fmt == DI_NO_RESULT_CODES) {
        forced = at->p.verbose ? 1 : 2;     /* ASCII / numeric */
        at->p.result_code_format = forced;
    }
    replay_len = 0;
    replay_out[0] = '\0';
    n = snprintf(line, sizeof(line) - 1, "AT%s", cmd);
    if (n < 0 || n >= (int) sizeof(line) - 1)
        return false;
    line[n] = (char) at->p.s_regs[3];
    t31_at_rx(t31, line, n + 1);
    if (forced >= 0 && at->p.result_code_format == forced)
        at->p.result_code_format = fmt;
    n = (int) replay_len;
    while (n > 0 && (replay_out[n - 1] == '\r' || replay_out[n - 1] == '\n' || replay_out[n - 1] == ' '))
        replay_out[--n] = '\0';
    tail = replay_out + n;
    while (tail > replay_out && tail[-1] != '\r' && tail[-1] != '\n')
        tail--;
    return strcmp(tail, "ERROR") && strcmp(tail, "4");
}

/* Replay one profile's settings; a refused one is reported and skipped. */
static void profile_replay_settings(const pf_profile_t *p, const char *path)
{
    for (int i = 0; i < p->n; i++) {
        char cmd[PF_LINE];

        if (pf_setting_to_at(p->line[i], cmd, sizeof(cmd)) < 0 || !profile_replay(cmd))
            fprintf(stderr, "[DI] %s line %d: \"%s\" (AT%s) refused; ignored\n",
                    path, p->src[i], p->line[i], cmd);
    }
}

void di_load_profile(const char *path)
{
    char err[200];
    size_t len;
    FILE *f;

    snprintf(profile_path, sizeof(profile_path), "%s", path ? path : "");
    if (!path || !path[0] || !at || !(f = fopen(path, "r")))
        return;
    pthread_mutex_lock(&t31_mtx);
    len = fread(profile_text, 1, sizeof(profile_text) - 1, f);
    profile_text[len] = '\0';
    if (!feof(f) || ferror(f) || pf_parse(profile_text, &profile_doc, err, sizeof(err)) < 0) {
        profile_file_bad = true;
        fprintf(stderr, "[DI] %s: %s; profiles not loaded, and AT&W/AT&Y will answer ERROR "
                "rather than overwrite it\n", path, err[0] && !ferror(f) ? err : "unreadable or too large");
        pthread_mutex_unlock(&t31_mtx);
        fclose(f);
        return;
    }
    fclose(f);
    profile_quiet = 1;
    for (int n = 0; n < PF_PROFILES; n++) {
        if (!profile_doc.profile[n].present)
            continue;
        if (n >= DI_PROFILES) {
            fprintf(stderr, "[DI] %s: profile %d ignored (there are %d, 0-%d)\n",
                    path, n, DI_PROFILES, DI_PROFILES - 1);
            continue;
        }
        /* Each profile is the factory configuration with its settings
         * applied, exactly as AT&F...&Wn would have made it. */
        profile_replay("&F");
        profile_replay_settings(&profile_doc.profile[n], path);
        profile_snapshot(&stored_profile[n]);
    }
    profile_replay_settings(&profile_doc.global, path);
    if (profile_doc.power_on >= DI_PROFILES)
        fprintf(stderr, "[DI] %s: power-on-profile %d ignored\n", path, profile_doc.power_on);
    else if (profile_doc.power_on >= 0)
        power_on_profile = profile_doc.power_on;
    profile_replay("&F");
    profile_apply(&stored_profile[power_on_profile]);
    profile_quiet = 0;
    pthread_mutex_unlock(&t31_mtx);
    fprintf(stderr, "[DI] stored profiles loaded from %s (power-on profile %d)\n",
            path, power_on_profile);
}

void di_set_link_detail_cb(di_link_detail_cb_t cb)
{
    link_detail_cb = cb;
}

/* At CONNECT, in the engine's context (so the detail callback may read the
 * engine's state).  The detail text is taken before test_mtx: the callback is
 * the engine's, and nothing of the engine's is called under this leaf. */
static void link_latch(int rate, const v250_connect_report_t *rep, bool fax)
{
    char detail[sizeof(link_now.detail)];
    bool originate = false;
    bool engine_knows = false;

    detail[0] = '\0';
    if (link_detail_cb && !fax) {
        link_detail_cb(detail, sizeof(detail), &originate);
        engine_knows = true;
    }
    pthread_mutex_lock(&test_mtx);
    link_now.valid = true;
    link_now.active = true;
    link_now.originate = engine_knows ? originate : link_next_originate;
    link_now.fax = fax;
    link_now.start_ms = now_ms();
    link_now.end_ms = 0;
    link_now.rate = rate;
    snprintf(link_now.carrier, sizeof(link_now.carrier), "%s",
             fax ? "FAX" : (rep->carrier ? rep->carrier : "-"));
    snprintf(link_now.ec, sizeof(link_now.ec), "%s", rep->ec ? rep->ec : "NONE");
    link_now.tx_rate = rep->tx_rate > 0 ? rep->tx_rate : rate;
    link_now.rx_rate = rep->rx_rate;
    link_now.dc_scheme = rep->dc_scheme;
    link_now.dc_tx = rep->dc_tx;
    link_now.dc_rx = rep->dc_rx;
    link_now.to_line = 0;
    link_now.to_dte = 0;
    link_now.cause[0] = '\0';
    snprintf(link_now.state, sizeof(link_now.state), "data");
    link_now.updated_ms = link_now.start_ms;
    snprintf(link_now.detail, sizeof(link_now.detail), "%s", detail);
    pthread_mutex_unlock(&test_mtx);
}

/* at_put_response() frames the text with its own line ends. */
static void put_page(char *text)
{
    size_t n = strlen(text);

    while (n > 0 && (text[n - 1] == '\r' || text[n - 1] == '\n'))
        text[--n] = '\0';
    at_put_response(at, text);
}

static int handle_help(const char *topic)
{
    char buf[4096];

    if (!topic || at_help_format(topic, at ? at->p.s_regs : NULL, buf, sizeof(buf)) < 0)
        return -1;
    put_page(buf);
    return 1;
}

typedef struct {
    char *p;
    size_t left;
} page_t;

static void page_put(page_t *pg, const char *fmt, ...)
{
    va_list ap;
    int n;

    if (pg->left == 0)
        return;
    va_start(ap, fmt);
    n = vsnprintf(pg->p, pg->left, fmt, ap);
    va_end(ap);
    if (n < 0)
        return;
    if ((size_t) n >= pg->left)
        n = (int) pg->left - 1;
    pg->p += n;
    pg->left -= (size_t) n;
}

static const char *console_desc(char *buf, size_t len)
{
    if (split_mode)
        snprintf(buf, len, "control %s, data %s",
                 ctrl_pty.symlink_path[0] ? ctrl_pty.symlink_path : ctrl_pty.slave_name,
                 data_pty.symlink_path[0] ? data_pty.symlink_path : data_pty.slave_name);
    else
        snprintf(buf, len, "combined %s",
                 ctrl_pty.symlink_path[0] ? ctrl_pty.symlink_path : ctrl_pty.slave_name);
    return buf;
}

/* +ILRR with +IPR=0: the rate the DTE itself has set on the port that carries
 * the payload.  A pty passes bytes at any rate, but termios keeps the speed
 * the DTE asked for, and that is the DTE-DCE rate it believes in. */
static int dte_port_rate(void)
{
    static const struct { speed_t sp; int bps; } speeds[] = {
        { B300, 300 }, { B1200, 1200 }, { B2400, 2400 }, { B4800, 4800 },
        { B9600, 9600 }, { B19200, 19200 }, { B38400, 38400 },
#ifdef B57600
        { B57600, 57600 },
#endif
#ifdef B115200
        { B115200, 115200 },
#endif
#ifdef B230400
        { B230400, 230400 },
#endif
    };
    struct termios tio;
    int fd = split_mode ? data_pty.slave_hold_fd : ctrl_pty.slave_hold_fd;
    speed_t sp;

    if (fd < 0 || tcgetattr(fd, &tio) != 0)
        return 0;
    sp = cfgetospeed(&tio);
    for (size_t i = 0; i < sizeof(speeds) / sizeof(speeds[0]); i++)
        if (speeds[i].sp == sp)
            return speeds[i].bps;
    return 0;
}

/* ATI4: the settings the next call will use, in the commands that set them. */
static void info_settings(page_t *pg)
{
    static const char *const fclass[] = { "0", "1", "1.0", "2.0", "2.1" };
    static const int sregs[] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 10, 12 };
    static const char *const v250_reads[] = {
        "MR?", "ER?", "DR?", "ES?", "DS?", "EWIND?", "EFRAM?", "ETBM?", "IPR?", "ICF?", "IFC?", "MSC?",
        "PCW?", "PMH?", "PMHT?", "PIG?", "PQC?", "PSS?", "MNP5?", "DSVD?"
    };
    char line[160];
    v250_ctl_t cfg;

    page_put(pg, "Current Settings...\r\n");
    di_get_v250_settings(&cfg);
    page_put(pg, "E%d Q%d V%d X%d &C%d &D%d %s &A%d\r\n",
             at->p.echo ? 1 : 0, at->p.result_code_format == DI_NO_RESULT_CODES ? 1 : 0,
             at->p.verbose ? 1 : 0, at->result_code_mode, at->rlsd_behaviour,
             at->dtr_behaviour, at->p.pulse_dial ? "P" : "T", cfg.arq);
    for (size_t i = 0; i < sizeof(sregs) / sizeof(sregs[0]); i++)
        page_put(pg, "S%02d=%03d%s", sregs[i], at->p.s_regs[sregs[i]],
                 i + 1 < sizeof(sregs) / sizeof(sregs[0]) ? " " : "\r\n");
    page_put(pg, "+FCLASS=%s\r\n",
             at->fclass_mode >= 0 && at->fclass_mode < 5 ? fclass[at->fclass_mode] : "?");
    if (ms_get_cb) {
        at_ms_settings_t ms;

        plus_ms_current(&ms);
        at_ms_format_read(&ms, line, sizeof(line));
        page_put(pg, "%s\r\n", line);
    }
    di_get_v250_settings(&cfg);
    for (size_t i = 0; i < sizeof(v250_reads) / sizeof(v250_reads[0]); i++) {
        v250_ctl_t copy = cfg;

        if (v250_ctl_command(&copy, v250_reads[i], line, sizeof(line)) == V250_CTL_OK)
            page_put(pg, "%s%s", line, i == 4 || i == 11 || i + 1 == sizeof(v250_reads) / sizeof(v250_reads[0]) ? "\r\n" : "  ");
    }
    page_put(pg, "Console: %s\r\n", console_desc(line, sizeof(line)));
}

static void fmt_duration(char *buf, size_t len, int64_t ms)
{
    int64_t s = ms / 1000;

    snprintf(buf, len, "%02lld:%02lld:%02lld",
             (long long) (s / 3600), (long long) ((s / 60) % 60), (long long) (s % 60));
}

/* ATI6: the current or last call, after the Courier's link diagnostics. */
static void info_link(page_t *pg)
{
    di_link_t l;
    char dur[32];

    pthread_mutex_lock(&test_mtx);
    l = link_now;
    pthread_mutex_unlock(&test_mtx);
    page_put(pg, "Link Diagnostics...\r\n");
    if (!l.valid) {
        page_put(pg, "No call since power-on.\r\n");
        return;
    }
    fmt_duration(dur, sizeof(dur), (l.active ? now_ms() : l.end_ms) - l.start_ms);
    page_put(pg, "Call               %s, %s\r\n", l.originate ? "Originate" : "Answer",
             l.active ? (strcmp(l.state, "data") ? l.state : "in progress")
                      : l.failed ? "failed before data mode" : "ended");
    if (l.failed) {
        page_put(pg, "Disconnect reason  %s\r\n", l.cause);
        return;
    }
    page_put(pg, "Modulation         %s\r\n", l.carrier);
    if (l.rx_rate > 0 && l.rx_rate != l.tx_rate)
        page_put(pg, "Rate               TX %d  RX %d\r\n", l.tx_rate, l.rx_rate);
    else
        page_put(pg, "Rate               %d\r\n", l.tx_rate);
    page_put(pg, "CONNECT rate       %d\r\n", l.rate);
    if (!l.fax) {
        page_put(pg, "Error control      %s\r\n", !strcmp(l.ec, "LAPM") ? "V.42 LAPM"
                                                 : !strcmp(l.ec, "ALT") ? "MNP (V.42 Annex A)" : "None (V.14)");
        if (l.dc_scheme == 0 || (!l.dc_tx && !l.dc_rx))
            page_put(pg, "Compression        None\r\n");
        else
            page_put(pg, "Compression        %s%s%s\r\n", l.dc_scheme == 3 ? "MNP5" : l.dc_scheme == 2 ? "V.44" : "V.42bis",
                     l.dc_tx ? " TX" : "", l.dc_rx ? " RX" : "");
        page_put(pg, "Octets to line     %llu\r\n", (unsigned long long) l.to_line);
        page_put(pg, "Octets to DTE      %llu\r\n", (unsigned long long) l.to_dte);
    }
    page_put(pg, "Duration           %s\r\n", dur);
    {
        float rx, tx;
        bool have_rx = lm_level_dbm0(LM_RX, &rx);
        bool have_tx = lm_level_dbm0(LM_TX, &tx);

        if (have_rx || have_tx) {
            page_put(pg, "%s", l.active ? "Line level now     " : "Line level at end  ");
            if (have_rx)
                page_put(pg, "RX %.1f dBm0  ", rx);
            if (have_tx)
                page_put(pg, "TX %.1f dBm0", tx);
            page_put(pg, "\r\n");
        }
    }
    page_put(pg, "Disconnect reason  %s\r\n", l.active ? "-" : l.cause);
}

/* ATI7: what this build can do. */
static void info_config(page_t *pg)
{
    char line[512];

    page_put(pg, "Product Configuration...\r\n");
    page_put(pg, "Product            v90modem %s\r\n", V90MODEM_VERSION);
    page_put(pg, "Line               SIP, G.711 PCMU/PCMA, byte-exact passthrough\r\n");
    at_ms_format_test(line, sizeof(line));
    page_put(pg, "Modulations        %s\r\n", line);
    page_put(pg, "Error control      V.42 LAPM, buffered (V.14)\r\n");
    page_put(pg, "Compression        V.42bis (+DS), MNP5 (+MNP5); V.44 (+DS44)\r\n");
    page_put(pg, "Fax                Class 1, 1.0 (T.31), 2.0 (T.32)\r\n");
    page_put(pg, "Diagnostics        +TLDL loop, +TTER/+TNUM error test, +TSELF\r\n");
    page_put(pg, "Console            %s\r\n", console_desc(line, sizeof(line)));
}

/* ATI11: the engine's own detail, latched at CONNECT. */
static void info_link_detail(page_t *pg)
{
    di_link_t l;

    pthread_mutex_lock(&test_mtx);
    l = link_now;
    pthread_mutex_unlock(&test_mtx);
    page_put(pg, "Extended Link Diagnostics (%s)...\r\n",
             !l.valid || l.failed ? "no call" : l.active ? "live" : "at end of call");
    if (!l.valid)
        page_put(pg, "No call since power-on.\r\n");
    else if (l.failed)
        page_put(pg, "The last call failed before data mode (see ATI6).\r\n");
    else if (l.fax)
        page_put(pg, "Fax call: see the +F session reports.\r\n");
    else if (!l.detail[0])
        page_put(pg, "The engine reported no detail for this call.\r\n");
    else
        page_put(pg, "%s\r\n", l.detail);
}

/* ATY<n>.  Only the Courier's frequency/level table so far. */
static int handle_diag_table(const char *num)
{
    char buf[4096];

    if (!num || atoi(num) != 11)
        return -1;
    if (lm_format_bands(buf, sizeof(buf)) < 0)
        return -1;
    put_page(buf);
    return 1;
}

/* &V: the stored profiles, in the file's own syntax. */
static void profile_view(page_t *pg)
{
    bool any = false;
    int len;

    for (int n = 0; n < DI_PROFILES; n++)
        any |= stored_profile[n].valid;
    page_put(pg, "\r\nStored profiles (power-on &Y%d)%s%s:\r\n", power_on_profile,
             profile_path[0] ? ", kept in " : ", not kept (no --profile file)",
             profile_path);
    if (!any) {
        page_put(pg, "none: ATZ restores the factory settings\r\n");
        return;
    }
    profile_build_doc(&profile_doc);
    len = pf_render(&profile_doc, false, profile_text, sizeof(profile_text));
    for (char *s = profile_text; len > 0 && *s; ) {
        size_t k = strcspn(s, "\n");

        /* The file's own comment header is for the file. */
        if (s[0] != '!' || s[1] != ' ')
            page_put(pg, "%.*s\r\n", (int) k, s);
        s += k + (s[k] == '\n');
    }
}

static int handle_info(const char *num)
{
    char buf[4096];
    page_t pg = { buf, sizeof(buf) };

    if (!num || !at)
        return 0;
    buf[0] = '\0';
    if (!strcmp(num, "&V")) {
        /* Hayes &V: the active configuration, then the stored profiles. */
        static char vbuf[16384];
        page_t vpg = { vbuf, sizeof(vbuf) };

        vbuf[0] = '\0';
        info_settings(&vpg);
        profile_view(&vpg);
        put_page(vbuf);
        return 1;
    }
    if (!strcmp(num, "GCAP")) {
        /* V.250 6.1.9 Table 2: one entry per DCE control standard implemented.
         * +ES/+ER and +DS/+DR are (v250_ctl.c); +MS/+MR are; fax classes 1 and
         * 2.0 are. */
        at_put_response(at, "+GCAP: +FCLASS, +MS, +ES, +DS");
        return 1;
    }
    switch (atoi(num)) {
    case 0:
        page_put(&pg, "v90modem SIP V.90/V.92 data and fax modem");
        break;
    case 3:
        page_put(&pg, "v90modem %s", V90MODEM_VERSION);
        break;
    case 4:
        info_settings(&pg);
        break;
    case 6:
        info_link(&pg);
        break;
    case 7:
        info_config(&pg);
        break;
    case 11:
        info_link_detail(&pg);
        break;
    default:
        return 0;           /* the interpreter's: ERROR */
    }
    put_page(buf);
    return 1;
}

static int at_modem_control_handler(t31_state_t *t31_state, void *user_data,
                                    int op, const char *num)
{
    (void)t31_state;
    (void)user_data;

    switch (op) {
    case AT_MODEM_CONTROL_DIAL_PLAN:
        snprintf(physical_dial_plan, sizeof physical_dial_plan, "%s", num ? num : "");
        break;
    case AT_MODEM_CONTROL_CALL:
        if (dial_plan_cb && dial_plan_cb(physical_dial_plan, cb_user_data) < 0) return -1;
        pthread_mutex_lock(&test_mtx);
        link_next_originate = true;
        pthread_mutex_unlock(&test_mtx);
        call_pending = 1;
        call_pending_ms = now_ms();
        if (!dial_plan_cb && dial_cb && num && num[0])
            dte_engine_call(DTE_CALL_DIAL, num);
        break;

    case AT_MODEM_CONTROL_ANSWER:
        pthread_mutex_lock(&test_mtx);
        link_next_originate = false;
        pthread_mutex_unlock(&test_mtx);
        call_pending = 1;
        call_pending_ms = now_ms();
        if (answer_cb)
            dte_engine_call(DTE_CALL_ANSWER, NULL);
        break;

    case AT_MODEM_CONTROL_HANGUP:
    case AT_MODEM_CONTROL_ONHOOK:
        /* A remote SIP teardown is reported to T.31 as HANGUP so it can
         * flush its datapumps.  Do not feed that notification back into the
         * engine as a new local ATH: di_on_disconnected() has already cleared
         * connected, and the engine has just returned to ME_IDLE. */
        if (hangup_cb && (connected || call_pending)) {
            /* A dial or answer still in progress ends too: ATH used to be
             * ignored until the call had CONNECTed. */
            if (!connected)
                link_record_failure("Local (ATH)", 1);
            local_hangup = 1;
            call_pending = 0;
            dte_engine_call(DTE_CALL_HANGUP, NULL);
        }
        break;

    /* Signal line controls — not connected to real hardware */
    case AT_MODEM_CONTROL_DTR:
    case AT_MODEM_CONTROL_RTS:
    case AT_MODEM_CONTROL_CTS:
    case AT_MODEM_CONTROL_CAR:
    case AT_MODEM_CONTROL_RNG:
    case AT_MODEM_CONTROL_DSR:
        break;

    case AT_MODEM_CONTROL_MODULATION:
        if(!num)diagnostic_reset(true); /* ATZ/AT&F, V.250 6.7.2.17 */
        return handle_plus_ms(num);
    case AT_MODEM_CONTROL_DIAGNOSTIC:
        return handle_diagnostic(num);

    case AT_MODEM_CONTROL_PARAMETER:
        return handle_v250_parameter(num);

    case AT_MODEM_CONTROL_HELP:
        return handle_help(num);

    case AT_MODEM_CONTROL_INFO:
        return handle_info(num);

    case AT_MODEM_CONTROL_DIAG_TABLE:
        return handle_diag_table(num);

    case AT_MODEM_CONTROL_PROFILE:
        return handle_profile(num);

    case AT_MODEM_CONTROL_RESUME:
        /* V.250 6.3.7.  With a separate data port there is no online data
         * state on this port to return to: the payload path is the other PTY.
         * ATO therefore just names it (slave device path) and answers OK,
         * call up or not.  On the combined console it resumes the data
         * connection, or answers NO CARRIER if there is none.  A fax class
         * owns its own session and keeps the interpreter's behaviour. */
        if (split_mode) {
            at_put_response(at, data_pty.slave_name);
            return 1;
        }
        if (!connected)
            return -1;
        /* t31_mtx is already held on this path; di_fax_active() would take it. */
        return 0;

    default:
        break;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Class 2.0 (T.32) callbacks                                          */
/* ------------------------------------------------------------------ */

static void fc2_write(const uint8_t *buf, int len, void *user_data)
{
    (void)user_data;
    ctrl_write(buf, (size_t)len);
}

static void fc2_dial(const char *number, void *user_data)
{
    (void)user_data;
    if (dial_cb && number && number[0])
        dial_cb(number, cb_user_data);
}

static void fc2_answer(void *user_data)
{
    (void)user_data;
    if (answer_cb)
        answer_cb(cb_user_data);
}

static void fc2_hangup(void *user_data)
{
    (void)user_data;
    if (hangup_cb)
        hangup_cb(cb_user_data);
}

/* ------------------------------------------------------------------ */
/* Mode A escape ("+++") and command/data byte handling               */
/* ------------------------------------------------------------------ */

/* Hayes S2 and S12: the escape character (above 127 disables the escape) and
 * the guard time in fiftieths of a second (0: no guard).  The interpreter owns
 * the registers; this thread is the one that runs it, so they are read
 * directly. */
static int escape_char(void)
{
    return at ? at->p.s_regs[2] : '+';
}

static int64_t escape_guard_ms(void)
{
    return at ? (int64_t) at->p.s_regs[12] * 20 : ESCAPE_GUARD_MS;
}

static void flush_pending_escape_bytes(void)
{
    uint8_t chars[3];

    if (esc_count > 0) {
        memset(chars, escape_char(), sizeof(chars));
        dte_payload(chars,esc_count);
        esc_count = 0;
    }
}

static void perform_escape(void)
{
    esc_count = 0;
    di_mode = 0;
    at_set_at_rx_mode(at, AT_MODE_OFFHOOK_COMMAND);
    at_put_response_code(at, AT_RESPONSE_CODE_OK);
    fprintf(stderr, "[DI] +++ escape: online command mode\n");
}

/* Mode A online-data bytes: watch for the TIES escape, forward the rest. */
static void handle_online_data_bytes(const uint8_t *buf, int n)
{
    int64_t now = now_ms();

    for (int i = 0; i < n; i++) {
        uint8_t byte = buf[i];

        if (escape_char() <= 127 && byte == escape_char()
            && esc_count < 3
            && (esc_count > 0 || now - last_data_byte_ms >= escape_guard_ms())) {
            /* Withhold candidate escape characters until resolved. */
            esc_count++;
        } else {
            flush_pending_escape_bytes();
            dte_payload(&byte,1);
        }
        last_data_byte_ms = now;
    }
}

/* Mode A command-mode bytes: feed the AT interpreter, then honour ATO by
 * following SpanDSP's own mode switch back to online data. */
/* AT+FCLASS=2.0 selects class 2.0 and AT+FCLASS=0 leaves it; fclass_mode is
 * T.31's, so this follows it rather than parsing +FCLASS twice. */
static void sync_fax_class(void)
{
    int want = at && at->fclass_mode == 4 ? 2 : (at && at->fclass_mode == 3);
    if(at && at->fclass_mode!=0)diagnostic_reset(false);

    if (want != fc2_active()) {
        fc2_select(want);
        if (!want)
            fc2_line_len = 0;
    }
}

/* One class 2.0 line: ours if fax_class2.c claims it, T.31's otherwise. */
static void fc2_dispatch_line(void)
{
    char line[FC2_LINE_MAX + 2];

    fc2_line[fc2_line_len] = '\0';
    if (fc2_line_len == 0)
        return;
    if (!fc2_at_line(fc2_line)) {
        int n = snprintf(line, sizeof(line), "%s\r", fc2_line);

        pthread_mutex_lock(&t31_mtx);
        dte_at_rx(line, n);
        sync_fax_class();
        pthread_mutex_unlock(&t31_mtx);
        dte_at_rx_done();
    }
    fc2_line_len = 0;
}

static void handle_class2_bytes(const uint8_t *buf, int n)
{
    for (int i = 0; i < n; i++) {
        if (fc2_in_dte_data()) {
            /* T.32 3.2: DLE-stuffed image data until <DLE><ETX>.  Hand over
             * the whole of the rest of the block; fax_class2.c finds the end
             * and stops there. */
            fc2_dte_bytes(buf + i, n - i);
            return;
        }
        if (buf[i] == '\r' || buf[i] == '\n') {
            fc2_dispatch_line();
        } else if (fc2_line_len < FC2_LINE_MAX - 1) {
            if (at && at->p.echo && !fc2_echo_suppressed())
                ctrl_write(&buf[i], 1);
            fc2_line[fc2_line_len++] = (char) buf[i];
        }
    }
}

static void handle_command_bytes(const uint8_t *buf, int n)
{
    if (fc2_active()) {
        handle_class2_bytes(buf, n);
        return;
    }

    /* V.250 5.6.1 / 6.3.1: any character aborts a dial (or answer) still in
     * progress, once 125 ms have passed since the command line ended; Table 8
     * gives OK.  Data class only: a fax DTE goes on issuing commands. */
    if (call_pending && !connected && at && at->fclass_mode == 0) {
        if (now_ms() - call_pending_ms >= 125)
            abort_pending_call(AT_RESPONSE_CODE_OK, "Aborted by the DTE");
        return;
    }

    pthread_mutex_lock(&t31_mtx);
    dte_at_rx((const char *)buf, n);
    sync_fax_class();
    pthread_mutex_unlock(&t31_mtx);
    dte_at_rx_done();
    if (!split_mode && connected && di_mode == 0
        && at->at_rx_mode == AT_MODE_CONNECTED) {
        di_mode = 1;
        esc_count = 0;
        last_data_byte_ms = now_ms();
        fprintf(stderr, "[DI] ATO: returning to online data mode\n");
    }
}

/* ------------------------------------------------------------------ */
/* PTY reader thread                                                   */
/* ------------------------------------------------------------------ */

/* One pass of the reader: wait up to timeout_us for DTE input, run the
 * timers (S7, escape guard, diagnostics, class 2.0) and handle what arrived.
 * The thread below loops on it; a build without threads (the browser test
 * suite, DI_EXTERNAL_READER) calls di_reader_step() between frames instead. */
static void pty_reader_step(long timeout_us)
{
    uint8_t buf[256];

    {
        fd_set fds;
        int maxfd = ctrl_pty.master_fd;

        /* Flow control toward the DTE: while online, read payload only when
         * there is room for it.  Unread bytes stay in the pty, which fills
         * and blocks the DTE's writes -- the alternative, reading and then
         * truncating in ring_write(), lost whole runs of a bulk transfer
         * (reference-data/artifacts/slm-v90-pay1: 521 gaps downstream at 54666 bit/s). */
        bool payload_room = payload_has_room(sizeof(buf));

        FD_ZERO(&fds);
        if (split_mode || di_mode != 1 || payload_room)
            FD_SET(ctrl_pty.master_fd, &fds);
        if (split_mode && data_pty.master_fd >= 0 && payload_room) {
            FD_SET(data_pty.master_fd, &fds);
            if (data_pty.master_fd > maxfd)
                maxfd = data_pty.master_fd;
        }
        struct timeval tv = { .tv_sec = 0, .tv_usec = timeout_us };

        int r = select(maxfd + 1, &fds, NULL, NULL, &tv);

        diagnostic_poll();

        /* Class 2.0 reports raised by the media thread are emitted here, and
         * so is the page a +FDR has been waiting for. */
        if (fc2_active())
            fc2_poll();

        /* S7, V.250 6.3.10: a dial or answer that has not connected in time
         * is ended with NO CARRIER (Table 8). */
        if (call_pending && !connected && at && at->fclass_mode == 0 && !measurement_hold()
            && now_ms() - call_pending_ms > (int64_t) at->p.s_regs[7] * 1000)
            abort_pending_call(AT_RESPONSE_CODE_NO_CARRIER, "Timeout (S7)");

        /* Escape timer: three withheld '+' followed by a silent guard time */
        if (!split_mode && di_mode == 1 && esc_count == 3
            && now_ms() - last_data_byte_ms >= escape_guard_ms()) {
            perform_escape();
        }

        if (r <= 0)
            return;

        /* With no process holding the slave, a pty master selects readable
         * for ever and read() returns 0, or -1 with EIO on macOS.  Left
         * alone this thread then spins: measured at 99.9% of a core once
         * the first DTE detached, which starved the media thread badly
         * enough to matter on the wire -- transmit jitter went from 1.4 ms
         * to 10 ms and the far end stopped being able to acquire our Phase
         * 3 signal at all.  Back off instead; a DTE opening the slave again
         * makes the master readable with real data. */
        bool idle_eof = false;

        if (FD_ISSET(ctrl_pty.master_fd, &fds)) {
            int n = (int)read(ctrl_pty.master_fd, buf, sizeof(buf));

            if (n > 0) {
                di_pty_dte_attached(&ctrl_pty);
                if (!split_mode && di_mode == 1)
                    handle_online_data_bytes(buf, n);
                else
                    handle_command_bytes(buf, n);
            } else if (n == 0 || (n < 0 && errno == EIO)) {
                idle_eof = true;
            }
        }

        if (split_mode && data_pty.master_fd >= 0
            && FD_ISSET(data_pty.master_fd, &fds)) {
            int n = (int)read(data_pty.master_fd, buf, sizeof(buf));

            /* Payload only flows while the carrier is up. */
            if (n > 0) {
                di_pty_dte_attached(&data_pty);
                if (connected)
                    dte_payload(buf,n);
            } else if (n == 0 || (n < 0 && errno == EIO))
                idle_eof = true;
        }

        if (idle_eof) {
            di_pty_rehold(&ctrl_pty);
            if (split_mode)
                di_pty_rehold(&data_pty);
            usleep(20000);
        }
    }
}

static void *pty_reader_thread(void *arg)
{
    (void)arg;
    while (running)
        pty_reader_step(50000); /* 50 ms */
    return NULL;
}

#ifdef DI_EXTERNAL_READER
void di_reader_step(void)
{
    if (running)
        pty_reader_step(0);
}
#endif

/* ------------------------------------------------------------------ */
/* PTY setup helpers                                                   */
/* ------------------------------------------------------------------ */

static int di_pty_open(di_pty_t *p, const char *link_path, const char *label)
{
    int slave_fd;

    if (openpty(&p->master_fd, &slave_fd, p->slave_name, NULL, NULL) < 0) {
        perror("openpty");
        return -1;
    }

    /* A modem port does its own echo (ATE) and line handling, so the slave
     * starts raw.  Left in the default cooked mode with ECHO on, a DTE that
     * opens the port without configuring it (cat, a test, a script) has the
     * line discipline reflect every response straight back as input: once
     * ATE1 is on, the modem's echo of a command is echoed back to the modem,
     * which echoes it again.  A DTE that sets its own termios is unaffected.
     *
     * The slave stays open here for the life of the port.  BSD ptys (macOS)
     * reinitialise the slave's termios to TTYDEF_* on its first open, so a
     * raw setting made and then closed is gone by the time the DTE opens the
     * port: ICRNL turned every CR into LF and ECHO looped the modem's output
     * back in as DTE data (each engine_pair_test V.22bis/V.32bis row read
     * "CONNECT" five times in 64 KB of LFs and failed).  Linux keeps it, which
     * is why the rows passed there.  Holding a reference also stops the
     * master reading EOF/EIO whenever no DTE is attached. */
    {
        struct termios tio;

        if (tcgetattr(slave_fd, &tio) == 0) {
            cfmakeraw(&tio);
            tcsetattr(slave_fd, TCSANOW, &tio);
        }
    }
    fcntl(slave_fd, F_SETFD, FD_CLOEXEC);
    p->slave_hold_fd = slave_fd;

    /* Make the master non-blocking so the reader thread doesn't hang */
    fcntl(p->master_fd, F_SETFL, O_NONBLOCK);

    /* Create convenience symlink (ignore error if it already exists) */
    snprintf(p->symlink_path, sizeof(p->symlink_path), "%s", link_path);
    unlink(p->symlink_path);
    if (symlink(p->slave_name, p->symlink_path) < 0)
        fprintf(stderr, "di_open: symlink %s -> %s: %s\n",
                p->symlink_path, p->slave_name, strerror(errno));

    fprintf(stderr, "[DI] %s PTY slave: %s (symlink: %s)\n",
            label, p->slave_name, p->symlink_path);
    return 0;
}

/* ME_PTY_RELEASE_SLAVE: hand the tty to the DTE once it is really there.
 *
 * di_pty_open() keeps the slave open for the life of the port, which stops
 * the master seeing EOF/EIO with no DTE attached and keeps the raw termios on
 * BSD.  A DTE that installs a line discipline -- pppd's TIOCSETD -- is then
 * sharing the tty with us, and measured against the Diva's TTY profile 9 that
 * came out intermittent: some calls carried PPP frames both ways and some
 * carried none at all, in either direction, while a plain cat (which installs
 * no discipline) always worked.  With this set, the hold is dropped as soon as
 * the DTE writes something and taken again when the master goes quiet, so the
 * reasons for the hold still apply whenever no DTE is attached.  Off by
 * default: it changes who owns the tty. */
static bool di_pty_release_slave(void)
{
    static int on = -1;

    if (on < 0) {
        const char *v = getenv("ME_PTY_RELEASE_SLAVE");

        on = (v && atoi(v) != 0) ? 1 : 0;
    }
    return on == 1;
}

static void di_pty_dte_attached(di_pty_t *p)
{
    if (!di_pty_release_slave() || p->slave_hold_fd < 0)
        return;
    close(p->slave_hold_fd);
    p->slave_hold_fd = -1;
    fprintf(stderr, "[DI] %s: DTE attached, slave hold released "
                    "(ME_PTY_RELEASE_SLAVE)\n", p->slave_name);
}

static void di_pty_rehold(di_pty_t *p)
{
    int fd;

    if (!di_pty_release_slave() || p->slave_hold_fd >= 0 || !p->slave_name[0])
        return;
    fd = open(p->slave_name, O_RDWR | O_NOCTTY);
    if (fd < 0)
        return;
    {
        struct termios tio;

        /* BSD reinitialises the slave's termios on open, so set it again. */
        if (tcgetattr(fd, &tio) == 0) {
            cfmakeraw(&tio);
            tcsetattr(fd, TCSANOW, &tio);
        }
    }
    fcntl(fd, F_SETFD, FD_CLOEXEC);
    p->slave_hold_fd = fd;
    fprintf(stderr, "[DI] %s: no DTE, slave hold taken again\n", p->slave_name);
}

static void di_pty_close(di_pty_t *p)
{
    if (p->slave_hold_fd >= 0) {
        close(p->slave_hold_fd);
        p->slave_hold_fd = -1;
    }
    if (p->master_fd >= 0) {
        close(p->master_fd);
        p->master_fd = -1;
    }
    if (p->symlink_path[0]) {
        unlink(p->symlink_path);
        p->symlink_path[0] = '\0';
    }
}

static int di_start(void)
{
    ring_init(&upstream_ring);
    pthread_mutex_lock(&v250_mtx);
    v250_ctl_reset(&v250);
    pthread_mutex_unlock(&v250_mtx);
    ring_init(&local_loop_ring);
    diagnostic_reset(true);
    t31 = t31_init(NULL, at_tx_handler, NULL,
                   at_modem_control_handler, NULL, NULL, NULL);
    if (!t31) {
        pthread_mutex_destroy(&upstream_ring.mtx);
        pthread_mutex_destroy(&local_loop_ring.mtx);
        fprintf(stderr, "di_open: t31_init failed\n");
        return -1;
    }
    physical_dial_plan[0] = 0;
    at = t31_get_at_state(t31);
    /* Audio mode, and keep generating silence when the fax transmitter is
     * idle: the RTP path needs a sample for every timeslot either way. */
    t31_set_mode(t31, false);
    t31_set_transmit_on_idle(t31, true);
    at_set_at_rx_mode(at, AT_MODE_ONHOOK_COMMAND);

    fc2_init(fc2_write, fc2_dial, fc2_answer, fc2_hangup, NULL);

    running = 1;
#ifdef DI_EXTERNAL_READER
    (void) pty_reader_thread;
    return 0;
#endif
    if (pthread_create(&reader_tid, NULL, pty_reader_thread, NULL) != 0) {
        perror("pthread_create");
        t31_free(t31);
        t31 = NULL;
        at = NULL;
        pthread_mutex_destroy(&upstream_ring.mtx);
        pthread_mutex_destroy(&local_loop_ring.mtx);
        return -1;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */

int di_open(const char *link_path)
{
    link_reset();
    split_mode = 0;
    if (di_pty_open(&ctrl_pty, link_path, "modem") < 0)
        return -1;
    if (di_start() < 0) {
        di_pty_close(&ctrl_pty);
        return -1;
    }
    return 0;
}

int di_open_split(const char *control_link_path, const char *data_link_path)
{
    link_reset();
    split_mode = 1;
    if (di_pty_open(&ctrl_pty, control_link_path, "control") < 0)
        return -1;
    if (di_pty_open(&data_pty, data_link_path, "data") < 0) {
        di_pty_close(&ctrl_pty);
        return -1;
    }
    if (di_start() < 0) {
        di_pty_close(&data_pty);
        di_pty_close(&ctrl_pty);
        return -1;
    }
    return 0;
}

void di_close(void)
{
    running = 0;
#ifndef DI_EXTERNAL_READER
    pthread_join(reader_tid, NULL);
#endif

    diagnostic_reset(true);
    pthread_mutex_destroy(&upstream_ring.mtx);
    pthread_mutex_destroy(&local_loop_ring.mtx);
    fc2_release();
    if (t31) { t31_free(t31); t31 = NULL; at = NULL; }
    di_pty_close(&data_pty);
    di_pty_close(&ctrl_pty);
    split_mode = 0;
    connected = 0;
    di_mode = 0;
    esc_count = 0;
}

void di_set_dial_plan_callback(di_dial_plan_cb_t callback) { dial_plan_cb = callback; }

void di_set_callbacks(di_dial_cb_t   dial,
                      di_answer_cb_t answer,
                      di_hangup_cb_t hangup,
                      void *user_data)
{
    dial_plan_cb = NULL;
    dial_cb      = dial;
    answer_cb    = answer;
    hangup_cb    = hangup;
    cb_user_data = user_data;
}

void di_on_connected(int rate)
{
    char msg[64];
    v250_connect_report_t rep;
    bool fax = fc2_active() || di_fax_active();

    call_pending = 0;

    /* What the call settled on, asked once: it feeds the +MCR/+ER/+DR reports
     * below and ATI6, which the DTE may read after the call (or with ATQ1). */
    memset(&rep, 0, sizeof(rep));
    rep.tx_rate = rate;
    rep.ec = "NONE";
    if (connect_info_cb && !fax)
        connect_info_cb(rate, &rep);
    if (rep.refused) {
        /* V.250 6.4.1: outside the +MS bounds is not a connection.  The
         * engine is hanging up, and its disconnect brings NO CARRIER. */
        return;
    }
    link_latch(rate, &rep, fax);

    diagnostic_reset(false);
    pthread_mutex_lock(&test_mtx);
    test_rate=rate>0?rate:9600;
    pthread_mutex_unlock(&test_mtx);
    connected = 1;
    esc_count = 0;
    last_data_byte_ms = now_ms();

    /* A fax class call reports its own result: T.31 8.2 has the modem answer
     * OK and sit in off-hook command mode, waiting for the class 1 action
     * commands that carry T.30.  A CONNECT <rate> here would be a data-mode
     * result code the fax DTE is not expecting. */
    if (fc2_active()) {
        /* T.32: the DCE runs T.30 from here.  The DTE hears about the call
         * through the session reports (+FCS, +FPS, +FHS), not CONNECT. */
        fc2_on_connected();
        return;
    }

    if (di_fax_active()) {
        pthread_mutex_lock(&t31_mtx);
        if (rate > 0) { pthread_mutex_unlock(&t31_mtx); return; }
        t31_call_event(t31, AT_CALL_EVENT_CONNECTED);
        pthread_mutex_unlock(&t31_mtx);
        return;
    }

    if (split_mode) {
        /* Control port stays in command mode; data port goes live. */
        at_set_at_rx_mode(at, AT_MODE_OFFHOOK_COMMAND);
    } else {
        di_mode = 1;
        at_set_at_rx_mode(at, AT_MODE_CONNECTED);
    }

    /* 6.4.3, 6.5.5, 6.6.3: the modulation, error control and compression
     * reports go out at the point the DCE has settled them, in that order, and
     * before CONNECT.  They are result codes, so ATQ1 silences them. */
    if (connect_info_cb && at && at->p.result_code_format != DI_NO_RESULT_CODES) {
        v250_ctl_t cfg;
        char text[256];
        size_t n;

        di_get_v250_settings(&cfg);
        rep.dte_rate = cfg.ipr ? cfg.ipr : dte_port_rate();
        n = v250_ctl_format_report(&cfg, &rep, text, sizeof(text));
        if (n)
            ctrl_write(text, n);
    }

    /* V.250 6.2.5-6.2.7: no result code under Q1, the numeric code under
     * V0, and CONNECT without text under X0. */
    if (at && at->p.result_code_format == DI_NO_RESULT_CODES)
        return;
    if (at && !at->p.verbose)
        snprintf(msg, sizeof(msg), "1%c", at->p.s_regs[3]);
    else if (at && at->result_code_mode == 0)
        snprintf(msg, sizeof(msg), "\r\nCONNECT\r\n");
    else {
        /* Courier &A: "/ARQ/V34/LAPM/V42BIS" after the rate (X1 and up). */
        v250_ctl_t cfg;
        char suffix[48];

        di_get_v250_settings(&cfg);
        v250_ctl_connect_suffix(&cfg, &rep, suffix, sizeof(suffix));
        snprintf(msg, sizeof(msg), "\r\nCONNECT %d%s\r\n", rate, suffix);
    }
    ctrl_write(msg, strlen(msg));
}

void di_on_disconnected(void)
{
    di_on_disconnected_cause(NULL, -1);
}

void di_on_disconnected_cause(const char *cause, int originate)
{
    int local = local_hangup;

    call_pending = 0;
    pthread_mutex_lock(&test_mtx);
    if (local && !link_now.active) {
        /* ATH or an abort before CONNECT already recorded why. */
        pthread_mutex_unlock(&test_mtx);
        goto recorded;
    }
    if (!link_now.active) {
        /* Ended before CONNECT: ATI6 reports the attempt, not an older call. */
        memset(&link_now, 0, sizeof(link_now));
        link_now.valid = true;
        link_now.failed = true;
        link_now.originate = originate >= 0 ? originate != 0 : link_next_originate;
        link_now.start_ms = now_ms();
        snprintf(link_now.carrier, sizeof(link_now.carrier), "-");
        snprintf(link_now.ec, sizeof(link_now.ec), "NONE");
    }
    link_now.active = false;
    link_now.end_ms = now_ms();
    snprintf(link_now.cause, sizeof(link_now.cause), "%s",
             local ? "Local (ATH)" : (cause ? cause : "Remote or line"));
    pthread_mutex_unlock(&test_mtx);
recorded:
    local_hangup = 0;
    connected = 0;
    /* DTE octets the call never sent must not open the next one. */
    ring_clear(&upstream_ring);
    diagnostic_reset(false);
    di_mode = 0;
    esc_count = 0;
    at_set_at_rx_mode(at, AT_MODE_ONHOOK_COMMAND);
    if (fc2_active()) {
        fc2_on_disconnected();
        return;
    }

    if (di_fax_active()) {
        /* Lets T.31 stop its datapumps and flush any pending DLE ETX. */
        pthread_mutex_lock(&t31_mtx);
        t31_call_event(t31, AT_CALL_EVENT_HANGUP);
        at_put_response_code(at, AT_RESPONSE_CODE_NO_CARRIER);
        pthread_mutex_unlock(&t31_mtx);
        return;
    }
    at_call_event(at, AT_CALL_EVENT_HANGUP);
    if (!local)
        at_put_response_code(at, AT_RESPONSE_CODE_NO_CARRIER);
}

void di_set_caller_id(const char *number, const char *name)
{
    time_t now = time(NULL);
    struct tm tm;
    char date[8];
    char tod[8];

    if (!at)
        return;
    localtime_r(&now, &tm);
    strftime(date, sizeof(date), "%m%d", &tm);
    strftime(tod, sizeof(tod), "%H%M", &tm);
    pthread_mutex_lock(&t31_mtx);
    at_reset_call_info(at);
    at_set_call_info(at, "DATE", date);
    at_set_call_info(at, "TIME", tod);
    if (number && number[0])
        at_set_call_info(at, "NMBR", number);
    if (name && name[0])
        at_set_call_info(at, "NAME", name);
    pthread_mutex_unlock(&t31_mtx);
}

void di_clear_caller_id(void)
{
    if (!at) return;
    pthread_mutex_lock(&t31_mtx);
    at_reset_call_info(at);
    pthread_mutex_unlock(&t31_mtx);
}

void di_receive_caller_id(const char *number, const char *name,
                          const char *date, const char *tod)
{
    if (!at) return;
    pthread_mutex_lock(&t31_mtx);
    /* V.253 §9.2.3.1.3, Table 13: these are the received values, not the
     * host's clock. Do not reset rings_indicated while awaiting S0. */
    int rings = at->rings_indicated;
    uint8_t ring_reg = at->p.s_regs[1];
    at_reset_call_info(at);
    at->rings_indicated = rings; at->p.s_regs[1] = ring_reg;
    if (date && *date) at_set_call_info(at,"DATE",date);
    if (tod && *tod) at_set_call_info(at,"TIME",tod);
    if (number && *number) at_set_call_info(at,"NMBR",number);
    if (name && *name) at_set_call_info(at,"NAME",name);
    if (at->display_call_info && rings > 0) at_display_call_info(at);
    pthread_mutex_unlock(&t31_mtx);
}

void di_set_auto_answer(int rings)
{
    pthread_mutex_lock(&t31_mtx);
    at_set_factory_s_reg(at, 0, rings);
    pthread_mutex_unlock(&t31_mtx);
}

void di_set_connect_timeout(int seconds)
{
    pthread_mutex_lock(&t31_mtx);
    at_set_factory_s_reg(at, 7, seconds);
    pthread_mutex_unlock(&t31_mtx);
}

/* Read from the media thread while a datapump holds through a carrier drop,
 * where taking t31_mtx could invert the lock order; one byte, so unlocked. */
int di_carrier_loss_delay(void)
{
    return at ? at->p.s_regs[10] : 14;
}

void di_on_ring(void)
{
    pthread_mutex_lock(&test_mtx);
    link_next_originate = false;
    pthread_mutex_unlock(&test_mtx);
    if (di_fax_active()) {
        pthread_mutex_lock(&t31_mtx);
        t31_call_event(t31, AT_CALL_EVENT_ALERTING);
        pthread_mutex_unlock(&t31_mtx);
    } else
        at_call_event(at, AT_CALL_EVENT_ALERTING);
}

int di_read_data(uint8_t *buf, int max_len)
{
    /* ATH in command mode must not strand bytes already accepted while
       online. No new payload is admitted after the hangup request. */
    if (!data_port_active() && !(connected && local_hangup))
        return 0;
    pthread_mutex_lock(&test_mtx);
    int n=diagnostics.local_loop?0:ring_read(&upstream_ring,buf,max_len);
    if(n>0)link_now.to_line+=(uint64_t)n;
    pthread_mutex_unlock(&test_mtx);
    return n;
}

int di_queued_data(void)
{
    return RING_SIZE - 1 - ring_space(&upstream_ring);
}

bool di_local_hangup_requested(void)
{
    return local_hangup != 0;
}

int di_write_data(const uint8_t *buf, int len)
{
    /* Serialize route selection with +TLDL activation. A non-blocking write
     * is bounded; checking the flag then unlocking would let remote bytes
     * arrive at the DTE after the loop-start command had already answered OK. */
    pthread_mutex_lock(&test_mtx);
    int n;
    int fd=data_master_fd();
    if(diagnostics.local_loop)n=len;
    else if(fd<0 || !data_port_active())n=0;
    else {
        n=(int)write(fd,buf,(size_t)len);
        if(n>0)link_now.to_dte+=(uint64_t)n;
    }
    pthread_mutex_unlock(&test_mtx);
    return n;
}

/* ------------------------------------------------------------------ */
/* Fax (T.31 class 1) audio path                                       */
/* ------------------------------------------------------------------ */

/*
 * True while the DTE has selected a fax service class (T.31 8.2: AT+FCLASS=1
 * or 1.0).  The engine consults this to hand the call's audio to the fax
 * datapumps instead of running the V.8/V.34/V.90 startup, which is what a
 * fax call needs -- T.30 does its own negotiation in the DTE above us.
 */
int di_fax_active(void)
{
    int active;

    pthread_mutex_lock(&t31_mtx);
    active = (at && at->fclass_mode != 0);
    pthread_mutex_unlock(&t31_mtx);
    return active;
}

int di_fax_rx(const int16_t *amp, int len)
{
    int n;

    if (!amp || len <= 0)
        return 0;
    /* Class 2.0 runs T.30 in the DCE, so its audio belongs to fax_class2.c;
     * class 1 leaves T.30 to the DTE and the audio to T.31's datapumps. */
    if (fc2_active())
        return fc2_rx(amp, len);
    if (!t31)
        return 0;
    /* t31_rx() does not modify the samples; the non-const prototype is
     * SpanDSP's, shared with paths that do. */
    pthread_mutex_lock(&t31_mtx);
    n = t31_rx(t31, (int16_t *) amp, len);
    pthread_mutex_unlock(&t31_mtx);
    return n;
}

int di_fax_tx(int16_t *amp, int len)
{
    int n;

    if (!amp || len <= 0)
        return 0;
    if (fc2_active())
        return fc2_tx(amp, len);
    if (!t31)
        return 0;
    pthread_mutex_lock(&t31_mtx);
    n = t31_tx(t31, amp, len);
    pthread_mutex_unlock(&t31_mtx);
    if (n < 0)
        n = 0;
    if (n < len)
        memset(amp + n, 0, sizeof(int16_t) * (size_t)(len - n));
    return len;
}

static int di_v34_source;

int di_fax_v34hdx_profile(int calling, int *source, int *max_rate)
{
    if (fc2_active()) return fc2_v34hdx_profile(calling, source, max_rate);
    int enabled = 0;
    pthread_mutex_lock(&t31_mtx);
    if (at && (at->fclass_mode == 1 || at->fclass_mode == 2)
        && (at->fclass_mode == 2 || at->fax_v34_rates[0] > 0) && at->fax_v34_rates[2] != 2) {
        enabled = 1;
        di_v34_source = calling;
        if (source) *source = calling;
        if (max_rate) *max_rate = at->fax_v34_rates[0] ? at->fax_v34_rates[0]*2400 : 28800;
    }
    pthread_mutex_unlock(&t31_mtx);
    return enabled;
}

void di_fax_v34hdx_set_channel(int mode)
{
    if (fc2_active()) { fc2_v34hdx_set_channel(mode); return; }
    pthread_mutex_lock(&t31_mtx);
    if (t31) t31_v34hdx_set_channel(t31, mode);
    pthread_mutex_unlock(&t31_mtx);
}

int di_fax_v34hdx_get_request(int *rate)
{
    if (fc2_active()) return 0;
    int r = 0;
    pthread_mutex_lock(&t31_mtx);
    if (t31) r = t31_v34hdx_get_request(t31, rate);
    pthread_mutex_unlock(&t31_mtx);
    return r;
}

int di_fax_v34hdx_start_control(int primary_bit_rate)
{
    if (fc2_active()) return fc2_v34hdx_start_control(primary_bit_rate);
    int r = -1;
    pthread_mutex_lock(&t31_mtx);
    if (t31) r = t31_v34hdx_start(t31, primary_bit_rate, di_v34_source);
    pthread_mutex_unlock(&t31_mtx);
    return r;
}

void di_fax_v34hdx_advance(int samples)
{
    if (fc2_active()) { fc2_v34hdx_advance(samples); return; }
    pthread_mutex_lock(&t31_mtx);
    if (t31) t31_v34hdx_advance(t31, samples);
    pthread_mutex_unlock(&t31_mtx);
}

int di_fax_v34hdx_get_bit(void)
{
    if (fc2_active()) return fc2_v34hdx_get_bit();
    int bit = SIG_STATUS_END_OF_DATA;
    pthread_mutex_lock(&t31_mtx);
    if (t31) bit = t31_v34hdx_get_bit(t31);
    pthread_mutex_unlock(&t31_mtx);
    return bit;
}

void di_fax_v34hdx_put_bit(int bit)
{
    if (fc2_active()) { fc2_v34hdx_put_bit(bit); return; }
    pthread_mutex_lock(&t31_mtx);
    if (t31) t31_v34hdx_put_bit(t31, bit);
    pthread_mutex_unlock(&t31_mtx);
}

int di_fax_v34hdx_get_mode(void)
{
    if (fc2_active()) return fc2_v34hdx_get_mode();
    int mode = V34_HALF_DUPLEX_SILENCE;
    pthread_mutex_lock(&t31_mtx);
    if (t31) mode = t31_v34hdx_get_mode(t31);
    pthread_mutex_unlock(&t31_mtx);
    return mode;
}
