/*
 * engine_pair_test.c -- two whole modem engines, a calling one and an
 * answering one, run against each other over a G.711 bearer.
 *
 * Each end is a v90_engine_peer process: the complete engine (V.8, every
 * datapump it can select, the data stack, the DTE PTY), clocked by this
 * driver one 20 ms frame at a time, each frame generated only after the far
 * end's previous frame was consumed.  Nothing is replayed.  The test is
 * then graded from the outside, the way a user would see it: both PTYs must
 * report CONNECT, the expected modulation must be the one that connected,
 * and a block of DTE text written into each PTY must come out of the other
 * one intact.
 *
 *   engine_pair_test [--alaw] [--seconds N] [--expect MOD] [--expect-connect RATE]
 *                    [--both-env K=V] [--call-env K=V] [--answer-env K=V]
 *                    [--both-at CMD] [--call-at CMD] [--answer-at CMD]
 *                    [--both-expect SEQ] [--call-expect SEQ] [--answer-expect SEQ]
 *                    [--both-after CMD] [--call-after CMD] [--answer-after CMD]
 *                    [--expect-hangup] [--expect-no-connect] [--payload-lines N]
 *                    [--payload-printable PREFIX] [--payload-reps N]
 *                    [--payload-random-bytes N] [--payload-first | --payload-exact]
 *                    [--max-connect-gap-ms MS]
 *                    [--delay-frames N] [--delay-to-call N] [--delay-to-answer N]
 *
 * SEQ is "A|B|C": those strings must appear in that side's DTE stream, in that
 * order (V.250 intermediate result codes before CONNECT, say).  --X-absent STR
 * requires STR to appear nowhere in that side's stream.  --expect-hangup is for
 * a call that must NOT stand: it ends when a side reports NO CARRIER, and no
 * payload may have been exchanged (say which side must not CONNECT with
 * --X-absent CONNECT; the far end of a one-sided refusal can still connect).
 * --expect-no-connect is for a pair that must never come up at all (two
 * fixed modes that do not match): the whole --seconds runs, and neither side
 * may report CONNECT.  --payload-lines (1-12, default 12) shortens each
 * side's DTE text, 51 octets a line, for slow channels (V.23's 75 bit/s
 * moves a line in about 7 s).  --payload-printable PREFIX makes each side's
 * text (PREFIX, then every printable ASCII octet 32-126, then CRLF) x N
 * (--payload-reps, 1-128, default 4).
 *
 * The AT commands are sent to that side's PTY before the call starts, each
 * required to answer OK -- the way a DTE configures a modem (AT+MS).  The
 * --X-after commands are sent once the call phase is over (ATI6, say): a side
 * still in online data is first escaped with a guarded "+++", and the replies
 * join that side's DTE stream, so --X-expect can grade them.
 *
 * MOD is the engine's modulation name (V32BIS, V22BIS, V34, ...).
 *
 * --fdm-slot K carries the call through slot K of the docs/v34_fdm.md channel
 * bank instead of a byte-exact DS0.  Each direction is G.711-expanded (the
 * exchange codec's D/A), put through that slot of a wideband stream at
 * --fdm-rate (96000), quantised to 16 bits with the slot at its share of an
 * --fdm-bank-slots (all) bank whose composite sits at --fdm-level-dbfs (-20),
 * taken out again and G.711-compressed (the far codec's A/D).  So a PCM
 * modem's codewords cross a real band-limited analogue hop, as on a line
 * card, rather than arriving byte-exact.  --fdm-tap PATH writes the wideband
 * streams as raw int16 to PATH.c2a and PATH.a2c.  --fdm-call-linear makes the
 * calling side an analogue modem with converters of its own: it transmits
 * linear samples and receives the slot's output at 8 and 16 kHz (the T/2
 * stream a V.90 analogue receiver equalises), as the HSF coupler feeds the
 * engine; only the answering side sees an exchange codec.
 *
 * --payload-on-connect starts each DTE's payload on its own CONNECT, as a
 * real terminal does, not half a second after both ends report one: data
 * the far end is not yet taking is then lost (on V.14) or retransmitted.
 *
 * --payload-first requires each side's payload to be the first thing its
 * peer's DTE receives after the CONNECT line: the default only finds it
 * somewhere in the stream, which passes a V.14 call that delivers junk
 * characters ahead of it (multi_line_test, 2026-11-12).
 *
 * --payload-exact additionally forbids trailing bytes after the payload.
 * Use it for binary data-mode tests without post-transfer AT commands.
 * --delay-frames N makes each direction of the line N whole 20 ms frames
 * longer (--delay-to-call / --delay-to-answer set one direction), as a SIP
 * path's packetisation and playout do; the bare pair has almost none.
 *
 * --loop-noise-db X adds the browser lab's analogue-loop noise (-X dBm0
 * Gaussian, requantised to G.711) to both directions of a byte-exact line;
 * --loop-noise-to-call X / --loop-noise-to-answer X to one direction only, as
 * the lab's Terminals line does for a single analogue loop.
 *
 * --burst-to-call DB / --burst-to-answer DB inserts frame-aligned 20 ms
 * Gaussian hits at DB dB below that frame's pre-codec RMS, every 500 ms
 * (--burst-period-ms N), beginning one period after payload starts.
 * Only the selected receiver hears the impairment; no samples are inserted
 * or removed; reports the actual number of hits and pre-codec SNR.
 * --loop-echo-db X returns each end's own transmit signal to its receiver,
 * using the three-tap hybrid from v34_duplex_test. X is nominal return loss.
 * --loop-echo-to-call X and --loop-echo-to-answer X set one path at a time.
 * --loop-echo-delay N sets the bulk delay in 8 kHz samples (default 144).
 * Echo is summed before G.711 encoding. The control passes raw codewords.
 *
 * --hold-seconds N keeps the call in data mode N seconds longer after the
 * payload, before any --X-after command. --after-hold-seconds N pumps the
 * line after those commands so an exchange started by ATH can finish.
 *
 * --dte-stall-seconds N stops the answering side's DTE reading its PTY for N
 * seconds from the moment the payloads start, as a busy terminal or a full
 * PPP stack does.  What the PTY cannot hold must wait in the engine and still
 * arrive intact (--payload-printable with many --payload-reps makes it more
 * than a PTY holds).
 *
 * --gap-ms N silences the calling side's signal into the answering side for N
 * ms (digital silence in place of each sample, so no sample is added or
 * lost), starting --gap-after-ms M (default 1000) after the payloads start: a
 * carrier drop in data mode, as a real CX93001 makes (docs/mnp.md).  A short
 * one must be ridden out (V.250 6.3.12, S10) and graded as usual;
 * --gap-to-call reverses the gap direction (muting the answerer instead).
 * --gap-hangup-s LO HI is for a long one, and requires the first NO CARRIER
 * between LO and HI seconds after the gap began (use with --expect-hangup).
 *
 * ENGINE_PAIR_KEEP_LOGS=1 keeps both engines' logs after a passing call too,
 * to compare a passing configuration against a failing one.
 */
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include <math.h>

#include <spandsp.h>

#include "fdm_bank.h"

#define FRAME 160
#define MAX_ENV 16

/* --fdm-slot: one direction of the channel-bank bearer. */
typedef struct {
    fdm_slot_tx_t tx;
    fdm_slot_rx_t rx;
    fdm_slot_rx_t rx16;  /* T/2 copy, into a linear side only */
    float *wide;
    FILE *tap;
} fdm_dir_t;

static struct {
    int on;
    int alaw;
    fdm_bank_t bank;
    float gain;         /* 8 kHz linear -> wideband int16 scale */
    fdm_dir_t dir[2];   /* [k] = the direction INTO side k */
    int linear[2];      /* side k transmits and receives linear samples */
    long clipped;
} g_fdm;

static int16_t fdm_sat16(float v)
{
    if (v > 32767.0f) return 32767;
    if (v < -32768.0f) return -32768;
    return (int16_t) lrintf(v);
}

static int fdm_open(int alaw, int slot, int fs, int taps, int bank_slots,
                    float level_dbfs, const char *tap, int call_linear)
{
    if (fdm_bank_init(&g_fdm.bank, fs, taps, 7.0) != 0) {
        fprintf(stderr, "--fdm-rate must be a multiple of 8000\n");
        return -1;
    }
    if (slot < 0 || slot >= fdm_bank_slots(&g_fdm.bank)) {
        fprintf(stderr, "--fdm-slot %d does not fit below %d Hz\n", slot, fs/2);
        return -1;
    }
    if (bank_slots <= 0 || bank_slots > fdm_bank_slots(&g_fdm.bank))
        bank_slots = fdm_bank_slots(&g_fdm.bank);
    /* The same per-slot level as v34_fdm_test: a -12 dBm0 signal (about RMS
       4000 on the int16 scale) in each of bank_slots slots puts the composite
       at level_dbfs.  The slot is unity end to end; only the 16-bit
       quantisation sees the gain. */
    g_fdm.gain = (float) (32768.0*pow(10.0, level_dbfs/20.0)/(4000.0*sqrt((double) bank_slots)));
    g_fdm.alaw = alaw;
    g_fdm.linear[0] = call_linear;
    if (call_linear && fs % 16000) {
        fprintf(stderr, "--fdm-call-linear needs --fdm-rate a multiple of 16000\n");
        return -1;
    }
    for (int k = 0; k < 2; k++) {
        fdm_dir_t *d = &g_fdm.dir[k];

        if (fdm_slot_tx_init(&d->tx, &g_fdm.bank, slot) || fdm_slot_rx_init(&d->rx, &g_fdm.bank, slot)
            || (g_fdm.linear[k] && fdm_slot_rx_init_rate(&d->rx16, &g_fdm.bank, slot, 16000))
            || !(d->wide = malloc((size_t) FRAME*g_fdm.bank.l*sizeof(float))))
            return -1;
        if (tap) {
            char path[1024];

            /* side 0 is the caller: INTO side 1 is caller-to-answerer */
            snprintf(path, sizeof(path), "%s.%s", tap, k ? "c2a" : "a2c");
            if (!(d->tap = fopen(path, "wb"))) {
                perror(path);
                return -1;
            }
        }
    }
    g_fdm.on = 1;
    printf("bearer: FDM slot %d (%d-%d Hz) of %d Hz, prototype %d taps, slot level for a %d-slot bank at %.1f dBFS%s\n",
           slot, slot*FDM_SLOT_HZ, (slot + 1)*FDM_SLOT_HZ, fs, g_fdm.bank.ntaps, bank_slots, level_dbfs,
           call_linear ? "; caller on linear converters" : "");
    return 0;
}

/* The frame side k is sent: its length header and what the line delivers,
   given the frame the other side transmitted.  A G.711 side sends and gets
   FRAME codewords; a linear side sends FRAME int16 samples and gets FRAME at
   8 kHz followed by 2*FRAME at 16 kHz.  Returns the payload size in bytes. */
/* --loop-noise-db X: the browser lab's analogue-loop model
   (web/modem-lab/dist/engine-pair.mjs loopLine): Gaussian noise of rms
   2500 x 10^(-X/20) added to each direction's expanded G.711 and requantised,
   as the codec at each end of an analogue loop does.  Same generator (an LCG,
   twelve uniforms), seeded per direction. */
static double g_burst_ratio[2];
static int g_burst_period = 25;  /* 500 ms, frames */
static long g_burst_age = -1;
static unsigned g_burst_count[2];
static double g_burst_signal_power[2], g_burst_noise_power[2];
static double g_loop_noise_rms[2];   /* [k]: noise into side k */
static uint32_t g_loop_state[2] = { 1234u ^ 0x1b873593u, 1234u ^ 0x5bd1e995u };

#define LOOP_ECHO_HISTORY 8192
static const double loop_echo_taps[] = {0.80, -0.45, 0.25};
static int g_loop_echo_delay = 144;
static struct {
    double gain;
    int16_t tx[LOOP_ECHO_HISTORY];
    uint32_t pos;
    double tx_power;
    double echo_power;
    unsigned clipped;
} g_loop_echo[2];

static double loop_echo_sample(int k, int16_t tx)
{
    uint32_t pos = g_loop_echo[k].pos++;
    double echo = 0.0;

    g_loop_echo[k].tx[pos & (LOOP_ECHO_HISTORY - 1)] = tx;
    for (size_t tap = 0; tap < sizeof(loop_echo_taps)/sizeof(loop_echo_taps[0]); tap++)
        echo += loop_echo_taps[tap] * g_loop_echo[k].tx[
            (pos - (uint32_t)g_loop_echo_delay - (uint32_t)tap) & (LOOP_ECHO_HISTORY - 1)];
    echo *= g_loop_echo[k].gain;
    g_loop_echo[k].tx_power += (double)tx * tx;
    g_loop_echo[k].echo_power += echo * echo;
    return echo;
}

static double loop_gaussian(int k)
{
    double sum = 0.0;

    for (int i = 0; i < 12; i++) {
        g_loop_state[k] = g_loop_state[k]*1664525u + 1013904223u;
        sum += (double) (g_loop_state[k] >> 8)/16777216.0 - 0.5;
    }
    return sum;
}

static size_t bearer(int k, const uint8_t *from, const uint8_t *local_tx, uint8_t *to)
{
    fdm_dir_t *d;
    float x[2*FRAME + 4];
    int nw, n;

    double burst_rms = 0.0;
    if (!g_fdm.on && g_burst_ratio[k] > 0.0 &&
        g_burst_age >= g_burst_period && g_burst_age % g_burst_period == 0) {
        double sum = 0.0;
        for (int i = 0; i < FRAME; ++i) {
            double v = g_fdm.alaw ? alaw_to_linear(from[i]) : ulaw_to_linear(from[i]);
            sum += v*v;
        }
        burst_rms = sqrt(sum/FRAME)*g_burst_ratio[k];
        g_burst_signal_power[k] += sum;
        ++g_burst_count[k];
    }
    if (!g_fdm.on && (burst_rms > 0.0 || g_loop_noise_rms[k] > 0.0 || g_loop_echo[k].gain > 0.0)) {
        for (int i = 0; i < FRAME; i++) {
            double v = g_fdm.alaw ? alaw_to_linear(from[i]) : ulaw_to_linear(from[i]);

            if (burst_rms > 0.0) {
                double noise = burst_rms*loop_gaussian(k);
                g_burst_noise_power[k] += noise*noise;
                v += noise;
            }
            if (g_loop_noise_rms[k] > 0.0)
                v += g_loop_noise_rms[k]*loop_gaussian(k);
            if (g_loop_echo[k].gain > 0.0) {
                int16_t tx = g_fdm.alaw ? alaw_to_linear(local_tx[i]) : ulaw_to_linear(local_tx[i]);

                v += loop_echo_sample(k, tx);
                if (v > 32767.0 || v < -32768.0)
                    g_loop_echo[k].clipped++;
            }
            int16_t q = (int16_t)(v > 32767.0 ? 32767 : v < -32768.0 ? -32768 : lrint(v));
            to[i] = g_fdm.alaw ? linear_to_alaw(q) : linear_to_ulaw(q);
        }
        return FRAME;
    }
    if (!g_fdm.on) {
        memcpy(to, from, FRAME);
        return FRAME;
    }
    d = &g_fdm.dir[k];
    nw = FRAME*g_fdm.bank.l;
    for (int i = 0; i < FRAME; i++) {
        float v;

        if (g_fdm.linear[1 - k]) {
            int16_t l;

            memcpy(&l, from + 2*i, sizeof(l));
            v = (float) l;
        } else {
            v = (float) (g_fdm.alaw ? alaw_to_linear(from[i]) : ulaw_to_linear(from[i]));
        }
        x[i] = v*g_fdm.gain;
    }
    memset(d->wide, 0, (size_t) nw*sizeof(float));
    fdm_slot_tx_run(&d->tx, x, FRAME, d->wide);
    for (int i = 0; i < nw; i++) {
        int16_t q = fdm_sat16(d->wide[i]);

        if (q == 32767 || q == -32768)
            g_fdm.clipped++;
        if (d->tap)
            fwrite(&q, sizeof(q), 1, d->tap);
        d->wide[i] = (float) q/g_fdm.gain;
    }
    n = fdm_slot_rx_run(&d->rx, d->wide, nw, x);
    if (g_fdm.linear[k]) {
        int16_t *out = (int16_t *) (void *) to;

        for (int i = 0; i < FRAME; i++)
            out[i] = fdm_sat16(i < n ? x[i] : 0.0f);
        n = fdm_slot_rx_run(&d->rx16, d->wide, nw, x);
        for (int i = 0; i < 2*FRAME; i++)
            out[FRAME + i] = fdm_sat16(i < n ? x[i] : 0.0f);
        return 3*FRAME*sizeof(int16_t);
    }
    for (int i = 0; i < FRAME; i++) {
        int16_t v = fdm_sat16(i < n ? x[i] : 0.0f);

        to[i] = g_fdm.alaw ? linear_to_alaw(v) : linear_to_ulaw(v);
    }
    return FRAME;
}


typedef struct {
    const char *name;
    int call;
    pid_t pid;
    int to_fd;          /* driver -> peer stdin */
    int from_fd;        /* peer stdout -> driver */
    int pty_fd;
    char pty_path[128];
    char log_path[128];
    const char *env[MAX_ENV];
    int n_env;
    const char *at[MAX_ENV];
    int n_at;
    const char *after[MAX_ENV];
    int n_after;
    const char *seq[MAX_ENV];
    int n_seq;
    const char *absent[MAX_ENV];
    int n_absent;
    const char *log_has[MAX_ENV];    /* --X-log: must appear in the engine's stderr log */
    int n_log_has;
    const char *log_not[MAX_ENV];    /* --X-nolog: must not */
    int n_log_not;
    char dte[131072];    /* everything read from the DTE side */
    size_t dte_len;
    char payload[65537];
    size_t payload_len;
    int connect_frame;  /* frame index CONNECT was seen, -1 if not */
    int sent;
    size_t sent_len;    /* payload octets the PTY has accepted so far */
    int payload_received_frame; /* peer's whole payload received, -1 until then */
    int linear;         /* --fdm-call-linear: an analogue modem's converters */
} side_t;

static int read_full(int fd, void *buf, size_t len)
{
    size_t got = 0;

    while (got < len) {
        ssize_t n = read(fd, (char *) buf + got, len - got);

        if (n < 0 && errno == EINTR)
            continue;
        if (n <= 0)
            return -1;
        got += (size_t) n;
    }
    return 0;
}

static int write_full(int fd, const void *buf, size_t len)
{
    size_t done = 0;

    while (done < len) {
        ssize_t n = write(fd, (const char *) buf + done, len - done);

        if (n < 0 && errno == EINTR)
            continue;
        if (n <= 0)
            return -1;
        done += (size_t) n;
    }
    return 0;
}

/* --delay-frames N: each direction of the line is N whole frames (20 ms
   each) long, as a SIP path's playout and packetisation make it.  The pair
   is otherwise sample-synchronous with no delay at all, which hid a V.90
   startup fault that only a round trip of 40 ms more shows (multi_line_test,
   2026-11-12).  --delay-to-call / --delay-to-answer set one direction. */
#define MAX_DELAY_FRAMES 50
static int g_delay_frames[2];   /* [k]: frames of delay into side k */
static uint8_t g_delay_ring[2][MAX_DELAY_FRAMES][2*FRAME];
static int g_delay_pos[2];

static void delay_init(int alaw)
{
    for (int k = 0; k < 2; k++)
        for (int f = 0; f < MAX_DELAY_FRAMES; f++)
            memset(g_delay_ring[k][f], alaw ? 0xD5 : 0xFF, 2*FRAME);
}

/* The frame side k hears now: what the other side sent g_delay_frames ago. */
static const uint8_t *delay_line(int k, const uint8_t *from)
{
    uint8_t *slot;

    if (g_delay_frames[k] <= 0)
        return from;
    slot = g_delay_ring[k][g_delay_pos[k]];
    {
        static uint8_t out[2][2*FRAME];

        memcpy(out[k], slot, 2*FRAME);
        memcpy(slot, from, 2*FRAME);
        g_delay_pos[k] = (g_delay_pos[k] + 1) % g_delay_frames[k];
        return out[k];
    }
}

/* One frame of the line for side k: send it what the other side transmitted,
   read back what it transmits next. */
static int exchange(side_t *side, int k, uint8_t tx[2][2*FRAME], uint8_t *next)
{
    uint8_t header[2] = { FRAME & 0xFF, FRAME >> 8 };
    uint8_t rx[3*FRAME*sizeof(int16_t)];
    size_t len = bearer(k, delay_line(k, tx[1 - k]), tx[k], rx);
    size_t back = side[k].linear ? FRAME*sizeof(int16_t) : FRAME;

    return write_full(side[k].to_fd, header, 2) || write_full(side[k].to_fd, rx, len)
        || read_full(side[k].from_fd, next, back);
}

#ifdef __EMSCRIPTEN__
/* The browser test suite has no processes: web/modem-lab/suite/suite_driver.c
 * starts the peer as a second WebAssembly instance and hands back file
 * descriptors that behave as the pipes and PTY do here (docs/labs.md). */
int suite_spawn(const char *name, const char *pty_path, const char *log_path,
                int call, int alaw, int linear, const char *const *env, int n_env,
                int *to_fd, int *from_fd);
#endif

static int spawn(side_t *s, int alaw)
{
#ifdef __EMSCRIPTEN__
    s->pid = 1;
    return suite_spawn(s->name, s->pty_path, s->log_path, s->call, alaw, s->linear,
                       s->env, s->n_env, &s->to_fd, &s->from_fd);
#endif
    int in[2], out[2];

    if (pipe(in) || pipe(out))
        return -1;
    s->pid = fork();
    if (s->pid < 0)
        return -1;
    if (s->pid == 0) {
        int log = open(s->log_path, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        const char *args[7];
        int n = 0;

        dup2(in[0], STDIN_FILENO);
        dup2(out[1], STDOUT_FILENO);
        if (log >= 0)
            dup2(log, STDERR_FILENO);
        close(in[1]);
        close(out[0]);
        setenv("ME_MEDIA_CLOCK", "1", 1);
        for (int i = 0; i < s->n_env; i++)
            putenv((char *) s->env[i]);
        args[n++] = "./v90_engine_peer";
        args[n++] = s->pty_path;
        if (s->call)
            args[n++] = "--call";
        if (alaw)
            args[n++] = "--alaw";
        if (s->linear)
            args[n++] = "--linear";
        args[n] = NULL;
        execv(args[0], (char *const *) args);
        perror("execv v90_engine_peer");
        _exit(127);
    }
    close(in[0]);
    close(out[1]);
    s->to_fd = in[1];
    s->from_fd = out[0];
    /* The other peer is forked later and must not inherit these: a stray
       copy of this one's stdin write end would keep it from ever seeing
       EOF. */
    fcntl(s->to_fd, F_SETFD, FD_CLOEXEC);
    fcntl(s->from_fd, F_SETFD, FD_CLOEXEC);
    return 0;
}

static int open_pty(side_t *s)
{
    /* 10 s, not 2: at the head of a parallel fast.list run the x2 rows
     * failed here ("could not start"), passing alone in 0.7 s. */
    for (int i = 0; i < 1000; i++) {
        s->pty_fd = open(s->pty_path, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (s->pty_fd >= 0)
            return 0;
        usleep(10000);
    }
    return -1;
}

static void poll_dte(side_t *s, int frame)
{
    for (;;) {
        char buf[1024];
        ssize_t n = read(s->pty_fd, buf, sizeof(buf));

        if (n <= 0)
            break;
        if (s->dte_len + (size_t) n < sizeof(s->dte) - 1) {
            memcpy(s->dte + s->dte_len, buf, (size_t) n);
            s->dte_len += (size_t) n;
            s->dte[s->dte_len] = '\0';
        }
    }
    if (s->connect_frame < 0 && strstr(s->dte, "CONNECT"))
        s->connect_frame = frame;
}

/* Last "closed loop:" summary line the peer printed. */
static void final_line(const side_t *s, char *out, size_t max)
{
    FILE *f = fopen(s->log_path, "r");
    char line[512];

    out[0] = '\0';
    if (!f)
        return;
    while (fgets(line, sizeof(line), f))
        if (strncmp(line, "closed loop:", 12) == 0)
            snprintf(out, max, "%s", line);
    fclose(f);
}

/* After the call phase: keep exchanging audio (`n` frames) so a command that
 * puts something on the line (\B) is carried to the far end. */
static void pump_frames(side_t *side, uint8_t tx[2][2*FRAME], int n, int tag)
{
    for (int i = 0; i < n; i++) {
        uint8_t next[2][2*FRAME];

        for (int k = 0; k < 2; k++) {
            if (exchange(side, k, tx, next[k]))
                return;
        }
        memcpy(tx, next, sizeof(next));
        for (int k = 0; k < 2; k++)
            poll_dte(&side[k], tag);
        usleep(1000);
    }
}

int main(int argc, char **argv)
{
    side_t side[2];
    int alaw = 0;
    double seconds = 40.0;
    double hold_seconds = 0.0;
    double after_hold_seconds = 0.0;
    int payload_on_connect = 0;
    double dte_stall_seconds = 0.0;
    int stall_until = -1;
    const char *expect = NULL;
    const char *expect_connect = NULL;
    double max_connect_gap_ms = -1.0;
    uint8_t tx[2][2*FRAME];     /* a linear side's are int16 */
    int frames;
    int failed = 0;
    int done_frame = -1;
    int expect_hangup = 0;
    int no_connect = 0;
    int payload_lines = 12;
    const char *payload_printable = NULL;
    int payload_reps = 4;
    int payload_first = 0;
    int payload_exact = 0;
    int payload_random_bytes = 0;
    int payload_start_frame = -1;
    int fax_hdlc = 0;
    int fdm_slot = -1, fdm_rate = 96000, fdm_taps = 96, fdm_bank_slots = 0;
    float fdm_level = -20.0f;
    const char *fdm_tap = NULL;
    int fdm_call_linear = 0;
    double gap_ms = 0.0, gap_after_ms = 1000.0;
    double gap_hangup_lo = -1.0, gap_hangup_hi = -1.0;
    int gap_start = -1, gap_end = -1;      /* frames, for grading */
    long gap_s0 = -1, gap_s1 = -1;          /* samples: the silence itself */
    int gap_insert = 0, gap_tx = 0;        /* mute caller TX by default */

    memset(side, 0, sizeof(side));
    side[0].name = "call";
    side[0].call = 1;
    side[1].name = "answer";
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--alaw")) {
            alaw = 1;
            g_fdm.alaw = 1;
        } else if (!strcmp(argv[i], "--seconds") && i + 1 < argc) {
            seconds = atof(argv[++i]);
        } else if (!strcmp(argv[i], "--payload-on-connect")) {
            payload_on_connect = 1;
        } else if (!strcmp(argv[i], "--hold-seconds") && i + 1 < argc) {
            hold_seconds = atof(argv[++i]);
        } else if (!strcmp(argv[i], "--after-hold-seconds") && i + 1 < argc) {
            after_hold_seconds = atof(argv[++i]);
        } else if (!strcmp(argv[i], "--expect") && i + 1 < argc) {
            expect = argv[++i];
        } else if (!strcmp(argv[i], "--expect-connect") && i + 1 < argc) {
            expect_connect = argv[++i];
        } else if (!strcmp(argv[i], "--max-connect-gap-ms") && i + 1 < argc) {
            char *end;
            const char *value = argv[++i];

            max_connect_gap_ms = strtod(value, &end);
            if (end == value || *end || !isfinite(max_connect_gap_ms)
                || max_connect_gap_ms < 0.0) {
                fprintf(stderr, "--max-connect-gap-ms needs a non-negative time\n");
                return 2;
            }
        } else if ((!strcmp(argv[i], "--call-at") || !strcmp(argv[i], "--answer-at")
                    || !strcmp(argv[i], "--both-at")) && i + 1 < argc) {
            int both = argv[i][2] == 'b';
            int which = argv[i][2] == 'c' ? 0 : 1;
            const char *cmd = argv[++i];

            for (int k = 0; k < 2; k++) {
                if ((both || k == which) && side[k].n_at < MAX_ENV)
                    side[k].at[side[k].n_at++] = cmd;
            }
        } else if ((!strcmp(argv[i], "--call-after") || !strcmp(argv[i], "--answer-after")
                    || !strcmp(argv[i], "--both-after")) && i + 1 < argc) {
            int both = argv[i][2] == 'b';
            int which = argv[i][2] == 'c' ? 0 : 1;
            const char *cmd = argv[++i];

            for (int k = 0; k < 2; k++) {
                if ((both || k == which) && side[k].n_after < MAX_ENV)
                    side[k].after[side[k].n_after++] = cmd;
            }
        } else if (!strcmp(argv[i], "--fdm-slot") && i + 1 < argc) {
            fdm_slot = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--fdm-rate") && i + 1 < argc) {
            fdm_rate = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--fdm-taps") && i + 1 < argc) {
            fdm_taps = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--fdm-bank-slots") && i + 1 < argc) {
            fdm_bank_slots = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--fdm-level-dbfs") && i + 1 < argc) {
            fdm_level = strtof(argv[++i], NULL);
        } else if (!strcmp(argv[i], "--fdm-tap") && i + 1 < argc) {
            fdm_tap = argv[++i];
        } else if (!strcmp(argv[i], "--fdm-call-linear")) {
            fdm_call_linear = 1;
        } else if (!strcmp(argv[i], "--dte-stall-seconds") && i + 1 < argc) {
            dte_stall_seconds = atof(argv[++i]);
        } else if ((!strcmp(argv[i], "--delay-frames")
                    || !strcmp(argv[i], "--delay-to-call")
                    || !strcmp(argv[i], "--delay-to-answer")) && i + 1 < argc) {
            int n = atoi(argv[i + 1]);

            if (n < 0 || n > MAX_DELAY_FRAMES) {
                fprintf(stderr, "%s must be 0..%d\n", argv[i], MAX_DELAY_FRAMES);
                return 2;
            }
            if (strcmp(argv[i], "--delay-to-answer"))
                g_delay_frames[0] = n;
            if (strcmp(argv[i], "--delay-to-call"))
                g_delay_frames[1] = n;
            i++;
        } else if ((!strcmp(argv[i], "--loop-noise-db")
                    || !strcmp(argv[i], "--loop-noise-to-call")
                    || !strcmp(argv[i], "--loop-noise-to-answer")) && i + 1 < argc) {
            double rms = 2500.0*pow(10.0, -atof(argv[i + 1])/20.0);

            if (strcmp(argv[i], "--loop-noise-to-answer"))
                g_loop_noise_rms[0] = rms;
            if (strcmp(argv[i], "--loop-noise-to-call"))
                g_loop_noise_rms[1] = rms;
            i++;
        } else if ((!strcmp(argv[i], "--burst-to-call") ||
                    !strcmp(argv[i], "--burst-to-answer")) && i + 1 < argc) {
            int k = !strcmp(argv[i], "--burst-to-answer");
            char *end;
            const char *arg = argv[++i];
            double db = strtod(arg, &end);
            if (end == arg || *end || !isfinite(db) || db < 0.0 || db > 80.0) {
                fprintf(stderr, "burst SNR must be 0..80 dB\n");
                return 2;
            }
            g_burst_ratio[k] = pow(10.0, -db/20.0);
        } else if (!strcmp(argv[i], "--burst-period-ms") && i + 1 < argc) {
            char *end;
            const char *arg = argv[++i];
            long ms = strtol(arg, &end, 10);
            if (end == arg || *end || ms < 40 || ms > 60000 || ms % 20) {
                fprintf(stderr, "burst period must be 40..60000 ms, multiple of 20\n");
                return 2;
            }
            g_burst_period = (int)(ms/20);
        } else if (!strcmp(argv[i], "--payload-exact")) {
            payload_first = payload_exact = 1;
        } else if (!strcmp(argv[i], "--payload-first")) {
            payload_first = 1;
        } else if ((!strcmp(argv[i], "--loop-echo-db")
                    || !strcmp(argv[i], "--loop-echo-to-call")
                    || !strcmp(argv[i], "--loop-echo-to-answer")) && i + 1 < argc) {
            char *end;
            const char *option = argv[i];
            const char *arg = argv[++i];
            double loss = strtod(arg, &end);
            double tap_power = 0.0;

            if (end == arg || *end || !isfinite(loss) || loss < 0.0 || loss > 100.0) {
                fprintf(stderr, "%s must be 0..100 dB\n", option);
                return 2;
            }
            for (size_t tap = 0; tap < sizeof(loop_echo_taps)/sizeof(loop_echo_taps[0]); tap++)
                tap_power += loop_echo_taps[tap] * loop_echo_taps[tap];
            double gain = pow(10.0, -loss/20.0)/sqrt(tap_power);
            if (strcmp(option, "--loop-echo-to-answer"))
                g_loop_echo[0].gain = gain;
            if (strcmp(option, "--loop-echo-to-call"))
                g_loop_echo[1].gain = gain;
        } else if (!strcmp(argv[i], "--loop-echo-delay") && i + 1 < argc) {
            char *end;
            const char *arg = argv[++i];
            long delay = strtol(arg, &end, 10);
            int max_delay = LOOP_ECHO_HISTORY - (int)(sizeof(loop_echo_taps)/sizeof(loop_echo_taps[0]));

            if (end == arg || *end || delay < 0 || delay > max_delay) {
                fprintf(stderr, "--loop-echo-delay must be 0..%d samples\n", max_delay);
                return 2;
            }
            g_loop_echo_delay = (int)delay;
        } else if (!strcmp(argv[i], "--gap-ms") && i + 1 < argc) {
            gap_ms = atof(argv[++i]);
        } else if (!strcmp(argv[i], "--gap-to-call")) {
            gap_tx = 1;
        } else if (!strcmp(argv[i], "--gap-insert")) {
            /* The gap is INSERTED, not substituted: everything after it
               arrives gap-ms late, as when a fixed jitter buffer underruns,
               plays fill, then plays the late packet (122f34c7). */
            gap_insert = 1;
        } else if (!strcmp(argv[i], "--gap-after-ms") && i + 1 < argc) {
            gap_after_ms = atof(argv[++i]);
        } else if (!strcmp(argv[i], "--gap-hangup-s") && i + 2 < argc) {
            gap_hangup_lo = atof(argv[++i]);
            gap_hangup_hi = atof(argv[++i]);
        } else if (!strcmp(argv[i], "--fax-hdlc")) {
            fax_hdlc = 1;
        } else if (!strcmp(argv[i], "--expect-hangup")) {
            expect_hangup = 1;
        } else if (!strcmp(argv[i], "--payload-lines") && i + 1 < argc) {
            payload_lines = atoi(argv[++i]);
            if (payload_lines < 1 || payload_lines > 12)
                payload_lines = 12;
        } else if (!strcmp(argv[i], "--payload-random-bytes") && i + 1 < argc) {
            char *end;
            long n = strtol(argv[++i], &end, 10);
            if (*end || n < 1 || n > 65536) {
                fprintf(stderr, "--payload-random-bytes must be 1..65536\n");
                return 2;
            }
            payload_random_bytes = (int)n;
        } else if (!strcmp(argv[i], "--payload-printable") && i + 1 < argc) {
            payload_printable = argv[++i];
        } else if (!strcmp(argv[i], "--payload-reps") && i + 1 < argc) {
            payload_reps = atoi(argv[++i]);
            if (payload_reps < 1 || payload_reps > 128)
                payload_reps = 4;
        } else if (!strcmp(argv[i], "--expect-no-connect")) {
            no_connect = 1;
        } else if ((!strcmp(argv[i], "--call-expect") || !strcmp(argv[i], "--answer-expect")
                    || !strcmp(argv[i], "--both-expect")) && i + 1 < argc) {
            int both = argv[i][2] == 'b';
            int which = argv[i][2] == 'c' ? 0 : 1;
            const char *seq = argv[++i];

            for (int k = 0; k < 2; k++) {
                if ((both || k == which) && side[k].n_seq < MAX_ENV)
                    side[k].seq[side[k].n_seq++] = seq;
            }
        } else if ((!strcmp(argv[i], "--call-absent") || !strcmp(argv[i], "--answer-absent")
                    || !strcmp(argv[i], "--both-absent")) && i + 1 < argc) {
            int both = argv[i][2] == 'b';
            int which = argv[i][2] == 'c' ? 0 : 1;
            const char *str = argv[++i];

            for (int k = 0; k < 2; k++) {
                if ((both || k == which) && side[k].n_absent < MAX_ENV)
                    side[k].absent[side[k].n_absent++] = str;
            }
        } else if ((!strcmp(argv[i], "--call-log") || !strcmp(argv[i], "--answer-log")
                    || !strcmp(argv[i], "--both-log") || !strcmp(argv[i], "--call-nolog")
                    || !strcmp(argv[i], "--answer-nolog") || !strcmp(argv[i], "--both-nolog"))
                   && i + 1 < argc) {
            /* what the engine itself reported: needs VPCM_ME_VERBOSE=1 on that side */
            int no = strstr(argv[i], "nolog") != NULL;
            int both = argv[i][2] == 'b';
            int which = argv[i][2] == 'c' ? 0 : 1;
            const char *str = argv[++i];

            for (int k = 0; k < 2; k++) {
                if (!(both || k == which))
                    continue;
                if (no && side[k].n_log_not < MAX_ENV)
                    side[k].log_not[side[k].n_log_not++] = str;
                else if (!no && side[k].n_log_has < MAX_ENV)
                    side[k].log_has[side[k].n_log_has++] = str;
            }
        } else if ((!strcmp(argv[i], "--both-env") || !strcmp(argv[i], "--call-env")
                    || !strcmp(argv[i], "--answer-env")) && i + 1 < argc) {
            int both = argv[i][2] == 'b';
            int which = argv[i][2] == 'c' ? 0 : 1;
            const char *kv = argv[++i];

            for (int k = 0; k < 2; k++) {
                if ((both || k == which) && side[k].n_env < MAX_ENV)
                    side[k].env[side[k].n_env++] = kv;
            }
        } else {
            fprintf(stderr, "usage: %s [--alaw] [--seconds N] [--expect MOD] [--expect-connect RATE] "
                    "[--both-env K=V] [--call-env K=V] [--answer-env K=V]\n"
                    "       [--both-at CMD] [--call-at CMD] [--answer-at CMD]\n"
                    "       [--both-after CMD] [--call-after CMD] [--answer-after CMD] [--fax-hdlc]\n"
                    "       [--loop-echo-db DB | --loop-echo-to-call DB | --loop-echo-to-answer DB]\n"
                    "       [--burst-to-call DB | --burst-to-answer DB] [--burst-period-ms N]\n"
                    "       [--loop-echo-delay SAMPLES] [--max-connect-gap-ms MS]\n"
                    "       [--fdm-slot K [--fdm-rate HZ] [--fdm-taps P] [--fdm-bank-slots N]\n"
                    "        [--fdm-level-dbfs L] [--fdm-tap PATH] [--fdm-call-linear]]\n", argv[0]);
            return 2;
        }
    }

    if (payload_exact && (side[0].n_after || side[1].n_after || expect_hangup || no_connect)) {
        fprintf(stderr, "--payload-exact needs a connected transfer with no post-transfer AT commands\n");
        return 2;
    }
    if ((g_burst_ratio[0] || g_burst_ratio[1]) && fdm_slot >= 0) {
        fprintf(stderr, "burst impairment needs the direct G.711 bearer\n");
        return 2;
    }
    if (gap_ms > 0.0 && fdm_slot >= 0) {
        fprintf(stderr, "--gap-ms needs a byte-exact bearer, not --fdm-slot\n");
        return 2;
    }
    if ((g_loop_echo[0].gain > 0.0 || g_loop_echo[1].gain > 0.0) && fdm_slot >= 0) {
        fprintf(stderr, "Loop echo needs the direct G.711 bearer\n");
        return 2;
    }
    if ((g_delay_frames[0] || g_delay_frames[1]) && fdm_slot >= 0) {
        /* the delay line idles with G.711 silence, not linear samples */
        fprintf(stderr, "--delay-frames needs a byte-exact bearer, not --fdm-slot\n");
        return 2;
    }
    if (fdm_call_linear && fdm_slot < 0) {
        fprintf(stderr, "--fdm-call-linear needs --fdm-slot\n");
        return 2;
    }
    if (fdm_slot >= 0 && fdm_open(alaw, fdm_slot, fdm_rate, fdm_taps, fdm_bank_slots, fdm_level, fdm_tap,
                                  fdm_call_linear) != 0)
        return 2;
    side[0].linear = fdm_call_linear;
    signal(SIGPIPE, SIG_IGN);
    for (int k = 0; k < 2; k++) {
        side_t *s = &side[k];

        snprintf(s->pty_path, sizeof(s->pty_path), "/tmp/engine_pair_%d_%s", (int) getpid(), s->name);
        snprintf(s->log_path, sizeof(s->log_path), "/tmp/engine_pair_%d_%s.log", (int) getpid(), s->name);
        s->payload_len = 0;
        for (int line = 0; line < payload_lines; line++)
            s->payload_len += (size_t) snprintf(s->payload + s->payload_len,
                                                sizeof(s->payload) - s->payload_len,
                                                "%c%04d the quick brown fox jumps over the lazy dog\r\n",
                                                k ? 'A' : 'C', line);
        if (payload_printable) {
            /* (PREFIX + every printable ASCII octet + CRLF) x reps: the
               multi-line test's payload, back-to-back V.14 characters
               with no idle marks between them to resynchronise on. */
            s->payload_len = 0;
            for (int rep = 0; rep < payload_reps; rep++) {
                s->payload_len += (size_t) snprintf(s->payload + s->payload_len,
                                                    sizeof(s->payload) - s->payload_len,
                                                    "%s", payload_printable);
                for (int c = 32; c < 127; c++)
                    s->payload[s->payload_len++] = (char) c;
                s->payload[s->payload_len++] = '\r';
                s->payload[s->payload_len++] = '\n';
            }
            s->payload[s->payload_len] = '\0';
        }
        if (payload_random_bytes) {
            /* Independent deterministic full-octet streams, including NUL,
             * rather than repeated text which V.42bis can compress away.
             * Use ATS2=255 in tests to disable Hayes escape recognition. */
            uint32_t rng = k ? 0x9e3779b9u : 0x12345678u;
            s->payload_len = (size_t)payload_random_bytes;
            for (size_t i = 0; i < s->payload_len; ++i) {
                rng ^= rng << 13;
                rng ^= rng >> 17;
                rng ^= rng << 5;
                s->payload[i] = (char)(rng >> 24);
            }
            s->payload[s->payload_len] = '\0';
        }
        if (fax_hdlc) { s->payload_len = snprintf(s->payload,sizeof(s->payload),"%c Class 1 duplex HDLC payload",k ? 'A' : 'C'); }
        s->payload_received_frame = -1;
        s->connect_frame = -1;
        if (spawn(s, alaw) != 0 || open_pty(s) != 0) {
            fprintf(stderr, "could not start the %s side\n", s->name);
            return 1;
        }
    }

    /* DTE configuration before the call: each command must answer OK. */
    for (int k = 0; k < 2; k++) {
        for (int i = 0; i < side[k].n_at; i++) {
            char line[128];
            int n = snprintf(line, sizeof(line), "%s\r", side[k].at[i]);

            side[k].dte_len = 0;
            side[k].dte[0] = '\0';
            write_full(side[k].pty_fd, line, (size_t) n);
            for (int w = 0; w < 100 && !strstr(side[k].dte, "OK") && !strstr(side[k].dte, "ERROR"); w++) {
                usleep(10000);
                poll_dte(&side[k], -1);
            }
            if (!strstr(side[k].dte, "OK")) {
                printf("  %-6s FAIL: %s did not answer OK\n", side[k].name, side[k].at[i]);
                return 1;
            }
        }
        side[k].dte_len = 0;
        side[k].dte[0] = '\0';
        side[k].connect_frame = -1;
    }

    for (int k = 0; k < 2; k++)
        memset(tx[k], side[k].linear ? 0 : alaw ? 0xD5 : 0xFF, sizeof(tx[k]));
    delay_init(alaw);
    frames = (int) (seconds * 8000.0 / FRAME);
    for (int f = 0; f < frames; f++) {
        uint8_t next[2][2*FRAME];

        g_burst_age = payload_start_frame < 0 ? -1 : f - payload_start_frame;
        /* --gap-ms: the destination hears digital silence instead;
           with --gap-insert the transmitter's audio after the gap stays
           delayed by its length for the rest of the call. */
        if (gap_insert) {
            static uint8_t fifo[2*8000 + FRAME];
            static long head, count;
            uint8_t out[FRAME];

            for (long n = 0; n < FRAME; n++) {
                fifo[(head + count) % sizeof(fifo)] = tx[gap_tx][n];
                count++;
            }
            for (long n = 0; n < FRAME; n++) {
                long at = (long) f*FRAME + n;

                if (gap_s0 >= 0 && at >= gap_s0 && at < gap_s1) {
                    out[n] = alaw ? 0xD5 : 0xFF;
                } else {
                    out[n] = fifo[head];
                    head = (head + 1) % (long) sizeof(fifo);
                    count--;
                }
            }
            memcpy(tx[gap_tx], out, FRAME);
        } else {
            for (long n = 0; gap_s0 >= 0 && n < FRAME; n++)
                if ((long) f*FRAME + n >= gap_s0 && (long) f*FRAME + n < gap_s1)
                    tx[gap_tx][n] = alaw ? 0xD5 : 0xFF;
        }
        for (int k = 0; k < 2; k++) {
            if (exchange(side, k, tx, next[k])) {
                fprintf(stderr, "%s side stopped at frame %d\n", side[k].name, f);
                failed = 1;
                break;
            }
        }
        if (failed)
            break;
        memcpy(tx, next, sizeof(tx));

        for (int k = 0; k < 2; k++) {
            side_t *s = &side[k];

            if (k == 0 || f >= stall_until)
                poll_dte(s, f);
            /* Half a second after both ends report CONNECT, each DTE sends;
               with --payload-on-connect, as soon as its own end does. */
            if (!s->sent && (payload_on_connect ? s->connect_frame >= 0
                             : (side[0].connect_frame >= 0 && side[1].connect_frame >= 0
                                && f > side[0].connect_frame + 25 && f > side[1].connect_frame + 25))) {
                if (payload_start_frame < 0)
                    payload_start_frame = f;
                if (stall_until < 0)
                    stall_until = f + (int) (dte_stall_seconds*8000.0/FRAME);
                if (gap_ms > 0.0 && gap_start < 0) {
                    /* Sample-accurate: a datapump hold must come out on
                       the right T/2 parity whatever the gap's length. */
                    gap_s0 = (long) f*FRAME + lround(gap_after_ms*8.0);
                    gap_s1 = gap_s0 + lround(gap_ms*8.0);
                    gap_start = (int) (gap_s0/FRAME);
                    gap_end = (int) ((gap_s1 + FRAME - 1)/FRAME);
                }
                /* The PTY is non-blocking and holds about 1 KB: a longer
                   payload goes in as the engine drains it, frame by frame. */
                ssize_t n = write(s->pty_fd, s->payload + s->sent_len,
                                  s->payload_len - s->sent_len);

                if (n > 0)
                    s->sent_len += (size_t) n;
                if (s->sent_len >= s->payload_len) {
                    if (fax_hdlc) { const uint8_t end[2] = {0x10,0x03}; write_full(s->pty_fd,end,2); }
                    s->sent = 1;
                }
            }
        }
        if (expect_hangup && (strstr(side[0].dte, "NO CARRIER") || strstr(side[1].dte, "NO CARRIER"))) {
            done_frame = f;
            break;
        }
        for (int k = 0; k < 2; ++k)
            if (side[1-k].sent && side[k].payload_received_frame < 0
                && memmem(side[k].dte, side[k].dte_len, side[1-k].payload, side[1-k].payload_len))
                side[k].payload_received_frame = f;
        if (side[0].payload_received_frame >= 0 && side[1].payload_received_frame >= 0) {
            done_frame = f;
            break;
        }
        /* Each peer moves DTE bytes between its PTY and the engine on a
           reader thread.  Run the line at ~10x real time once data mode is
           up, so that thread is not starved by a frame loop that would
           otherwise do 40 s of audio in two. */
        if (side[0].connect_frame >= 0 && side[1].connect_frame >= 0)
            usleep(2000);
        else if ((f & 7) == 0)
            usleep(1000);
    }

    g_burst_age = -1; /* no further hits during post-transfer commands */
    for (int k = 0; k < 2; ++k) {
        if (g_burst_ratio[k] > 0.0) {
            printf("  burst %s: %u hits (%u samples), measured %.2f dB SNR before codec\n",
                   side[k].name, g_burst_count[k], FRAME*g_burst_count[k],
                   g_burst_noise_power[k] > 0.0 ?
                       10.0*log10(g_burst_signal_power[k]/g_burst_noise_power[k]) : -1.0);
            if (!g_burst_count[k] || g_burst_noise_power[k] <= 0.0)
                failed = 1;
        }
    }
    if (payload_random_bytes && payload_start_frame >= 0) {
        for (int k = 0; k < 2; ++k) {
            if (side[1-k].payload_received_frame < 0) continue;
            double elapsed = (side[1-k].payload_received_frame - payload_start_frame + 1)*FRAME/8000.0;
            printf("  random binary %s -> %s: %d bytes in %.2f simulated seconds "
                   "(%.0f payload bit/s, including framing/startup overhead)\n",
                   side[k].name, side[1-k].name, payload_random_bytes, elapsed,
                   payload_random_bytes*8.0/elapsed);
        }
    }

    /* --hold-seconds: stay in data mode before grading, so a bit dump
       (DS_TX_BIT_DUMP / DS_RX_BIT_DUMP) covers more than the payload. */
    if (hold_seconds > 0)
        pump_frames(side, tx, (int) (hold_seconds*8000.0/FRAME), frames);

    if (max_connect_gap_ms >= 0.0) {
        if (side[0].connect_frame < 0 || side[1].connect_frame < 0) {
            printf("  FAIL: both DTEs must report CONNECT to measure the gap\n");
            failed = 1;
        } else {
            double gap = fabs((double)side[0].connect_frame - side[1].connect_frame)*FRAME/8.0;

            if (gap > max_connect_gap_ms) {
                printf("  FAIL: CONNECT gap %.0f ms exceeds %.0f ms\n", gap, max_connect_gap_ms);
                failed = 1;
            }
        }
    }

    /* Questions for the DTE to ask after the call phase (ATI6...).  The peers
       are still running; the AT interpreter is on their PTY reader thread, so
       it answers without the frame loop. */
    for (int k = 0; k < 2; k++) {
        side_t *s = &side[k];

        if (s->n_after == 0)
            continue;
        /* Keep the line running (a break sent by the previous side's command
           has to cross it before this side can be asked about it). */
        pump_frames(side, tx, 60, frames);
        poll_dte(s, frames);
        if (s->connect_frame >= 0 && !strstr(s->dte, "NO CARRIER")) {
            size_t mark = s->dte_len;

            /* V.250 TIES: a second of silence, "+++", a second of silence. */
            usleep(1100000);
            write_full(s->pty_fd, "+++", 3);
            for (int w = 0; w < 300 && !strstr(s->dte + mark, "OK"); w++) {
                usleep(10000);
                poll_dte(s, frames);
            }
        }
        for (int i = 0; i < s->n_after; i++) {
            char line[128];
            int n = snprintf(line, sizeof(line), "%s\r", s->after[i]);
            size_t mark = s->dte_len;

            write_full(s->pty_fd, line, (size_t) n);
            for (int w = 0; w < 200 && !strstr(s->dte + mark, "OK\r")
                 && !strstr(s->dte + mark, "ERROR"); w++) {
                pump_frames(side, tx, 2, frames);
                usleep(10000);
                poll_dte(s, frames);
            }
            pump_frames(side, tx, 40, frames);   /* 0.8 s: the command's effect crosses the line */
        }
    }

    /* An AT command can return OK before its on-wire exchange finishes. */
    if (after_hold_seconds > 0)
        pump_frames(side, tx, (int)(after_hold_seconds*8000.0/FRAME), frames);

    for (int k = 0; k < 2; k++) {
        close(side[k].to_fd);
        waitpid(side[k].pid, NULL, 0);
        poll_dte(&side[k], frames);
    }

    printf("engine pair (%s):", alaw ? "A-law" : "u-law");
    for (int i = 1; i < argc; i++)
        printf(" %s", argv[i]);
    if (g_loop_echo[0].gain > 0.0 || g_loop_echo[1].gain > 0.0) {
        printf("\n  hybrid echo: %d samples (%.2f ms) bulk delay", g_loop_echo_delay,
               g_loop_echo_delay/8.0);
        for (int k = 0; k < 2; k++) {
            if (g_loop_echo[k].echo_power > 0.0)
                printf("\n  %s  measured return loss %.2f dB before codec, %u clipped samples",
                       side[k].name, 10.0*log10(g_loop_echo[k].tx_power/g_loop_echo[k].echo_power),
                       g_loop_echo[k].clipped);
        }
    }
    printf("\n  %s\n", no_connect ? "fixed modes that must not meet"
                   : expect_hangup ? (done_frame >= 0 ? (gap_start >= 0 ? "call ended after the gap" : "call ended without payload") : "call did NOT end")
                                   : (done_frame >= 0 ? "payload exchanged" : "payload NOT exchanged"));
    if (expect_hangup && done_frame < 0)
        failed = 1;
    if (gap_start >= 0)
        printf("  gap: %.3f ms %s the %s side from %.4f s%s\n", gap_ms,
               gap_insert ? "inserted into" : "into", gap_tx ? "calling" : "answering",
               gap_s0 / 8000.0, done_frame >= 0 && done_frame < gap_start
               ? " (call over before it began)" : "");
    /* A short gap is only tested if the payload was still crossing it. */
    if (gap_ms > 0.0 && !expect_hangup && (gap_start < 0 || done_frame < gap_end)) {
        printf("  FAIL: the payload was not still in flight when the gap ended\n");
        failed = 1;
    }
    if (gap_hangup_lo >= 0.0) {
        double after = gap_start >= 0 && done_frame >= gap_start && expect_hangup
                     ? ((long) done_frame*FRAME - gap_s0) / 8000.0 : -1.0;

        printf("  first NO CARRIER %.2f s after the gap began (want %.2f-%.2f)\n",
               after, gap_hangup_lo, gap_hangup_hi);
        if (after < gap_hangup_lo || after > gap_hangup_hi)
            failed = 1;
    }
    if (g_fdm.on) {
        printf("  FDM bearer: %ld clipped wideband samples\n", g_fdm.clipped);
        for (int k = 0; k < 2; k++)
            if (g_fdm.dir[k].tap)
                fclose(g_fdm.dir[k].tap);
    }
    for (int k = 0; k < 2; k++) {
        side_t *s = &side[k];
        char fin[512];
        const char *c = strstr(s->dte, "CONNECT");
        char conn[64] = "none";

        if (c)
            sscanf(c, "%63[^\r\n]", conn);
        final_line(s, fin, sizeof(fin));
        printf("  %-6s %s at %.2f s; %s", s->name, conn,
               s->connect_frame >= 0 ? s->connect_frame * FRAME / 8000.0 : -1.0,
               fin[0] ? fin : "no summary\n");
        if (no_connect && s->connect_frame >= 0) {
            printf("  %-6s FAIL: connected with a peer it cannot talk to\n", s->name);
            failed = 1;
        }
        if (!expect_hangup && !no_connect && s->connect_frame < 0)
            failed = 1;
        if (payload_random_bytes && !expect_hangup && !no_connect
            && !strstr(fin, "state=DATA ")) {
            printf("  %-6s FAIL: binary transfer did not finish in DATA\n", s->name);
            failed = 1;
        }
        /* AT results can follow a binary payload containing NULs. */
        for (int q = 0; q < s->n_absent; q++) {
            if (memmem(s->dte, s->dte_len, s->absent[q], strlen(s->absent[q]))) {
                printf("  %-6s FAIL: DTE stream contains \"%s\"\n", s->name, s->absent[q]);
                failed = 1;
            }
        }
        for (int q = 0; q < s->n_seq; q++) {
            char seq[256];
            char *tok, *save = NULL;
            const char *at = s->dte;
            int ok = 1;

            snprintf(seq, sizeof(seq), "%s", s->seq[q]);
            for (tok = strtok_r(seq, "|", &save); tok; tok = strtok_r(NULL, "|", &save)) {
                size_t len = strlen(tok);
                const char *hit = memmem(at, s->dte_len - (size_t)(at - s->dte), tok, len);

                if (!hit) {
                    ok = 0;
                    break;
                }
                at = hit + len;
            }
            if (!ok) {
                printf("  %-6s FAIL: DTE stream lacks \"%s\" (in order)\n", s->name, s->seq[q]);
                failed = 1;
            }
        }
        if (s->n_log_has || s->n_log_not) {
            static char logbuf[1 << 20];
            size_t n = 0;
            FILE *lf = fopen(s->log_path, "r");

            if (lf) {
                n = fread(logbuf, 1, sizeof(logbuf) - 1, lf);
                fclose(lf);
            }
            logbuf[n] = '\0';
            for (int q = 0; q < s->n_log_has; q++)
                if (!strstr(logbuf, s->log_has[q])) {
                    printf("  %-6s FAIL: engine log lacks \"%s\"\n", s->name, s->log_has[q]);
                    failed = 1;
                }
            for (int q = 0; q < s->n_log_not; q++)
                if (strstr(logbuf, s->log_not[q])) {
                    printf("  %-6s FAIL: engine log contains \"%s\"\n", s->name, s->log_not[q]);
                    failed = 1;
                }
        }
        if (expect && !expect_hangup && !no_connect) {
            char want[64];

            snprintf(want, sizeof(want), "modulation=%s ", expect);
            if (!strstr(fin, want)) {
                printf("  %-6s FAIL: expected %s\n", s->name, want);
                failed = 1;
            }
        }
        if (expect_connect && !expect_hangup && !no_connect) {
            char want[64];
            const char *hit;
            size_t wl;

            /* The rate, then the end of the line or a Courier &A suffix. */
            snprintf(want, sizeof(want), "CONNECT %s", expect_connect);
            wl = strlen(want);
            hit = strstr(s->dte, want);
            while (hit && hit[wl] != '\r' && hit[wl] != '/')
                hit = strstr(hit + 1, want);
            if (!hit) {
                printf("  %-6s FAIL: expected CONNECT %s\n", s->name, expect_connect);
                failed = 1;
            }
        }
        /* memmem, not strstr: a non-error-correcting DTE can be handed NULs
           before the payload -- an originator's MNP LRs after V.42
           detection fails (V.42 7.2.1.2, Appendix I) carry four. */
        if (!expect_hangup && !no_connect && !memmem(side[1-k].dte,side[1-k].dte_len,s->payload,s->payload_len)) {
            printf("  %-6s FAIL: its DTE text did not arrive intact at the %s side\n",
                   s->name, side[1 - k].name);
            failed = 1;
        } else if (payload_first && !expect_hangup && !no_connect) {
            /* The far DTE's stream: its CONNECT line, then this payload. */
            const side_t *f = &side[1 - k];
            const char *c = memmem(f->dte, f->dte_len, "CONNECT", 7);
            const char *eol = c ? memmem(c, f->dte_len - (size_t)(c - f->dte), "\r\n", 2) : NULL;
            size_t at = eol ? (size_t)(eol + 2 - f->dte) : f->dte_len;

            if (at + s->payload_len > f->dte_len
                || memcmp(f->dte + at, s->payload, s->payload_len)) {
                const char *hit = memmem(f->dte, f->dte_len, s->payload, s->payload_len);

                printf("  %-6s FAIL: %zd octets reached the %s DTE between CONNECT and its text\n",
                       s->name, hit ? (ssize_t)(hit - (f->dte + at)) : -1, f->name);
                failed = 1;
            } else if (payload_exact && at + s->payload_len != f->dte_len) {
                printf("  %-6s FAIL: %zu trailing octets reached the %s DTE\n",
                       s->name, f->dte_len - at - s->payload_len, f->name);
                failed = 1;
            }
        }
    }
    /* ENGINE_PAIR_DTE_DUMP=PREFIX writes each side's whole DTE stream to
       PREFIX.call and PREFIX.answer, for grading more than the head and tail
       printed below. */
    if (getenv("ENGINE_PAIR_DTE_DUMP")) {
        for (int k = 0; k < 2; k++) {
            char path[1024];
            snprintf(path, sizeof(path), "%s.%s", getenv("ENGINE_PAIR_DTE_DUMP"), side[k].name);
            FILE *f = fopen(path, "wb");
            if (f) { fwrite(side[k].dte, 1, side[k].dte_len, f); fclose(f); }
        }
    }
    if (failed) {
        for (int k = 0; k < 2; k++) {
            printf("  %s DTE received %zu bytes:\n", side[k].name, side[k].dte_len);
            fwrite(side[k].dte, 1, side[k].dte_len > 600 ? 600 : side[k].dte_len, stdout);
            if (side[k].dte_len > 600) {
                size_t tail = side[k].dte_len - 600 > 1200 ? 1200 : side[k].dte_len - 600;

                printf("\n  ... last %zu bytes:\n", tail);
                fwrite(side[k].dte + side[k].dte_len - tail, 1, tail, stdout);
            }
            printf("\n");
        }
        printf("  logs: %s %s\n", side[0].log_path, side[1].log_path);
        return 1;
    }
    if ((g_fdm.on && fdm_tap) || getenv("ENGINE_PAIR_KEEP_LOGS")) {
        /* a tapped channel-bank call is an experiment: keep its logs */
        printf("  logs: %s %s\n", side[0].log_path, side[1].log_path);
        return 0;
    }
    for (int k = 0; k < 2; k++)
        unlink(side[k].log_path);
    return 0;
}
