/*
 * dsvd_test.c -- DSVD voice beside two V.42 links joined by a bit pipe, against
 * the frames a USRobotics Sportster Vi sent (docs/dsvd.md), and the coders.
 */
#include "dsvd_voice.h"
#include "test_tmp.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int failures, checks;

#define CHECK(cond, ...) \
    do { \
        checks++; \
        if (!(cond)) { \
            printf("FAIL: "); printf(__VA_ARGS__); printf("  [%s:%d]\n", __FILE__, __LINE__); \
            failures++; \
        } \
    } while (0)

/* ---- the protocol against the Vi's own octets ------------------------- */

typedef struct {
    uint8_t sent[32][140];
    int len[32], n;
    int events[DSVD_EVENT_FAR_DOWN + 1];
    int voice, lost;
} side_t;

static int t_send(void *ctx, const uint8_t *f, int len)
{
    side_t *s = ctx;

    if (s->n < 32) {
        memcpy(s->sent[s->n], f, (size_t) len);
        s->len[s->n++] = len;
    }
    return 0;
}

static void t_event(void *ctx, dsvd_event_t e) { ((side_t *) ctx)->events[e]++; }

static void t_voice(void *ctx, const uint8_t *p, int len, int lost)
{
    (void) p;
    (void) len;
    ((side_t *) ctx)->voice++;
    ((side_t *) ctx)->lost += lost;
}

static bool sent(const side_t *s, int i, const uint8_t *f, size_t len)
{
    return s->n > i && s->len[i] == (int) len && !memcmp(s->sent[i], f, len);
}

static const uint8_t vi_xid[] = {
    0x83, 0xAF, 0x82, 0xFF, 0xFF, 6, 'D', 'S', 'V', 'D', '1', '0', 2, 1, 1, 5, 1, 0,
    6, 1, 2, 7, 1, 1, 8, 2, 0, 0x3C
};

static void start(dsvd_t *d, side_t *s, bool calling, const uint8_t *codecs, int n)
{
    dsvd_config_t cfg = { .calling_party = calling, .send = t_send, .event = t_event,
                          .voice = t_voice, .ctx = s };

    memcpy(cfg.codecs, codecs, (size_t) n);
    memset(s, 0, sizeof(*s));
    dsvd_init(d, &cfg);
    dsvd_link_up(d);
}

static void test_vi_calls(void)
{
    static const uint8_t all[] = { DSVD_CODEC_OPUS, DSVD_CODEC_GSM, DSVD_CODEC_TRUESPEECH };
    uint8_t voice[67] = { 0x83, 0x03, 3 };
    dsvd_t d;
    side_t s;

    start(&d, &s, false, all, 3);
    CHECK(s.n == 0, "an answerer offers nothing");
    dsvd_rx(&d, (const uint8_t[]) { 0x83, 0x7F }, 2);
    CHECK(s.n == 0, "no handset before the XID");
    dsvd_rx(&d, vi_xid, sizeof(vi_xid));
    CHECK(sent(&s, 0, vi_xid, sizeof(vi_xid)), "the XID comes back as it was");
    CHECK(d.codec == DSVD_CODEC_TRUESPEECH && s.events[DSVD_EVENT_NEGOTIATED] == 1, "TrueSpeech");
    dsvd_rx(&d, vi_xid, sizeof(vi_xid));
    CHECK(s.n == 2 && s.events[DSVD_EVENT_NEGOTIATED] == 1, "a repeated XID is only answered");

    dsvd_rx(&d, (const uint8_t[]) { 0x83, 0x7F }, 2);
    CHECK(sent(&s, 2, (const uint8_t[]) { 0x83, 0x73 }, 2), "UA to its handset");
    CHECK(s.events[DSVD_EVENT_RINGING] == 1 && !dsvd_talking(&d), "ringing");
    dsvd_rx(&d, voice, sizeof(voice));
    CHECK(s.voice == 0, "no speech before ours is up");
    dsvd_hook(&d, true);
    CHECK(sent(&s, 3, (const uint8_t[]) { 0x81, 0x7F }, 2), "our SABME");
    dsvd_tick(&d, 2000);
    CHECK(sent(&s, 4, (const uint8_t[]) { 0x81, 0x7F }, 2), "repeated until answered");
    dsvd_rx(&d, (const uint8_t[]) { 0x81, 0x73 }, 2);
    CHECK(dsvd_talking(&d) && s.events[DSVD_EVENT_TALKING] == 1, "talking");

    for (int i = 1; i < 100; i++) {
        voice[2] = (uint8_t) ((i & 31) << 1 | 1);
        if (i % 10)
            dsvd_rx(&d, voice, sizeof(voice));
    }
    CHECK(s.voice == 90 && s.lost == 9, "voice %d, lost %d", s.voice, s.lost);
    s.n = 0;
    CHECK(dsvd_send(&d, voice, 64) == 0 && s.sent[0][0] == 0x81 && s.sent[0][1] == 0x03
          && s.sent[0][2] == 1 && s.len[0] == 67, "our speech");
    CHECK(dsvd_send(&d, voice, DSVD_MAX_PACKET + 1) < 0, "too long");
    dsvd_rx(&d, (const uint8_t[]) { 0x83, 0x53 }, 2);
    CHECK(!dsvd_talking(&d) && s.events[DSVD_EVENT_FAR_DOWN] == 1 && s.sent[1][1] == 0x73, "put down");

    start(&d, &s, false, all, 2);
    dsvd_rx(&d, vi_xid, sizeof(vi_xid));
    CHECK(s.n == 0 && !d.codec, "without TrueSpeech the Vi gets no answer");
}

static void test_we_call(void)
{
    static const uint8_t ts[] = { DSVD_CODEC_TRUESPEECH };
    static const uint8_t gsm[] = { DSVD_CODEC_GSM, DSVD_CODEC_TRUESPEECH };
    static const uint8_t opus_gsm[] = { DSVD_CODEC_OPUS, DSVD_CODEC_GSM };
    dsvd_t a, b;
    side_t s, r;

    start(&a, &s, true, ts, 1);
    CHECK(sent(&s, 0, vi_xid, sizeof(vi_xid)), "our offer is the Vi's");
    for (int i = 0; i < 10; i++)
        dsvd_tick(&a, 1000);
    CHECK(s.n == 3 && s.events[DSVD_EVENT_REFUSED] == 1, "three offers, then no voice");
    dsvd_hook(&a, true);
    CHECK(s.n == 3, "nothing to lift");

    start(&a, &s, true, gsm, 2);
    start(&b, &r, false, opus_gsm, 2);
    dsvd_rx(&b, s.sent[0], s.len[0]);
    dsvd_rx(&a, r.sent[0], r.len[0]);
    CHECK(a.codec == DSVD_CODEC_GSM && b.codec == DSVD_CODEC_GSM, "the shared codec");
    /* A Vi returns what it does not know. */
    start(&a, &s, true, gsm, 2);
    dsvd_rx(&a, vi_xid, sizeof(vi_xid));
    CHECK(a.codec == DSVD_CODEC_TRUESPEECH, "no parameter 40h: TrueSpeech");

    /* No length in an XID may lead outside it. */
    for (size_t n = 0; n <= sizeof(vi_xid); n++)
        for (int v = 0; v < 256; v++) {
            uint8_t *f = malloc(n ? n : 1);

            memcpy(f, vi_xid, n);
            if (n > 13)
                f[n - 1 - (size_t) (v % 14)] = (uint8_t) v;
            start(&b, &r, false, gsm, 2);
            dsvd_rx(&b, f, (int) n);
            free(f);
        }
    checks++;
}

/* ---- the coders ------------------------------------------------------- */

static void test_codecs(void)
{
    for (int id = 1; id < DSVD_CODECS; id++) {
        dsvd_codec_t *c;
        int16_t in[960], out[DSVD_CODEC_MAX_PCM];
        uint8_t packet[DSVD_MAX_PACKET];
        double e = 0, best = 0;
        int rate, n;

        if (!dsvd_codec_available(id)) {
            printf("  %s: not in this build\n", dsvd_codec_name(id));
            continue;
        }
        CHECK((c = dsvd_codec_open(id)) != NULL, "%s opens", dsvd_codec_name(id));
        if (!c)
            continue;
        if (id == DSVD_CODEC_TRUESPEECH) {
            memset(packet, 0x55, sizeof(packet));
            CHECK(dsvd_codec_encode(c, in, packet) < 0, "no TrueSpeech encoder");
            CHECK(dsvd_codec_decode(c, packet, 64, out) == 480, "two frames");
            CHECK(dsvd_codec_decode(c, NULL, 0, out) == 480 && out[0] == 0, "a lost packet");
            dsvd_codec_close(c);
            continue;
        }
        rate = dsvd_codec_rate(c);
        n = rate * DSVD_CODEC_PACKET_MS / 1000;
        for (int k = 0; k < 20; k++) {
            double re = 0, im = 0;
            int len, got;

            for (int i = 0; i < n; i++)
                in[i] = (int16_t) lrint(8000 * sin(2 * M_PI * 600 * (k * n + i) / rate));
            len = dsvd_codec_encode(c, in, packet);
            CHECK(len > 0 && len <= DSVD_MAX_PACKET, "%s packet %d", dsvd_codec_name(id), len);
            got = dsvd_codec_decode(c, packet, len, out);
            CHECK(got == n, "%s gives %d of %d", dsvd_codec_name(id), got, n);
            if (k < 5)
                continue;
            for (int i = 0; i < n; i++) {
                e += (double) out[i] * out[i];
                re += out[i] * cos(2 * M_PI * 600 * i / rate);
                im += out[i] * sin(2 * M_PI * 600 * i / rate);
            }
            best += 2 * (re * re + im * im) / n;
        }
        printf("  %s: %.0f%% of the energy at the tone, level %.0f\n", dsvd_codec_name(id),
               100 * best / e, sqrt(2 * e / (15 * n)));
        CHECK(best / e > 0.95 && e / (15 * n) > 1.6e7 && e / (15 * n) < 6.4e7,
              "%s keeps a tone", dsvd_codec_name(id));
        CHECK(dsvd_codec_decode(c, NULL, 0, out) == n, "%s: a lost packet", dsvd_codec_name(id));
        dsvd_codec_close(c);
    }
}

/* ---- two links, data and voice together, bit errors --------------------- */

typedef struct { uint8_t next_tx, next_rx; long tx, rx, bad; } bytes_t;

static int get_bytes(void *ctx, uint8_t *msg, int max)
{
    bytes_t *b = ctx;

    for (int i = 0; i < max; i++)
        msg[i] = b->next_tx++;
    b->tx += max;
    return max;
}

static void put_bytes(void *ctx, const uint8_t *msg, int len)
{
    bytes_t *b = ctx;

    for (int i = 0; msg && i < len; i++, b->rx++)
        b->bad += msg[i] != b->next_rx++;
}

static void write_tone(const char *path, int seconds)
{
    uint8_t h[44] = "RIFF....WAVEfmt \20\0\0\0\1\0\1\0\x40\x1f\0\0\x80\x3e\0\0\2\0\20\0data";
    const uint32_t n = (uint32_t) seconds * 8000;
    FILE *f = fopen(path, "wb");

    for (int i = 0; i < 4; i++)
        h[40 + i] = (uint8_t) (n * 2 >> (8 * i));
    fwrite(h, 1, 44, f);
    for (uint32_t i = 0; i < n; i++) {
        int16_t s = (int16_t) lrint(8000 * sin(2 * M_PI * 600 * i / 8000));

        fwrite(&s, 2, 1, f);
    }
    fclose(f);
}

static void test_links(int codec, bool errors)
{
    char tx[600], rx[600];
    bytes_t bytes[2] = { { 0 } };
    v42_state_t *v42[2];
    static dsvd_voice_t v[2];
    struct { double e, m; long n; } heard = { 0, 0, 0 };
    int16_t pcm[160];
    long bits = 0;
    FILE *f;

    if (!dsvd_codec_available(codec))
        return;
    snprintf(tx, sizeof(tx), "%s", test_tmp("dsvd-tx.wav"));
    snprintf(rx, sizeof(rx), "%s", test_tmp("dsvd-rx.wav"));
    write_tone(tx, 5);
    for (int i = 0; i < 2; i++) {
        v42[i] = v42_init(NULL, i == 0, false, get_bytes, put_bytes, &bytes[i]);
        v42_restart(v42[i]);
        setenv(i ? "ME_DSVD_RX_WAV" : "ME_DSVD_TX_WAV", i ? rx : tx, 1);
        unsetenv(i ? "ME_DSVD_TX_WAV" : "ME_DSVD_RX_WAV");
        dsvd_voice_start(&v[i], v42[i], i == 0, codec, NULL);
        dsvd_voice_link_up(&v[i]);
    }
    for (int ms20 = 0; ms20 < 500; ms20++) {        /* 10 s at 28800 */
        for (int b = 0; b < 576; b++, bits++) {
            int x = v42_tx_bit(v42[0]), y = v42_tx_bit(v42[1]);

            if (errors && bits % 20011 == 0)
                x ^= 1;
            v42_rx_bit(v42[1], x);
            v42_rx_bit(v42[0], y);
        }
        /* The caller lifts after 1 s; the other end follows it. */
        dsvd_voice_tick(&v[0], 160, ms20 >= 50 ? 1 : 2);
        dsvd_voice_tick(&v[1], 160, 2);
    }
    CHECK(v[0].dsvd.codec == (dsvd_codec_id_t) codec && v[1].dsvd.codec == (dsvd_codec_id_t) codec,
          "%s agreed", dsvd_codec_name(codec));
    CHECK(v[0].dsvd.tx_packets >= 80 && v[1].dsvd.rx_packets + v[1].dsvd.rx_lost + 1 >= 80,
          "sent %u, received %u, lost %u", v[0].dsvd.tx_packets, v[1].dsvd.rx_packets,
          v[1].dsvd.rx_lost);
    CHECK(errors ? v[1].dsvd.rx_lost > 0 : v[1].dsvd.rx_lost == 0, "lost %u", v[1].dsvd.rx_lost);
    for (int i = 0; i < 2; i++) {
        CHECK(bytes[i].bad == 0 && bytes[i].rx > 15000, "data: %ld octets, %ld wrong",
              bytes[i].rx, bytes[i].bad);
        dsvd_voice_stop(&v[i]);
        v42_free(v42[i]);
    }
    f = fopen(rx, "rb");
    CHECK(f != NULL, "a recording");
    if (!f)
        return;
    fseek(f, 44, SEEK_SET);
    while (fread(pcm, 2, 160, f) == 160) {          /* 10 ms: six cycles */
        double re = 0, im = 0;

        for (int i = 0; i < 160; i++) {
            heard.e += (double) pcm[i] * pcm[i];
            re += pcm[i] * cos(2 * M_PI * 600 * i / 16000);
            im += pcm[i] * sin(2 * M_PI * 600 * i / 16000);
        }
        heard.m += 2 * (re * re + im * im) / 160;
        heard.n += 160;
    }
    fclose(f);
    CHECK(labs(heard.n - 80000) <= 1920, "%s: %ld samples of 80000", dsvd_codec_name(codec), heard.n);
    CHECK(heard.m / heard.e > (errors ? 0.8 : 0.93), "%s: tone %.2f", dsvd_codec_name(codec),
          heard.m / heard.e);
    unlink(tx);
    unlink(rx);
}

/* ---- microphone and loudspeaker, without a device ----------------------- */

static void test_ring(void)
{
    static dsvd_audio_t a;
    int16_t in[320], out[320];
    int gaps = 0, silent = 0;

    for (int i = 0; i < 320; i++)
        in[i] = (int16_t) (i + 1);
    dsvd_ring_put(&a.speaker, in, 320);
    dsvd_audio_play(&a, out, 320);
    CHECK(out[0] == 0 && dsvd_ring_have(&a.speaker) == 320, "waits for the target");
    for (int i = 0; i < 100; i++)
        dsvd_ring_put(&a.speaker, in, 320);
    CHECK(dsvd_ring_have(&a.speaker) == DSVD_RING, "full, not overrun");
    dsvd_audio_play(&a, out, 320);
    CHECK(dsvd_ring_have(&a.speaker) == DSVD_PLAY_TARGET - 320, "cut back to the target");
    dsvd_ring_get(&a.speaker, NULL, DSVD_RING);
    a.playing = false;

    /* 60 ms packets that come 0-40 ms late, a device 200 ppm slow, 5 min. */
    for (long t = 0, next = 0, k = 0; t < 300000; t++) {
        if (t == next) {
            for (int i = 0; i < 3; i++)
                dsvd_ring_put(&a.speaker, in, 320);
            k++;
            next = k * 60 + k * 7919 % 41;
        }
        if (t % 20 == 0 && (t / 20) % 5000 != 4999) {
            dsvd_audio_play(&a, out, 320);
            if (t > 1000) {
                silent += out[319] == 0;
                gaps += !a.playing;
            }
        }
        if (dsvd_ring_have(&a.speaker) > DSVD_PLAY_MAX + 960)
            gaps++;
    }
    CHECK(gaps == 0 && silent == 0, "%d gaps, %d silent", gaps, silent);
}

static void test_gate(void)
{
    static dsvd_gate_t g;
    int16_t pcm[DSVD_PACKET_PCM];
    unsigned r = 1;
    int sent_quiet = 0, sent_loud = 0, firsts = 0;

    /* Noise of 60 throughout; 1.2 s of a tone 30 dB up in every 6 s. */
    for (int k = 0; k < 500; k++) {
        const bool loud = k % 100 >= 50 && k % 100 < 70;
        bool first, send;

        for (int i = 0; i < DSVD_PACKET_PCM; i++) {
            r = r * 1103515245 + 12345;
            pcm[i] = (int16_t) ((int) (r >> 16) % 208 - 104
                                + (loud ? 2700 * sin(2 * M_PI * 300 * i / 16000) : 0));
        }
        send = dsvd_gate(&g, pcm, &first);
        g.have_before = !send;
        firsts += first;
        if (loud)
            sent_loud += send;
        else
            sent_quiet += send;
    }
    CHECK(sent_loud == 100 && firsts == 5, "loud %d of 100, starts %d", sent_loud, firsts);
    CHECK(sent_quiet <= 30, "%d quiet packets sent", sent_quiet);
}

/* A talks into its microphone and is heard from B's loudspeaker; B's own
 * microphone must stay shut, since B's handset only followed. */
static void test_live(int codec)
{
    static dsvd_audio_t audio[2];
    static dsvd_voice_t v[2];
    bytes_t bytes[2] = { { 0 } };
    v42_state_t *v42[2];
    bool b_mic = false, a_mic = false, early = false;
    double e = 0, m = 0;
    long spoken = 0, n = 0;

    if (!dsvd_codec_available(codec))
        return;
    memset(audio, 0, sizeof(audio));
    unsetenv("ME_DSVD_TX_WAV");
    unsetenv("ME_DSVD_RX_WAV");
    for (int i = 0; i < 2; i++) {
        audio[i].has_mic = audio[i].has_speaker = true;
        v42[i] = v42_init(NULL, i == 0, false, get_bytes, put_bytes, &bytes[i]);
        v42_restart(v42[i]);
        dsvd_voice_start(&v[i], v42[i], i == 0, codec, &audio[i]);
        dsvd_voice_link_up(&v[i]);
    }
    for (int k = 0; k < 500; k++) {
        const int handset = k >= 50 && k < 400 ? 1 : k < 50 ? 2 : 0;
        int16_t pcm[320];
        double re = 0, im = 0;

        for (int b = 0; b < 576; b++) {
            int x = v42_tx_bit(v42[0]), y = v42_tx_bit(v42[1]);

            v42_rx_bit(v42[1], x);
            v42_rx_bit(v42[0], y);
        }
        dsvd_voice_tick(&v[0], 160, handset);
        dsvd_voice_tick(&v[1], 160, 2);
        early |= k < 50 && (atomic_load(&audio[0].want_mic) || atomic_load(&audio[0].want_speaker));
        a_mic |= atomic_load(&audio[0].want_mic);
        b_mic |= atomic_load(&audio[1].want_mic);
        if (atomic_load(&audio[0].want_mic)) {
            /* half a second of quiet, then the tone */
            for (int i = 0; i < 320; i++, spoken++)
                pcm[i] = (int16_t) (spoken < 8000 ? spoken % 7 : 8000 * sin(2 * M_PI * 600 * spoken / 16000));
            dsvd_ring_put(&audio[0].mic, pcm, 320);
        }
        if (!atomic_load(&audio[1].want_speaker))
            continue;
        dsvd_audio_play(&audio[1], pcm, 320);
        if (pcm[0] == 0 && pcm[319] == 0)
            continue;
        for (int i = 0; i < 320; i++) {
            e += (double) pcm[i] * pcm[i];
            re += pcm[i] * cos(2 * M_PI * 600 * i / 16000);
            im += pcm[i] * sin(2 * M_PI * 600 * i / 16000);
        }
        m += 2 * (re * re + im * im) / 320;
        n += 320;
    }
    CHECK(!early && a_mic, "the devices wait for the handsets");
    CHECK(!b_mic, "answering by itself must not open the microphone");
    CHECK(!atomic_load(&audio[0].want_mic) && !atomic_load(&audio[1].want_speaker),
          "off once the handset is down");
    CHECK(n > 60000 && m / e > 0.95, "%s: heard %.1f s, tone %.2f", dsvd_codec_name(codec),
          n / 16000.0, m / e);
    CHECK(bytes[1].bad == 0 && bytes[1].rx > 15000, "data beside it");
    for (int i = 0; i < 2; i++) {
        dsvd_voice_stop(&v[i]);
        v42_free(v42[i]);
    }
}

int main(void)
{
    test_vi_calls();
    test_we_call();
    test_codecs();
    for (int id = DSVD_CODEC_OPUS; id < DSVD_CODECS; id++) {
        test_links(id, false);
        test_links(id, true);
    }
    test_ring();
    test_gate();
    for (int id = DSVD_CODEC_OPUS; id < DSVD_CODECS; id++)
        test_live(id);
    printf("dsvd_test: %d checks, %d failures\n", checks, failures);
    return failures != 0;
}
