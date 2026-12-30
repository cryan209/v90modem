/* dsvd_voice.c -- see dsvd_voice.h. */
#include "dsvd_voice.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { RATE = DSVD_AUDIO_RATE, WAV_HEAD = 44, TX_MAX_S = 600 };

static void put32(uint8_t *p, uint32_t v)
{
    for (int i = 0; i < 4; i++)
        p[i] = (uint8_t) (v >> (8 * i));
}

static uint32_t get32(const uint8_t *p)
{
    return p[0] | (uint32_t) p[1] << 8 | (uint32_t) p[2] << 16 | (uint32_t) p[3] << 24;
}

/* A half-band low-pass, unity gain, windowed sinc (Hamming), Q15. */
static int16_t halfband(dsvd_halfband_t *f, int16_t in)
{
    static const int16_t side[8] = { 10367, -3216, 1664, -941, 523, -270, 127, -62 };
    int32_t sum;

    memmove(f->history, f->history + 1, sizeof(f->history) - sizeof(f->history[0]));
    f->history[30] = in;
    sum = 16384 * f->history[15];
    for (int i = 0; i < 8; i++)
        sum += side[i] * (f->history[14 - 2 * i] + f->history[16 + 2 * i]);
    sum = (sum + 16384) >> 15;
    return (int16_t) (sum > 32767 ? 32767 : sum < -32768 ? -32768 : sum);
}

static int16_t twice(int16_t s)
{
    return (int16_t) (s > 16383 ? 32767 : s < -16384 ? -32768 : 2 * s);
}

static void wav_header(uint8_t *h, uint32_t bytes)
{
    memcpy(h, "RIFF....WAVEfmt \20\0\0\0\1\0\1\0........\2\0\20\0data....", WAV_HEAD);
    put32(h + 4, bytes + WAV_HEAD - 8);
    put32(h + 24, RATE);
    put32(h + 28, RATE * 2);
    put32(h + 40, bytes);
}

/* 16-bit mono at 8 or 16 kHz, brought to 16. */
static void load_tx(dsvd_voice_t *v, const char *path)
{
    FILE *f = fopen(path, "rb");
    uint8_t h[24];
    uint32_t rate = 0;

    if (f && fread(h, 1, 12, f) == 12 && !memcmp(h, "RIFF", 4) && !memcmp(h + 8, "WAVE", 4)) {
        while (fread(h, 1, 8, f) == 8) {
            const uint32_t size = get32(h + 4);

            if (!memcmp(h, "fmt ", 4) && size >= 16 && size < 1024) {
                if (fread(h, 1, 16, f) != 16)
                    break;
                if (h[0] == 1 && h[1] == 0 && h[2] == 1 && h[14] == 16)
                    rate = get32(h + 4);
                fseek(f, (long) (size - 16 + (size & 1)), SEEK_CUR);
            } else if (!memcmp(h, "data", 4)) {
                const size_t step = rate == 8000 ? 2 : 1;
                size_t n = size / 2, got;
                int16_t *in;

                if (rate != 8000 && rate != RATE)
                    break;
                if (n > (size_t) rate * TX_MAX_S)
                    n = (size_t) rate * TX_MAX_S;
                in = malloc(n * 2 + 2);
                v->tx_pcm = malloc(n * step * 2 + 2);
                if (in && v->tx_pcm) {
                    dsvd_halfband_t fir = { { 0 } };

                    got = fread(in, 2, n, f);
                    for (size_t i = 0; i < got * step; i++)
                        v->tx_pcm[i] = step == 1 ? in[i]
                                     : halfband(&fir, i & 1 ? 0 : twice(in[i / 2]));
                    v->tx_len = got * step;
                }
                free(in);
                break;
            } else
                fseek(f, (long) (size + (size & 1)), SEEK_CUR);
        }
    }
    if (f)
        fclose(f);
    if (!v->tx_len)
        fprintf(stderr, "[ME] DSVD: %s is not a 16-bit mono WAV at 8 or 16 kHz\n", path);
}

static int cb_send(void *ctx, const uint8_t *frame, int len)
{
    return v42_tx_aux_frame(((dsvd_voice_t *) ctx)->v42, frame, len);
}

static void cb_frame(void *ctx, const uint8_t *frame, int len)
{
    dsvd_rx(&((dsvd_voice_t *) ctx)->dsvd, frame, len);
}

static void cb_event(void *ctx, dsvd_event_t event)
{
    static const char *const text[] = { "agreed", "not agreed", "far handset up: ringing",
                                        "voice path open", "far handset down" };
    dsvd_voice_t *v = ctx;

    fprintf(stderr, "[ME] DSVD: %s%s%s\n", text[event],
            event == DSVD_EVENT_NEGOTIATED ? ", " : "",
            event == DSVD_EVENT_NEGOTIATED ? dsvd_codec_name(v->dsvd.codec) : "");
    if (event == DSVD_EVENT_NEGOTIATED && !v->codec
        && !(v->codec = dsvd_codec_open(v->dsvd.codec)))
        fprintf(stderr, "[ME] DSVD: the coder did not start\n");
}

static void hear(dsvd_voice_t *v, const uint8_t *packet, int len)
{
    int16_t pcm[DSVD_CODEC_MAX_PCM], wide[2 * DSVD_CODEC_MAX_PCM];
    int n = dsvd_codec_decode(v->codec, packet, len, pcm);

    if (n <= 0)
        return;
    if (dsvd_codec_rate(v->codec) != RATE) {
        for (int i = 0; i < 2 * n; i++)
            wide[i] = halfband(&v->up, i & 1 ? 0 : twice(pcm[i / 2]));
        n *= 2;
    } else
        memcpy(wide, pcm, (size_t) n * 2);
    if (v->rx)
        async_capture_push(v->rx, wide, (size_t) n * 2);
    if (v->audio && v->audio->has_speaker)
        dsvd_ring_put(&v->audio->speaker, wide, (unsigned) n);
}

static void cb_voice(void *ctx, const uint8_t *packet, int len, int lost)
{
    dsvd_voice_t *v = ctx;

    if (!v->codec)
        return;
    while (lost-- > 0)
        hear(v, NULL, 0);
    hear(v, packet, len);
}

static void send_pcm(dsvd_voice_t *v, const int16_t *in)
{
    int16_t pcm[DSVD_PACKET_PCM];
    uint8_t packet[DSVD_MAX_PACKET];
    int len;

    memcpy(pcm, in, sizeof(pcm));
    if (dsvd_codec_rate(v->codec) != RATE)
        for (int i = 0; i < DSVD_PACKET_PCM; i++) {
            const int16_t s = halfband(&v->down, pcm[i]);

            if (!(i & 1))
                pcm[i / 2] = s;
        }
    len = dsvd_codec_encode(v->codec, pcm, packet);
    if (len > 0)
        dsvd_send(&v->dsvd, packet, len);
}

static void speak_file(dsvd_voice_t *v)
{
    int16_t pcm[DSVD_PACKET_PCM] = { 0 };
    size_t n = v->tx_len - v->tx_pos;

    if (n > DSVD_PACKET_PCM)
        n = DSVD_PACKET_PCM;
    memcpy(pcm, v->tx_pcm + v->tx_pos, n * 2);
    v->tx_pos += n;
    send_pcm(v, pcm);
}

bool dsvd_gate(dsvd_gate_t *g, const int16_t *pcm, bool *first)
{
    enum { QUIET = 40 * 40, HOLD = 6 };         /* 360 ms */
    double e = 0;
    bool loud;

    for (int i = 0; i < DSVD_PACKET_PCM; i++)
        e += (double) pcm[i] * pcm[i];
    e /= DSVD_PACKET_PCM;
    /* The floor falls at once and climbs 3 dB in 1.4 s, so that a noise that
       stays becomes the quiet. */
    g->floor = g->floor == 0 || e < g->floor ? e + 1 : g->floor * 1.03;
    loud = e > QUIET && e > 6 * g->floor;
    *first = loud && !g->hold && g->have_before;
    if (loud)
        g->hold = HOLD;
    else if (g->hold)
        g->hold--;
    return loud || g->hold;
}

static void speak_mic(dsvd_voice_t *v)
{
    int16_t pcm[DSVD_PACKET_PCM];

    while (dsvd_ring_have(&v->audio->mic) >= DSVD_PACKET_PCM) {
        bool first, send;

        dsvd_ring_get(&v->audio->mic, pcm, DSVD_PACKET_PCM);
        send = dsvd_gate(&v->gate, pcm, &first);
        if (first)
            send_pcm(v, v->gate.before);
        if (send)
            send_pcm(v, pcm);
        memcpy(v->gate.before, pcm, sizeof(pcm));
        v->gate.have_before = !send;
    }
}

static void ask_devices(dsvd_voice_t *v, bool mic, bool speaker)
{
    if (!v->audio)
        return;
    mic = mic && v->audio->has_mic;
    if (mic && !v->mic_open) {
        dsvd_ring_get(&v->audio->mic, NULL, DSVD_RING);
        memset(&v->gate, 0, sizeof(v->gate));
    }
    v->mic_open = mic;
    atomic_store(&v->audio->want_mic, mic);
    atomic_store(&v->audio->want_speaker, speaker && v->audio->has_speaker);
}

void dsvd_voice_start(dsvd_voice_t *v, v42_state_t *v42, bool calling_party, int codec,
                      dsvd_audio_t *audio)
{
    static const uint8_t any[] = { DSVD_CODEC_OPUS, DSVD_CODEC_G729A, DSVD_CODEC_GSM, DSVD_CODEC_ADPCM,
                                   DSVD_CODEC_TRUESPEECH };
    dsvd_config_t cfg = { .calling_party = calling_party, .send = cb_send, .event = cb_event,
                          .voice = cb_voice, .ctx = v };
    const char *rx = getenv("ME_DSVD_RX_WAV"), *tx = getenv("ME_DSVD_TX_WAV");
    int n = 0;

    dsvd_voice_stop(v);
    for (size_t i = 0; i < sizeof(any); i++)
        if ((codec == 0 || codec == any[i]) && dsvd_codec_available(any[i]))
            cfg.codecs[n++] = any[i];
    if (!n) {
        fprintf(stderr, "[ME] DSVD: this build has no %s\n", dsvd_codec_name(codec));
        return;
    }
    v->active = true;
    v->v42 = v42;
    v->audio = audio;
    dsvd_init(&v->dsvd, &cfg);
    v42_set_aux_handler(v42, cb_frame, v);
    if (tx && *tx)
        load_tx(v, tx);
    if (rx && *rx && strlen(rx) < sizeof(v->rx_path)
        && (v->rx = async_capture_open(rx, ASYNC_CAPTURE_DEFAULT_CAPACITY))) {
        uint8_t h[WAV_HEAD];

        strcpy(v->rx_path, rx);
        wav_header(h, 0);
        async_capture_push(v->rx, h, sizeof(h));
    }
}

void dsvd_voice_link_up(dsvd_voice_t *v)
{
    v->linked = true;       /* the link sends nothing before it has said so */
}

void dsvd_voice_tick(dsvd_voice_t *v, int samples, int handset)
{
    const int ms = (v->samples_to_ms + samples) / 8;

    if (!v->active)
        return;
    v->samples_to_ms = (v->samples_to_ms + samples) % 8;
    if (v->linked)
        dsvd_link_up(&v->dsvd);
    dsvd_tick(&v->dsvd, ms);
    dsvd_hook(&v->dsvd, handset == 1 || (handset == 2 && v->dsvd.far_up));
    if (!dsvd_talking(&v->dsvd) || !v->codec) {
        v->samples_to_packet = 0;
        ask_devices(v, false, false);
        return;
    }
    ask_devices(v, handset == 1 && dsvd_codec_speaks(v->dsvd.codec) && v->tx_pos == v->tx_len, true);
    if (v->tx_pos == v->tx_len) {
        if (v->mic_open)
            speak_mic(v);
        return;
    }
    for (v->samples_to_packet += samples; v->samples_to_packet >= 8 * DSVD_CODEC_PACKET_MS;
         v->samples_to_packet -= 8 * DSVD_CODEC_PACKET_MS)
        speak_file(v);
}

void dsvd_voice_stop(dsvd_voice_t *v)
{
    if (v->active && v->dsvd.codec)
        fprintf(stderr, "[ME] DSVD: %s, %u packets received, %u lost, %u sent\n",
                dsvd_codec_name(v->dsvd.codec), v->dsvd.rx_packets, v->dsvd.rx_lost,
                v->dsvd.tx_packets);
    if (v->active)
        v42_set_aux_handler(v->v42, NULL, NULL);
    ask_devices(v, false, false);
    if (v->rx) {
        async_capture_stats_t st;
        FILE *f;

        if (async_capture_close(v->rx, &st) == 0 && (f = fopen(v->rx_path, "r+b"))) {
            uint8_t h[WAV_HEAD];

            wav_header(h, (uint32_t) st.written_bytes - WAV_HEAD);
            fwrite(h, 1, sizeof(h), f);
            fclose(f);
        }
    }
    dsvd_codec_close(v->codec);
    free(v->tx_pcm);
    memset(v, 0, sizeof(*v));
}
