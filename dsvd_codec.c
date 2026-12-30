/* dsvd_codec.c -- see dsvd_codec.h. */
#include "dsvd_codec.h"

#include <stdlib.h>
#include <string.h>
#include <spandsp.h>
#ifdef DSVD_HAVE_G729A
#include "v70_g729a.h"
#endif
#ifdef DSVD_HAVE_OPUS
#include <opus.h>
#endif
#ifdef DSVD_HAVE_AVCODEC
#include <libavcodec/avcodec.h>
#endif

enum { TRUESPEECH_FRAME = 32, GSM_FRAME = 33, GSM_SAMPLES = 160, OPUS_RATE = 16000, OPUS_BPS = 12000 };

struct dsvd_codec {
    dsvd_codec_id_t id;
    int last_samples;           /* in the last packet, for a lost one */
    gsm0610_state_t *gsm_tx, *gsm_rx;
    g726_state_t *adpcm_tx, *adpcm_rx;
#ifdef DSVD_HAVE_OPUS
    OpusEncoder *opus_tx;
    OpusDecoder *opus_rx;
#endif
#ifdef DSVD_HAVE_AVCODEC
    AVCodecContext *av;
    AVPacket *av_packet;
    AVFrame *av_frame;
#endif
};

const char *dsvd_codec_name(dsvd_codec_id_t id)
{
    static const char *const names[DSVD_CODECS] = { "none", "TrueSpeech", "Opus", "GSM 06.10", "G.726-16", "G.729A" };

    return (unsigned) id < DSVD_CODECS ? names[id] : "?";
}

bool dsvd_codec_available(dsvd_codec_id_t id)
{
    switch (id) {
    case DSVD_CODEC_GSM:
    case DSVD_CODEC_ADPCM:
        return true;
#ifdef DSVD_HAVE_G729A
    case DSVD_CODEC_G729A:
        return true;
#endif
#ifdef DSVD_HAVE_OPUS
    case DSVD_CODEC_OPUS:
        return true;
#endif
#ifdef DSVD_HAVE_AVCODEC
    case DSVD_CODEC_TRUESPEECH:
        return avcodec_find_decoder(AV_CODEC_ID_TRUESPEECH) != NULL;
#endif
    default:
        return false;
    }
}

bool dsvd_codec_speaks(dsvd_codec_id_t id)
{
    return id != DSVD_CODEC_NONE && id != DSVD_CODEC_TRUESPEECH;
}

int dsvd_codec_rate(const dsvd_codec_t *c)
{
    return c->id == DSVD_CODEC_OPUS ? OPUS_RATE : 8000;
}

#ifdef DSVD_HAVE_AVCODEC
static bool open_truespeech(dsvd_codec_t *c)
{
    const AVCodec *codec = avcodec_find_decoder(AV_CODEC_ID_TRUESPEECH);

    if (!codec || !(c->av = avcodec_alloc_context3(codec)))
        return false;
    c->av->sample_rate = 8000;
    c->av->block_align = TRUESPEECH_FRAME;
    av_channel_layout_default(&c->av->ch_layout, 1);
    c->av_packet = av_packet_alloc();
    c->av_frame = av_frame_alloc();
    return c->av_packet && c->av_frame && avcodec_open2(c->av, codec, NULL) == 0
        && av_new_packet(c->av_packet, TRUESPEECH_FRAME) == 0;
}

static int decode_truespeech(dsvd_codec_t *c, const uint8_t *packet, int len, int16_t *pcm)
{
    int out = 0;

    for (int i = 0; i + TRUESPEECH_FRAME <= len; i += TRUESPEECH_FRAME) {
        if (av_packet_make_writable(c->av_packet) < 0)
            return -1;
        memcpy(c->av_packet->data, packet + i, TRUESPEECH_FRAME);
        if (avcodec_send_packet(c->av, c->av_packet) < 0)
            return -1;
        while (avcodec_receive_frame(c->av, c->av_frame) == 0) {
            const int n = c->av_frame->nb_samples;

            if (out + n <= DSVD_CODEC_MAX_PCM) {
                memcpy(pcm + out, c->av_frame->data[0], (size_t) n * 2);
                out += n;
            }
            av_frame_unref(c->av_frame);
        }
    }
    return out;
}
#endif

dsvd_codec_t *dsvd_codec_open(dsvd_codec_id_t id)
{
    dsvd_codec_t *c = calloc(1, sizeof(*c));
    bool ok = false;

    if (!c)
        return NULL;
    c->id = id;
    c->last_samples = dsvd_codec_rate(c) * DSVD_CODEC_PACKET_MS / 1000;
    switch (id) {
    case DSVD_CODEC_GSM:
        c->gsm_tx = gsm0610_init(NULL, GSM0610_PACKING_VOIP);
        c->gsm_rx = gsm0610_init(NULL, GSM0610_PACKING_VOIP);
        ok = c->gsm_tx && c->gsm_rx;
        break;
    case DSVD_CODEC_ADPCM:
        c->adpcm_tx = g726_init(NULL, 16000, G726_ENCODING_LINEAR, G726_PACKING_LEFT);
        c->adpcm_rx = g726_init(NULL, 16000, G726_ENCODING_LINEAR, G726_PACKING_LEFT);
        ok = c->adpcm_tx && c->adpcm_rx;
        break;
#ifdef DSVD_HAVE_G729A
    case DSVD_CODEC_G729A:
        v70_g729a_init();
        ok = true;
        break;
#endif
#ifdef DSVD_HAVE_OPUS
    case DSVD_CODEC_OPUS:
        c->opus_tx = opus_encoder_create(OPUS_RATE, 1, OPUS_APPLICATION_VOIP, NULL);
        c->opus_rx = opus_decoder_create(OPUS_RATE, 1, NULL);
        ok = c->opus_tx && c->opus_rx
            && opus_encoder_ctl(c->opus_tx, OPUS_SET_BITRATE(OPUS_BPS)) == OPUS_OK;
        break;
#endif
#ifdef DSVD_HAVE_AVCODEC
    case DSVD_CODEC_TRUESPEECH:
        ok = open_truespeech(c);
        break;
#endif
    default:
        break;
    }
    if (!ok) {
        dsvd_codec_close(c);
        return NULL;
    }
    return c;
}

void dsvd_codec_close(dsvd_codec_t *c)
{
    if (!c)
        return;
    if (c->gsm_tx) gsm0610_free(c->gsm_tx);
    if (c->gsm_rx) gsm0610_free(c->gsm_rx);
    if (c->adpcm_tx) g726_free(c->adpcm_tx);
    if (c->adpcm_rx) g726_free(c->adpcm_rx);
#ifdef DSVD_HAVE_OPUS
    if (c->opus_tx) opus_encoder_destroy(c->opus_tx);
    if (c->opus_rx) opus_decoder_destroy(c->opus_rx);
#endif
#ifdef DSVD_HAVE_AVCODEC
    avcodec_free_context(&c->av);
    av_packet_free(&c->av_packet);
    av_frame_free(&c->av_frame);
#endif
    free(c);
}

int dsvd_codec_encode(dsvd_codec_t *c, const int16_t *pcm, uint8_t *packet)
{
    const int samples = dsvd_codec_rate(c) * DSVD_CODEC_PACKET_MS / 1000;

    switch (c->id) {
    case DSVD_CODEC_GSM:
        return gsm0610_encode(c->gsm_tx, packet, pcm, samples);
    case DSVD_CODEC_ADPCM:
        return g726_encode(c->adpcm_tx, packet, pcm, samples);
#ifdef DSVD_HAVE_G729A
    case DSVD_CODEC_G729A:
        for (int i = 0; i < samples / G729A_FRAME_SAMPLES; i++)
            v70_g729a_encode(pcm + i * G729A_FRAME_SAMPLES, packet + i * G729A_FRAME_OCTETS);
        return samples / G729A_FRAME_SAMPLES * G729A_FRAME_OCTETS;
#endif
#ifdef DSVD_HAVE_OPUS
    case DSVD_CODEC_OPUS:
        return opus_encode(c->opus_tx, pcm, samples, packet, DSVD_MAX_PACKET);
#endif
    default:
        return -1;
    }
}

int dsvd_codec_decode(dsvd_codec_t *c, const uint8_t *packet, int len, int16_t *pcm)
{
    int n = -1;

    if (len > DSVD_MAX_PACKET)
        return -1;
#ifdef DSVD_HAVE_OPUS
    if (c->id == DSVD_CODEC_OPUS) {
        n = opus_decode(c->opus_rx, packet, packet ? len : 0, pcm,
                        packet ? DSVD_CODEC_MAX_PCM : c->last_samples, 0);
        if (n > 0)
            c->last_samples = n;
        return n;
    }
#endif
#ifdef DSVD_HAVE_G729A
    if (c->id == DSVD_CODEC_G729A) {
        static const uint8_t none[G729A_FRAME_OCTETS];
        const int frames = packet ? len / G729A_FRAME_OCTETS : c->last_samples / G729A_FRAME_SAMPLES;

        for (int i = 0; i < frames; i++)
            v70_g729a_decode(packet ? packet + i * G729A_FRAME_OCTETS : none, !packet,
                             pcm + i * G729A_FRAME_SAMPLES);
        if (frames)
            c->last_samples = frames * G729A_FRAME_SAMPLES;
        return frames * G729A_FRAME_SAMPLES;
    }
#endif
    if (!packet) {
        memset(pcm, 0, (size_t) c->last_samples * 2);
        return c->last_samples;
    }
    switch (c->id) {
    case DSVD_CODEC_GSM:
        n = gsm0610_decode(c->gsm_rx, pcm, packet, len - len % GSM_FRAME);
        break;
    case DSVD_CODEC_ADPCM:
        n = g726_decode(c->adpcm_rx, pcm, packet, len);
        break;
#ifdef DSVD_HAVE_AVCODEC
    case DSVD_CODEC_TRUESPEECH:
        n = decode_truespeech(c, packet, len, pcm);
        break;
#endif
    default:
        break;
    }
    if (n > 0)
        c->last_samples = n;
    return n;
}
