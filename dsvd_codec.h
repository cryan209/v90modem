/* dsvd_codec.h -- the speech coders of the DSVD voice channel (dsvd.h).
 *
 *   TrueSpeech 8.5   what DSVD modems speak.  Decoded by libavcodec if the
 *                    build has it; there is no free encoder, so we can only
 *                    listen.  32 octets for 30 ms.
 *   Opus             16 kHz, 12 kbit/s, if the build has libopus
 *   GSM 06.10        full rate, 13.2 kbit/s, 33-octet frames (spandsp)
 *   ADPCM            G.726 at 16 kbit/s, 2 bits a sample, first sample in the
 *                    high bits (spandsp)
 *   G.729A           8 kbit/s, 10-octet frames, if the build was given the ITU's
 *                    source, which cannot be kept here (v70_g729a.h); that has
 *                    one coder to a process
 *
 * We send 60 ms in a packet, as a Sportster Vi does; what comes in may hold
 * any whole number of frames. */
#ifndef DSVD_CODEC_H
#define DSVD_CODEC_H

#include "dsvd.h"

#define DSVD_CODEC_MAX_PCM 1920         /* samples from one packet */
#define DSVD_CODEC_PACKET_MS 60

typedef struct dsvd_codec dsvd_codec_t;

const char *dsvd_codec_name(dsvd_codec_id_t id);
bool dsvd_codec_available(dsvd_codec_id_t id);
/* There is no TrueSpeech encoder. */
bool dsvd_codec_speaks(dsvd_codec_id_t id);
dsvd_codec_t *dsvd_codec_open(dsvd_codec_id_t id);
void dsvd_codec_close(dsvd_codec_t *c);
int dsvd_codec_rate(const dsvd_codec_t *c);         /* samples/s */
/* 60 ms in; octets out (at most DSVD_MAX_PACKET), or -1 if it cannot. */
int dsvd_codec_encode(dsvd_codec_t *c, const int16_t *pcm, uint8_t *packet);
/* Samples out, or -1.  A null packet stands for one that was lost. */
int dsvd_codec_decode(dsvd_codec_t *c, const uint8_t *packet, int len, int16_t *pcm);

#endif
