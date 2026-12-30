/* dsvd_voice.h -- the engine's end of DSVD voice: the protocol (dsvd.h), a
 * coder (dsvd_codec.h) and where the speech goes.
 *
 * AT+DSVD=<enable>,<handset>,<codec>:
 *   enable   0 off (factory), 1 offer it when calling, accept it when called
 *   handset  0 down, 1 up, 2 up whenever the far one is (factory); obeyed
 *            at once in a call
 *   codec    0 any (factory), else only this dsvd_codec_id_t
 *
 * The speech comes from a microphone and goes to a loudspeaker if the program
 * has them (dsvd_audio.h).  The microphone is live only with the handset at 1:
 * a call must not open it by itself.  ME_DSVD_RX_WAV also names a file for what
 * is heard (16 kHz), and ME_DSVD_TX_WAV one to say first, once, as the voice
 * path opens (16-bit mono, 8 or 16 kHz).  Silence is not sent, so the data has
 * the line then. */
#ifndef DSVD_VOICE_H
#define DSVD_VOICE_H

#include "dsvd.h"
#include "dsvd_codec.h"
#include "async_capture.h"
#include "dsvd_audio.h"

#include <stddef.h>
#include <spandsp.h>

typedef struct {
    int16_t history[31];
} dsvd_halfband_t;

#define DSVD_PACKET_PCM (DSVD_AUDIO_RATE * DSVD_CODEC_PACKET_MS / 1000)

/* Tells speech from silence, a packet at a time. */
typedef struct {
    double floor;               /* mean square of the quiet; 0 at the start */
    int hold;                   /* packets still to send after the last loud one */
    int16_t before[DSVD_PACKET_PCM];
    bool have_before;
} dsvd_gate_t;

typedef struct {
    bool active;                /* between start and stop */
    bool linked;
    v42_state_t *v42;
    dsvd_t dsvd;
    dsvd_codec_t *codec;
    async_capture_t *rx;
    char rx_path[512];
    int16_t *tx_pcm;            /* 16 kHz */
    size_t tx_len, tx_pos;
    int samples_to_ms, samples_to_packet;
    dsvd_halfband_t up, down;
    dsvd_audio_t *audio;        /* or NULL */
    bool mic_open;
    dsvd_gate_t gate;
} dsvd_voice_t;

/* v42 must outlive the voice, or be followed by dsvd_voice_stop(). */
void dsvd_voice_start(dsvd_voice_t *v, v42_state_t *v42, bool calling_party, int codec,
                      dsvd_audio_t *audio);
void dsvd_voice_link_up(dsvd_voice_t *v);
/* samples of the 8 kHz line clock have passed.  handset as in AT+DSVD. */
void dsvd_voice_tick(dsvd_voice_t *v, int samples, int handset);
/* Whether to send this packet; *first: the one before it (g->before) too, so
 * that the start of a word is not lost. */
bool dsvd_gate(dsvd_gate_t *g, const int16_t *pcm, bool *first);
void dsvd_voice_stop(dsvd_voice_t *v);

#endif
