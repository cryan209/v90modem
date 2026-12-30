/* dsvd_audio.h -- a microphone and a loudspeaker for DSVD voice (dsvd_voice.h).
 *
 * The engine must never wait for a sound device, so between the two are two
 * rings, 16 kHz mono, with one reader and one writer each, and two flags by
 * which the engine asks for the devices.  A thread of its own opens them only
 * while they are asked for.  dsvd_audio_dev.c is that thread, on pjmedia's
 * devices; the rest here is free of it.
 *
 * The device's clock is not the line's.  The microphone paces the packets, so
 * it needs nothing; the loudspeaker's ring is filled to a target before it
 * plays and cut back to that when it has grown too long. */
#ifndef DSVD_AUDIO_H
#define DSVD_AUDIO_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define DSVD_AUDIO_RATE 16000
#define DSVD_RING 16384                             /* a second */
#define DSVD_PLAY_TARGET (DSVD_AUDIO_RATE * 12 / 100)
#define DSVD_PLAY_MAX (DSVD_AUDIO_RATE * 40 / 100)

typedef struct {
    int16_t pcm[DSVD_RING];
    atomic_uint rd, wr;         /* free running */
} dsvd_ring_t;

typedef struct {
    bool has_mic, has_speaker;  /* set once, before any call */
    atomic_bool want_mic, want_speaker;
    dsvd_ring_t mic, speaker;
    bool playing;               /* the reader's */
} dsvd_audio_t;

static inline unsigned dsvd_ring_have(const dsvd_ring_t *r)
{
    return atomic_load_explicit(&r->wr, memory_order_acquire)
         - atomic_load_explicit(&r->rd, memory_order_acquire);
}

/* What does not fit is dropped. */
static inline void dsvd_ring_put(dsvd_ring_t *r, const int16_t *pcm, unsigned n)
{
    const unsigned wr = atomic_load_explicit(&r->wr, memory_order_relaxed);
    const unsigned room = DSVD_RING - dsvd_ring_have(r);

    if (n > room)
        n = room;
    for (unsigned i = 0; i < n; i++)
        r->pcm[(wr + i) % DSVD_RING] = pcm[i];
    atomic_store_explicit(&r->wr, wr + n, memory_order_release);
}

/* The reader's.  A null pcm throws them away. */
static inline unsigned dsvd_ring_get(dsvd_ring_t *r, int16_t *pcm, unsigned n)
{
    const unsigned rd = atomic_load_explicit(&r->rd, memory_order_relaxed);
    const unsigned have = dsvd_ring_have(r);

    if (n > have)
        n = have;
    for (unsigned i = 0; pcm && i < n; i++)
        pcm[i] = r->pcm[(rd + i) % DSVD_RING];
    atomic_store_explicit(&r->rd, rd + n, memory_order_release);
    return n;
}

/* The loudspeaker's reader: n samples, silence where there are none. */
static inline void dsvd_audio_play(dsvd_audio_t *a, int16_t *pcm, unsigned n)
{
    const unsigned have = dsvd_ring_have(&a->speaker);
    unsigned got = 0;

    if (have >= DSVD_PLAY_TARGET)
        a->playing = true;
    if (have > DSVD_PLAY_MAX)
        dsvd_ring_get(&a->speaker, NULL, have - DSVD_PLAY_TARGET);
    if (a->playing)
        got = dsvd_ring_get(&a->speaker, pcm, n);
    if (got < n) {
        memset(pcm + got, 0, (n - got) * sizeof(*pcm));
        a->playing = false;
    }
}

/* Sound devices by part of their name, "default", or NULL for none; false if
 * there is no such device (they are listed on stderr).  pjmedia's audio
 * subsystem must be running, and be stopped after dsvd_audio_close().
 * factory is a pj_pool_factory. */
dsvd_audio_t *dsvd_audio_open(void *factory, const char *mic, const char *speaker);
void dsvd_audio_close(void);

#endif
