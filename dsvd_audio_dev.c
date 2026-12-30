/* dsvd_audio_dev.c -- see dsvd_audio.h. */
#include "dsvd_audio.h"

#include <ctype.h>
#include <stdio.h>
#include <pjlib.h>
#include <pjmedia.h>
#include <pjmedia-audiodev/audiodev.h>

enum { FRAME = DSVD_AUDIO_RATE / 50, ECHO_TAIL_MS = 200, POLL_MS = 40 };

static struct {
    dsvd_audio_t audio;
    pj_pool_factory *factory;
    pj_pool_t *pool;
    pj_thread_t *thread;
    atomic_bool run;
    pjmedia_aud_dev_index mic_id, speaker_id;
    /* while the devices are open */
    pj_pool_t *stream_pool;
    pjmedia_aud_stream *stream;
    pjmedia_echo_state *echo;
} g;

static pj_status_t on_play(void *user, pjmedia_frame *frame)
{
    (void) user;
    dsvd_audio_play(&g.audio, frame->buf, (unsigned) frame->size / 2);
    frame->type = PJMEDIA_FRAME_TYPE_AUDIO;
    if (g.echo && frame->size == FRAME * 2)
        pjmedia_echo_playback(g.echo, frame->buf);
    return PJ_SUCCESS;
}

static pj_status_t on_record(void *user, pjmedia_frame *frame)
{
    (void) user;
    if (frame->type != PJMEDIA_FRAME_TYPE_AUDIO)
        return PJ_SUCCESS;
    if (g.echo && frame->size == FRAME * 2)
        pjmedia_echo_capture(g.echo, frame->buf, 0);
    dsvd_ring_put(&g.audio.mic, frame->buf, (unsigned) frame->size / 2);
    return PJ_SUCCESS;
}

static void close_devices(void)
{
    if (g.stream) {
        pjmedia_aud_stream_stop(g.stream);
        pjmedia_aud_stream_destroy(g.stream);
        g.stream = NULL;
    }
    if (g.echo) {
        pjmedia_echo_destroy(g.echo);
        g.echo = NULL;
    }
    if (g.stream_pool) {
        pj_pool_release(g.stream_pool);
        g.stream_pool = NULL;
    }
}

static void open_devices(bool mic, bool speaker)
{
    pjmedia_aud_param param;
    pj_status_t status;
    char text[PJ_ERR_MSG_SIZE];

    /* What is left from before, while neither callback runs. */
    dsvd_ring_get(&g.audio.speaker, NULL, DSVD_RING);
    g.audio.playing = false;
    status = pjmedia_aud_dev_default_param(mic ? g.mic_id : g.speaker_id, &param);
    if (status == PJ_SUCCESS) {
        param.dir = mic && speaker ? PJMEDIA_DIR_CAPTURE_PLAYBACK
                  : mic ? PJMEDIA_DIR_CAPTURE : PJMEDIA_DIR_PLAYBACK;
        param.rec_id = mic ? g.mic_id : PJMEDIA_AUD_INVALID_DEV;
        param.play_id = speaker ? g.speaker_id : PJMEDIA_AUD_INVALID_DEV;
        param.clock_rate = DSVD_AUDIO_RATE;
        param.channel_count = 1;
        param.samples_per_frame = FRAME;
        param.bits_per_sample = 16;
        param.flags = 0;
        g.stream_pool = pj_pool_create(g.factory, "dsvd%p", 4000, 4000, NULL);
        /* Headphones would do as well; with a loudspeaker the far end would
           otherwise hear itself. */
        if (mic && speaker
            && pjmedia_echo_create2(g.stream_pool, DSVD_AUDIO_RATE, 1, FRAME, ECHO_TAIL_MS,
                                    param.input_latency_ms + param.output_latency_ms, 0,
                                    &g.echo) != PJ_SUCCESS)
            g.echo = NULL;
        status = pjmedia_aud_stream_create(&param, on_record, on_play, NULL, &g.stream);
    }
    if (status == PJ_SUCCESS)
        status = pjmedia_aud_stream_start(g.stream);
    if (status != PJ_SUCCESS) {
        pj_strerror(status, text, sizeof(text));
        fprintf(stderr, "[ME] DSVD: the sound device did not open: %s\n", text);
        close_devices();
        return;
    }
    fprintf(stderr, "[ME] DSVD: %s%s%s on%s\n", mic ? "microphone" : "",
            mic && speaker ? " and " : "", speaker ? "loudspeaker" : "",
            g.echo ? ", echo cancelled" : "");
}

static int device_thread(void *arg)
{
    bool mic = false, speaker = false;

    (void) arg;
    while (atomic_load(&g.run)) {
        const bool m = atomic_load(&g.audio.want_mic), s = atomic_load(&g.audio.want_speaker);

        if (m != mic || s != speaker) {
            if (mic || speaker)
                close_devices();
            if (mic && !m)
                fprintf(stderr, "[ME] DSVD: microphone off\n");
            mic = m;
            speaker = s;
            if (mic || speaker)
                open_devices(mic, speaker);
        }
        pj_thread_sleep(POLL_MS);
    }
    close_devices();
    return 0;
}

static bool holds(const char *text, const char *part)
{
    for (; *text; text++) {
        size_t i = 0;

        while (part[i] && tolower((unsigned char) text[i]) == tolower((unsigned char) part[i]))
            i++;
        if (!part[i])
            return true;
    }
    return false;
}

static bool find(const char *name, bool mic, pjmedia_aud_dev_index *id)
{
    pjmedia_aud_dev_info info;

    *id = mic ? PJMEDIA_AUD_DEFAULT_CAPTURE_DEV : PJMEDIA_AUD_DEFAULT_PLAYBACK_DEV;
    if (!strcmp(name, "default") && pjmedia_aud_dev_get_info(*id, &info) == PJ_SUCCESS)
        return true;
    for (int pass = 0; pass < 2; pass++) {
        for (unsigned i = 0; i < pjmedia_aud_dev_count(); i++) {
            if (pjmedia_aud_dev_get_info((pjmedia_aud_dev_index) i, &info) != PJ_SUCCESS
                || !(mic ? info.input_count : info.output_count))
                continue;
            if (pass)
                fprintf(stderr, "  %s\n", info.name);
            else if (holds(info.name, name)) {
                *id = (pjmedia_aud_dev_index) i;
                return true;
            }
        }
        if (!pass)
            fprintf(stderr, "No %s '%s'; there are:\n", mic ? "microphone" : "loudspeaker", name);
    }
    return false;
}

dsvd_audio_t *dsvd_audio_open(void *factory, const char *mic, const char *speaker)
{
    if ((mic && !find(mic, true, &g.mic_id)) || (speaker && !find(speaker, false, &g.speaker_id)))
        return NULL;
    g.audio.has_mic = mic != NULL;
    g.audio.has_speaker = speaker != NULL;
    g.factory = factory;
    g.pool = pj_pool_create(g.factory, "dsvdaudio", 1000, 1000, NULL);
    atomic_store(&g.run, true);
    if (!g.pool || pj_thread_create(g.pool, "dsvdaudio", device_thread, NULL, 0, 0, &g.thread)
                   != PJ_SUCCESS) {
        dsvd_audio_close();
        return NULL;
    }
    return &g.audio;
}

void dsvd_audio_close(void)
{
    atomic_store(&g.run, false);
    if (g.thread) {
        pj_thread_join(g.thread);
        pj_thread_destroy(g.thread);
        g.thread = NULL;
    }
    if (g.pool) {
        pj_pool_release(g.pool);
        g.pool = NULL;
    }
}
