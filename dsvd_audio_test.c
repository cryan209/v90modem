/*
 * dsvd_audio_test.c -- dsvd_audio_dev.c on a made-up sound device: a room
 * where the microphone hears the loudspeaker at half level, 20 ms later.
 * Opens nothing real.
 */
#include "dsvd_audio.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <pjlib.h>
#include <pjmedia.h>
#include <pjmedia-audiodev/audiodev_imp.h>

static int failures, checks;

#define CHECK(cond, ...) \
    do { \
        checks++; \
        if (!(cond)) { \
            printf("FAIL: "); printf(__VA_ARGS__); printf("  [%s:%d]\n", __FILE__, __LINE__); \
            failures++; \
        } \
    } while (0)

static struct {
    pjmedia_aud_param param;
    pjmedia_aud_rec_cb rec;
    pjmedia_aud_play_cb play;
    pj_pool_t *pool;
    pj_thread_t *thread;
    atomic_bool run;
    atomic_int opened, closed;
    atomic_int dir;
} dev;

static int room(void *arg)
{
    int16_t out[320] = { 0 }, last[320] = { 0 }, in[320];
    pj_timestamp ts = { { 0 } };

    (void) arg;
    while (atomic_load(&dev.run)) {
        pjmedia_frame f = { .type = PJMEDIA_FRAME_TYPE_AUDIO, .buf = out, .size = 640, .timestamp = ts };

        memcpy(last, out, sizeof(last));
        if (dev.param.dir & PJMEDIA_DIR_PLAYBACK)
            dev.play(NULL, &f);
        for (int i = 0; i < 320; i++)
            in[i] = (int16_t) (last[i] / 2);
        f = (pjmedia_frame) { .type = PJMEDIA_FRAME_TYPE_AUDIO, .buf = in, .size = 640, .timestamp = ts };
        if (dev.param.dir & PJMEDIA_DIR_CAPTURE)
            dev.rec(NULL, &f);
        ts.u64 += 320;
        pj_thread_sleep(20);
    }
    return 0;
}

static pj_status_t s_get(pjmedia_aud_stream *s, pjmedia_aud_param *p) { (void) s; *p = dev.param; return 0; }
static pj_status_t s_cap(pjmedia_aud_stream *s, pjmedia_aud_dev_cap c, void *v)
{ (void) s; (void) c; (void) v; return PJMEDIA_EAUD_INVCAP; }
static pj_status_t s_setcap(pjmedia_aud_stream *s, pjmedia_aud_dev_cap c, const void *v)
{ (void) s; (void) c; (void) v; return PJMEDIA_EAUD_INVCAP; }
static pj_status_t s_start(pjmedia_aud_stream *s)
{
    (void) s;
    atomic_store(&dev.run, true);
    return pj_thread_create(dev.pool, "room", room, NULL, 0, 0, &dev.thread);
}
static pj_status_t s_stop(pjmedia_aud_stream *s)
{
    (void) s;
    if (dev.thread) {
        atomic_store(&dev.run, false);
        pj_thread_join(dev.thread);
        pj_thread_destroy(dev.thread);
        dev.thread = NULL;
    }
    return 0;
}
static pj_status_t s_destroy(pjmedia_aud_stream *s) { s_stop(s); atomic_fetch_add(&dev.closed, 1); return 0; }

static pjmedia_aud_stream_op stream_op = { s_get, s_cap, s_setcap, s_start, s_stop, s_destroy };
static pjmedia_aud_stream stream = { .op = &stream_op };

static pj_status_t f_none(pjmedia_aud_dev_factory *f) { (void) f; return 0; }
static unsigned f_count(pjmedia_aud_dev_factory *f) { (void) f; return 1; }
static pj_status_t f_info(pjmedia_aud_dev_factory *f, unsigned i, pjmedia_aud_dev_info *info)
{
    (void) f;
    (void) i;
    memset(info, 0, sizeof(*info));
    strcpy(info->name, "Made-up Headset");
    strcpy(info->driver, "test");
    info->input_count = info->output_count = 1;
    info->default_samples_per_sec = 16000;
    return 0;
}
static pj_status_t f_default(pjmedia_aud_dev_factory *f, unsigned i, pjmedia_aud_param *p)
{
    (void) f;
    memset(p, 0, sizeof(*p));
    p->rec_id = p->play_id = (pjmedia_aud_dev_index) i;
    p->input_latency_ms = p->output_latency_ms = 20;
    return 0;
}
static pj_status_t f_create(pjmedia_aud_dev_factory *f, const pjmedia_aud_param *p, pjmedia_aud_rec_cb rec,
                            pjmedia_aud_play_cb play, void *user, pjmedia_aud_stream **out)
{
    (void) f;
    (void) user;
    dev.param = *p;
    dev.rec = rec;
    dev.play = play;
    atomic_store(&dev.dir, (int) p->dir);
    atomic_fetch_add(&dev.opened, 1);
    *out = &stream;
    return 0;
}

static pjmedia_aud_dev_factory_op factory_op = { f_none, f_none, f_count, f_info, f_default, f_create, f_none };
static pjmedia_aud_dev_factory factory = { .op = &factory_op };
static pjmedia_aud_dev_factory *make_factory(pj_pool_factory *pf) { (void) pf; return &factory; }

int main(void)
{
    static pj_caching_pool cp;
    dsvd_audio_t *a;
    double sent = 0, back = 0;
    unsigned r = 1;
    int state = 0;

    pj_log_set_level(1);
    pj_init();
    pj_caching_pool_init(&cp, NULL, 0);
    /* The factory alone; the subsystem's own would list the real devices. */
    pjmedia_aud_subsys_init(&cp.factory);
    CHECK(pjmedia_aud_register_factory(make_factory) == PJ_SUCCESS, "registered");
    dev.pool = pj_pool_create(&cp.factory, "room", 4000, 4000, NULL);

    CHECK(dsvd_audio_open(&cp.factory, "no such thing", NULL) == NULL, "a wrong name");
    a = dsvd_audio_open(&cp.factory, "made-UP", "headset");
    CHECK(a && a->has_mic && a->has_speaker, "found by part of the name");
    if (!a)
        return 1;
    pj_thread_sleep(100);
    CHECK(atomic_load(&dev.opened) == 0, "closed until asked for");
    atomic_store(&a->want_speaker, true);
    pj_thread_sleep(150);
    CHECK(atomic_load(&dev.opened) == 1 && atomic_load(&dev.dir) == PJMEDIA_DIR_PLAYBACK
          && dsvd_ring_have(&a->mic) == 0, "the loudspeaker alone");
    atomic_store(&a->want_mic, true);
    pj_thread_sleep(150);
    CHECK(atomic_load(&dev.opened) == 2 && atomic_load(&dev.closed) == 1
          && atomic_load(&dev.dir) == PJMEDIA_DIR_CAPTURE_PLAYBACK, "both");

    /* 5 s of speech-like noise from the far end; the last 2 s must come back
       well below the half that the room returns. */
    for (int k = 0; k < 250; k++) {
        int16_t pcm[320], in[960];
        unsigned n;

        for (int i = 0; i < 320; i++) {
            r = r * 1103515245 + 12345;
            state += ((int) (r >> 16) % 8192 - 4096 - state) / 3;
            pcm[i] = (int16_t) (k / 10 % 3 == 2 ? 0 : state * 2);
            if (k >= 150)
                sent += (double) pcm[i] * pcm[i];
        }
        dsvd_ring_put(&a->speaker, pcm, 320);
        while ((n = dsvd_ring_get(&a->mic, in, 960)))
            for (unsigned i = 0; k >= 150 && i < n; i++)
                back += (double) in[i] * in[i];
        pj_thread_sleep(20);
    }
    printf("  echo %.0f dB below the loudspeaker, 6 dB without a canceller\n", 10 * log10(sent / (back + 1)));
    CHECK(back < sent / 4 / 4, "echo cancelled");

    atomic_store(&a->want_mic, false);
    atomic_store(&a->want_speaker, false);
    pj_thread_sleep(150);
    CHECK(atomic_load(&dev.closed) == 2, "closed again");
    atomic_store(&a->want_mic, true);
    pj_thread_sleep(150);
    CHECK(atomic_load(&dev.dir) == PJMEDIA_DIR_CAPTURE && dsvd_ring_have(&a->mic) > 0, "the microphone alone");
    dsvd_audio_close();
    CHECK(atomic_load(&dev.closed) == atomic_load(&dev.opened), "nothing left open");
    pjmedia_aud_subsys_shutdown();
    printf("dsvd_audio_test: %d checks, %d failures\n", checks, failures);
    return failures != 0;
}
