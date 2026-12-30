/* V.92 9.8 physical recovery cue. V.42 8.4.8 timer recovery itself
 * is unchanged. Observe only actual LAPM progress and outstanding polls. */
#ifndef V92_LAPM_WATCH_H
#define V92_LAPM_WATCH_H
#include <stdbool.h>

#define V92_LAPM_RECOVERY_PROGRESS 16

typedef struct {
    int poll_ack, poll_base, poll_seen;
    int progress_ack, acked, used;
} v92_lapm_watch_t;

/* After a physical interruption, preserve the no-progress attempt budget.
 * The new B1/CPd alone proves nothing about delivery of the I-frames. */
static inline void v92_lapm_watch_reset_poll(v92_lapm_watch_t *s)
{
    s->poll_ack = s->progress_ack = -1;
    s->poll_base = s->poll_seen = s->acked = 0;
}
static inline void v92_lapm_watch_init(v92_lapm_watch_t *s)
{
    s->used = 0;
    v92_lapm_watch_reset_poll(s);
}

/* A fresh budget is earned by acknowledging 16 actual I-frames, not
 * merely by the physical layer successfully re-entering data mode.
 * VA is modulo 128; valid cumulative ACKs have already passed LAPM's
 * sequence-range check. Observe even when there are no outstanding polls.
 * An invalid link (ack<0) breaks observation without extending the budget. */
static inline bool v92_lapm_watch_observe(v92_lapm_watch_t *s,
                                         int polls, int ack, int max)
{
    if (ack < 0) {
        v92_lapm_watch_reset_poll(s);
        return false;
    }
    if (s->progress_ack >= 0 && s->used) {
        s->acked += (ack-s->progress_ack+128)%128;
        if (s->acked >= V92_LAPM_RECOVERY_PROGRESS) {
            s->used = s->acked = 0;
        }
    }
    s->progress_ack = ack;
    if (polls <= 0) {
        s->poll_ack = -1;
        s->poll_base = s->poll_seen = 0;
        return false;
    }
    if (ack != s->poll_ack || polls < s->poll_seen) {
        s->poll_base = polls == 1 &&
            (s->poll_ack < 0 || polls < s->poll_seen) ? 0 : polls;
        s->poll_ack = ack;
    }
    s->poll_seen = polls;
    return s->used < max && polls - s->poll_base >= 3;
}
static inline void v92_lapm_watch_requested(v92_lapm_watch_t *s)
{
    ++s->used;
    s->acked = 0;
}
#endif
