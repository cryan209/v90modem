/* dsvd.c -- see dsvd.h. */
#include "dsvd.h"

#include <string.h>

enum { UI = 0x03, DM = 0x0F, DISC = 0x43, UA = 0x63, SABME = 0x6F, XID = 0xAF, PF = 0x10 };
enum { TAG_CODEC = 0x02, TAG_OURS = 0x40 };
enum { RETRY_MS = 2000, RETRIES = 3 };      /* the Sportster Vi's */

static uint8_t near_addr(const dsvd_t *d) { return d->cfg.calling_party ? 0x83 : 0x81; }
static uint8_t far_addr(const dsvd_t *d) { return d->cfg.calling_party ? 0x81 : 0x83; }

static bool have(const dsvd_t *d, int codec)
{
    for (int i = 0; i < DSVD_CODECS && d->cfg.codecs[i]; i++)
        if (d->cfg.codecs[i] == codec)
            return true;
    return false;
}

static void respond(dsvd_t *d, uint8_t control)
{
    const uint8_t frame[2] = { far_addr(d), control };

    d->cfg.send(d->cfg.ctx, frame, 2);
}

static void send_xid(dsvd_t *d)
{
    /* As a Sportster Vi sends it.  Parameter 2 is the coder, 1 TrueSpeech;
       6 the speech frames in a packet (its AT-SSB). */
    static const uint8_t head[] = {
        0x82, 0xFF, 0xFF, 6, 'D', 'S', 'V', 'D', '1', '0',
        5, 1, 0, 6, 1, 2, 7, 1, 1, 8, 2, 0x00, 0x3C
    };
    enum { HEAD_ID = 10 };
    uint8_t f[2 + sizeof(head) + 3 + 2 + DSVD_CODECS];
    int len = 0, n = 0;

    f[len++] = near_addr(d);
    f[len++] = XID;
    memcpy(f + len, head, HEAD_ID);
    len += HEAD_ID;
    if (have(d, DSVD_CODEC_TRUESPEECH)) {
        f[len++] = TAG_CODEC;
        f[len++] = 1;
        f[len++] = 1;
    }
    memcpy(f + len, head + HEAD_ID, sizeof(head) - HEAD_ID);
    len += (int) sizeof(head) - HEAD_ID;
    while (n < DSVD_CODECS && d->cfg.codecs[n])
        n++;
    if (n > 1 || d->cfg.codecs[0] != DSVD_CODEC_TRUESPEECH) {
        f[len++] = TAG_OURS;
        f[len++] = (uint8_t) n;
        memcpy(f + len, d->cfg.codecs, (size_t) n);
        len += n;
    }
    d->cfg.send(d->cfg.ctx, f, len);
}

static void send_outstanding(dsvd_t *d)
{
    const uint8_t frame[2] = { near_addr(d), d->outstanding };

    d->wait_ms = RETRY_MS;
    if (d->outstanding == XID)
        send_xid(d);
    else
        d->cfg.send(d->cfg.ctx, frame, 2);
}

static void ask(dsvd_t *d, uint8_t control)
{
    d->outstanding = control;
    d->tries = RETRIES;
    send_outstanding(d);
}

void dsvd_init(dsvd_t *d, const dsvd_config_t *cfg)
{
    memset(d, 0, sizeof(*d));
    d->cfg = *cfg;
}

void dsvd_link_up(dsvd_t *d)
{
    if (d->link_up)
        return;
    d->link_up = true;
    if (d->cfg.calling_party && d->cfg.codecs[0])
        ask(d, XID);
}

bool dsvd_talking(const dsvd_t *d)
{
    return d->near_up && d->near_acked && d->far_up;
}

static void lifted(dsvd_t *d, bool was_talking)
{
    if (dsvd_talking(d) && !was_talking) {
        d->rx_started = false;
        d->tx_seq = 0;
        d->cfg.event(d->cfg.ctx, DSVD_EVENT_TALKING);
    }
}

/* The parameters of a DSVD10 XID; false if it is some other. */
static bool parse_xid(const uint8_t *p, int len, int *coder, const uint8_t **ours, int *n_ours,
                      int *ours_at)
{
    *coder = *n_ours = 0;
    *ours = NULL;
    *ours_at = -1;
    if (len < 10 || p[0] != 0x82 || p[1] != 0xFF || p[3] != 6 || memcmp(p + 4, "DSVD10", 6))
        return false;
    for (int i = 10; i + 2 <= len; i += 2 + p[i + 1]) {
        if (i + 2 + p[i + 1] > len)
            return false;
        if (p[i] == TAG_CODEC && p[i + 1] == 1)
            *coder = p[i + 2];
        if (p[i] == TAG_OURS) {
            *ours = p + i + 2;
            *n_ours = p[i + 1];
            *ours_at = i;
        }
    }
    return true;
}

static void rx_xid(dsvd_t *d, const uint8_t *frame, int len)
{
    const uint8_t *p = frame + 2, *ours;
    int coder, n, at, codec = 0;

    len -= 2;
    if (!parse_xid(p, len, &coder, &ours, &n, &at))
        return;
    if (d->cfg.calling_party) {
        if (d->outstanding != XID)
            return;
        d->outstanding = 0;
        codec = ours && n == 1 ? ours[0] : coder == 1 ? DSVD_CODEC_TRUESPEECH : 0;
    } else {
        uint8_t f[2 + 128 + 3];
        int out = at >= 0 ? at : len;       /* ours comes last */

        for (int i = 0; !codec && i < DSVD_CODECS && d->cfg.codecs[i]; i++)
            if (ours ? n > 0 && memchr(ours, d->cfg.codecs[i], (size_t) n) != NULL
                     : coder == 1 && d->cfg.codecs[i] == DSVD_CODEC_TRUESPEECH)
                codec = d->cfg.codecs[i];
        if (!codec || out > 128)
            return;                         /* silence is a refusal */
        f[0] = far_addr(d);
        f[1] = XID;
        memcpy(f + 2, p, (size_t) out);
        out += 2;
        if (ours) {
            f[out++] = TAG_OURS;
            f[out++] = 1;
            f[out++] = (uint8_t) codec;
        }
        d->cfg.send(d->cfg.ctx, f, out);
    }
    if (!codec || !have(d, codec)) {
        d->cfg.event(d->cfg.ctx, DSVD_EVENT_REFUSED);
        return;
    }
    if (d->codec == (dsvd_codec_id_t) codec)
        return;                             /* our answer was lost */
    d->codec = (dsvd_codec_id_t) codec;
    d->cfg.event(d->cfg.ctx, DSVD_EVENT_NEGOTIATED);
}

static void rx_voice(dsvd_t *d, const uint8_t *frame, int len)
{
    const uint8_t seq = (frame[2] >> 1) & 31;
    int lost = 0;

    if (!dsvd_talking(d))
        return;
    if (d->rx_started)
        lost = (seq - d->rx_seq - 1) & 31;
    if (lost > 16)
        lost = 0;                           /* backwards: it has begun again */
    d->rx_started = true;
    d->rx_seq = seq;
    d->rx_packets++;
    d->rx_lost += (unsigned) lost;
    d->cfg.voice(d->cfg.ctx, frame + 3, len - 3, lost);
}

void dsvd_rx(dsvd_t *d, const uint8_t *frame, int len)
{
    const bool was_talking = dsvd_talking(d);

    if (len < 2 || (frame[0] != 0x81 && frame[0] != 0x83))
        return;
    if (frame[1] == XID) {
        /* The answer has the address of the question. */
        if (frame[0] == 0x83)
            rx_xid(d, frame, len);
        return;
    }
    if (!d->codec)
        return;
    if (frame[0] == near_addr(d)) {         /* a response */
        const uint8_t to = d->outstanding & ~PF;

        if (len != 2 || !to || ((frame[1] & ~PF) != UA && (frame[1] & ~PF) != DM))
            return;
        d->outstanding = 0;
        if (to == SABME)
            d->near_acked = (frame[1] & ~PF) == UA;
        lifted(d, was_talking);
        return;
    }
    switch (frame[1] & ~PF) {
    case SABME:
        if (len != 2)
            return;
        respond(d, UA | (frame[1] & PF));
        if (!d->far_up) {
            d->far_up = true;
            if (!d->near_up)
                d->cfg.event(d->cfg.ctx, DSVD_EVENT_RINGING);
        }
        lifted(d, was_talking);
        break;
    case DISC:
        if (len != 2)
            return;
        respond(d, UA | (frame[1] & PF));
        if (d->far_up) {
            d->far_up = false;
            d->cfg.event(d->cfg.ctx, DSVD_EVENT_FAR_DOWN);
        }
        break;
    case UI:
        if (len > 3)
            rx_voice(d, frame, len);
        break;
    }
}

void dsvd_tick(dsvd_t *d, int ms)
{
    if (!d->outstanding || (d->wait_ms -= ms) > 0)
        return;
    /* A handset goes on ringing the other end for as long as it is up. */
    if (--d->tries > 0 || d->outstanding == (SABME | PF)) {
        send_outstanding(d);
        return;
    }
    if (d->outstanding == XID)
        d->cfg.event(d->cfg.ctx, DSVD_EVENT_REFUSED);
    d->outstanding = 0;
}

void dsvd_hook(dsvd_t *d, bool up)
{
    if (!d->codec || up == d->near_up)
        return;
    d->near_up = up;
    d->near_acked = false;
    ask(d, (up ? SABME : DISC) | PF);
}

int dsvd_send(dsvd_t *d, const uint8_t *packet, int len)
{
    uint8_t f[3 + DSVD_MAX_PACKET];

    if (!dsvd_talking(d) || len < 1 || len > DSVD_MAX_PACKET)
        return -1;
    f[0] = near_addr(d);
    f[1] = UI;
    f[2] = (uint8_t) ((d->tx_seq << 1) | 1);
    d->tx_seq = (d->tx_seq + 1) & 31;       /* one that finds no room is lost */
    memcpy(f + 3, packet, (size_t) len);
    if (d->cfg.send(d->cfg.ctx, f, len + 3) < 0)
        return -1;
    d->tx_packets++;
    return 0;
}
