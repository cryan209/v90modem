/*
 * dsvd.h -- DSVD 1.0 voice beside a V.42 LAPM link.
 *
 * This is the pre-standard scheme of the 1995 DSVD modems (USRobotics
 * Sportster Vi and others), not V.70: there is no V.76 multiplex, only a
 * second LAPM address.  No specification of it is in "ITU Docs"; everything
 * here was read off a Sportster Vi's frames (docs/dsvd.md).
 *
 *   address  83 commands of the calling modem and their responses,
 *            81 commands of the answering one (DLCI 32)
 *   XID      from the calling modem once the link is up: user data (group FF)
 *            "DSVD10" and tag/length/value parameters; the answerer returns it
 *   SABME    from each end as its handset is lifted, answered with UA
 *   UI       an octet of 2n+1 (n modulo 32), then coded speech
 *   DISC     as a handset is put down
 *
 * The speech is TrueSpeech.  Between two of this program the caller adds the
 * codecs it has as parameter 40h (unassigned as far as is known) and the
 * answerer returns the one it chose; other modems leave that out, which means
 * TrueSpeech.
 *
 * One clock domain: every call comes from the engine's.  No I/O, no codec.
 */
#ifndef DSVD_H
#define DSVD_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    DSVD_CODEC_NONE = 0,
    DSVD_CODEC_TRUESPEECH = 1,
    DSVD_CODEC_OPUS = 2,
    DSVD_CODEC_GSM = 3,
    DSVD_CODEC_ADPCM = 4,       /* G.726 at 16 kbit/s */
    DSVD_CODEC_G729A = 5,
    DSVD_CODECS
} dsvd_codec_id_t;

typedef enum {
    DSVD_EVENT_NEGOTIATED,      /* the far end does DSVD; codec is settled */
    DSVD_EVENT_REFUSED,         /* it does not, or shares no codec */
    DSVD_EVENT_RINGING,         /* the far handset is up, ours is not */
    DSVD_EVENT_TALKING,         /* both are up */
    DSVD_EVENT_FAR_DOWN         /* the far handset went down */
} dsvd_event_t;

#define DSVD_MAX_PACKET 125     /* speech octets in a UI frame, within N401 */

typedef struct {
    bool calling_party;
    uint8_t codecs[DSVD_CODECS];    /* in order of preference, ended by 0 */
    /* Queue one frame, address octet first; < 0 if there is no room. */
    int (*send)(void *ctx, const uint8_t *frame, int len);
    void (*event)(void *ctx, dsvd_event_t event);
    /* lost is how many packets are missing before this one. */
    void (*voice)(void *ctx, const uint8_t *packet, int len, int lost);
    void *ctx;
} dsvd_config_t;

typedef struct {
    dsvd_config_t cfg;
    dsvd_codec_id_t codec;      /* NONE until negotiated */
    bool link_up, near_up, near_acked, far_up;
    int tries, wait_ms;         /* of the XID, SABME or DISC outstanding */
    uint8_t outstanding;        /* its control octet, 0 for none */
    uint8_t tx_seq, rx_seq;
    bool rx_started;
    unsigned rx_packets, rx_lost, tx_packets;
} dsvd_t;

void dsvd_init(dsvd_t *d, const dsvd_config_t *cfg);
void dsvd_link_up(dsvd_t *d);
/* A frame for another address than the data link's, FCS removed and good. */
void dsvd_rx(dsvd_t *d, const uint8_t *frame, int len);
void dsvd_tick(dsvd_t *d, int ms);
void dsvd_hook(dsvd_t *d, bool up);
bool dsvd_talking(const dsvd_t *d);
int dsvd_send(dsvd_t *d, const uint8_t *packet, int len);

#endif
