/* SUP0305/DSP0529 HST entry over a trained V.22bis link.
 * Frame bodies only. The HDLC layer (V.42 §8.1) supplies flags, stuffing and
 * checks the FCS. See docs/hst_implementation.md for independent vectors.
 */
#ifndef HST_STARTUP_H
#define HST_STARTUP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    HST_RATE_4800  = 0x04,
    HST_RATE_7200  = 0x08,
    HST_RATE_9600  = 0x10,
    HST_RATE_12000 = 0x20,
    HST_RATE_14400 = 0x40,
    HST_RATE_MASK  = 0x7c,
    HST_STARTUP_XID_MAX = 53
};

typedef struct {
    uint8_t options;  /* C0 parameter octet: 05 fixed, 07 auto in these captures. */
    uint8_t rates;
    bool v42bis;
} hst_startup_offer_t;

/* Recognize the observed Courier profile in an FCS-checked XID body.
 * Do not treat ordinary LAPM XID or the DM marker alone as an HST offer.
 * On failure, leaves *offer unchanged. */
bool hst_startup_parse_xid(const uint8_t *frame, size_t len, hst_startup_offer_t *offer);

/* Build the observed XID profile without FCS. Returns zero on invalid input
 * or insufficient space, leaving out unchanged. */
size_t hst_startup_build_xid(uint8_t *out, size_t cap, const hst_startup_offer_t *offer);

/* Interpret only in a caller-to-answerer exchange after compatible HST XIDs.
 * Outside that context this is just ordinary V.42 §8.2.4.11 DM. */
bool hst_startup_is_dm(const uint8_t *frame, size_t len);

#endif
