/* SUP0305 HST capability group and post-XID DM on V.22bis. The generic XID
 * envelope is V.42 §8.2.4.13/§8.10; the ff ff vendor group is from Courier captures.
 */
#include "hst_startup.h"

#include <string.h>

static const uint8_t xid_prefix[] = {0x03, 0xaf, 0x82};
static const uint8_t lapm_group[] = {
    0x80, 0, 19, 3, 3, 0x8a, 0x89, 0, 5, 2, 4, 0, 6, 2, 4, 0, 7, 1, 15, 8, 1, 15
};
static const uint8_t v42bis_group[] = {
    0xf0, 0, 15, 0, 3, 'V', '4', '2', 1, 1, 3, 2, 2, 8, 0, 3, 1, 32
};
/* Unlike the standard groups, ff ff has no group length. The private-set
 * identification is a length octet (3), then HST; C0 carries two bytes. */
static const uint8_t hst_group_prefix[] = {0xff, 0xff, 3, 'H', 'S', 'T', 0xc0, 2};

static bool valid(const hst_startup_offer_t *o)
{
    return (o->options == 0x05 || o->options == 0x07)
        && o->rates != 0 && !(o->rates & ~HST_RATE_MASK);
}

bool hst_startup_parse_xid(const uint8_t *frame, size_t len, hst_startup_offer_t *offer)
{
    if (!frame || !offer || len <= sizeof(xid_prefix)
        || memcmp(frame, xid_prefix, sizeof(xid_prefix)) != 0)
        return false;
    size_t pos = sizeof(xid_prefix);
    if (frame[pos] != 0x80)
        return false;
    hst_startup_offer_t parsed = {0};
    while (len - pos >= 3) {
        size_t left = len - pos;
        const uint8_t *group = frame + pos;
        if (group[0] == 0xff) {
            if (left != sizeof(hst_group_prefix) + 2
                || memcmp(group, hst_group_prefix, sizeof(hst_group_prefix)) != 0)
                return false;
            parsed.options = group[sizeof(hst_group_prefix)];
            parsed.rates = group[sizeof(hst_group_prefix) + 1];
            if (!valid(&parsed))
                return false;
            *offer = parsed;
            return true;
        }
        size_t n = ((size_t)group[1] << 8) | group[2];
        if (n > left - 3)
            return false;
        /* All standard groups use PI/PL/PV. Do not scan arbitrary bytes for
         * 'HST': it would accept a substring inside another group's value. */
        for (size_t p = 3; p < n + 3;) {
            if (n + 3 - p < 2 || group[p + 1] > n + 3 - p - 2)
                return false;
            if (group[0] == 0xf0 && group[p] == 0 && group[p + 1] == 3
                && memcmp(group + p + 2, "V42", 3) == 0)
                parsed.v42bis = true;
            p += 2 + group[p + 1];
        }
        pos += 3 + n;
    }
    return false;
}

size_t hst_startup_build_xid(uint8_t *out, size_t cap, const hst_startup_offer_t *offer)
{
    if (!out || !offer || !valid(offer))
        return 0;
    size_t size = sizeof(xid_prefix) + sizeof(lapm_group) + sizeof(hst_group_prefix) + 2;
    if (offer->v42bis)
        size += sizeof(v42bis_group);
    if (cap < size)
        return 0;
    memcpy(out, xid_prefix, sizeof(xid_prefix));
    size_t pos = sizeof(xid_prefix);
    memcpy(out + pos, lapm_group, sizeof(lapm_group));
    pos += sizeof(lapm_group);
    if (offer->v42bis) {
        memcpy(out + pos, v42bis_group, sizeof(v42bis_group));
        pos += sizeof(v42bis_group);
    }
    memcpy(out + pos, hst_group_prefix, sizeof(hst_group_prefix));
    pos += sizeof(hst_group_prefix);
    out[pos++] = offer->options;
    out[pos++] = offer->rates;
    return pos;
}

bool hst_startup_is_dm(const uint8_t *frame, size_t len)
{
    return frame && len == 2 && frame[0] == 0x01 && frame[1] == 0x0f;
}
