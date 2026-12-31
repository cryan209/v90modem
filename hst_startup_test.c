/* Replay original SUP0305/DSP0529 startup audio through vendored V.22bis and
 * HDLC. The local TX clock advances the standard V.22bis state machine but
 * does not feed the recording; all decoded bits come from the foreign tap. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <spandsp.h>
#include "hst_startup.h"

#define CHECK(expr) do { if (!(expr)) { \
    fprintf(stderr, "hst_startup_test:%d: %s\n", __LINE__, #expr); \
    exit(1); \
} } while (0)

struct frame {
    int sample;
    int len;
    uint8_t bytes[HST_STARTUP_XID_MAX];
};

struct replay {
    hdlc_rx_state_t *hdlc;
    int sample;
    int count;
    struct frame frames[8];
};

static void got_frame(void *user, const uint8_t *pkt, int len, int ok)
{
    struct replay *r = user;
    if (!ok || len < 2)
        return;
    CHECK(r->count < (int)(sizeof(r->frames) / sizeof(r->frames[0])));
    CHECK(len <= HST_STARTUP_XID_MAX);
    struct frame *f = &r->frames[r->count++];
    f->sample = r->sample;
    f->len = len;
    memcpy(f->bytes, pkt, len);
}

static void got_bit(void *user, int bit)
{
    struct replay *r = user;
    if (bit >= 0)
        hdlc_rx_put_bit(r->hdlc, bit);
    else if (bit == SIG_STATUS_CARRIER_DOWN)
        hdlc_rx_restart(r->hdlc);
}

static int tx_bit(void *user)
{
    (void)user;
    return 1;
}

static struct replay replay(const char *file, bool local_caller)
{
    struct replay r = {0};
    FILE *fp = fopen(file, "rb");
    if (!fp) {
        perror(file);
        exit(1);
    }
    r.hdlc = hdlc_rx_init(NULL, false, false, 2, got_frame, &r);
    CHECK(r.hdlc);
    v22bis_state_t *m = v22bis_init(NULL, 2400, V22BIS_GUARD_TONE_NONE,
                                  local_caller, tx_bit, NULL, got_bit, &r);
    CHECK(m);
    int code;
    while ((code = fgetc(fp)) != EOF) {
        int16_t rx = ulaw_to_linear((uint8_t)code), unused;
        v22bis_rx(m, &rx, 1);
        v22bis_tx(m, &unused, 1);
        ++r.sample;
    }
    CHECK(!ferror(fp));
    fclose(fp);
    v22bis_free(m);
    hdlc_rx_free(r.hdlc);
    r.hdlc = NULL;
    return r;
}

static void report(const struct replay *r)
{
    for (int i = 0; i < r->count; ++i) {
        const struct frame *f = &r->frames[i];
        printf("%7.3f", f->sample / 8000.0);
        for (int j = 0; j < f->len; ++j)
            printf(" %02x", f->bytes[j]);
        putchar('\n');
    }
}

static void check_offer(const struct frame *f, bool v42bis)
{
    hst_startup_offer_t offer = {0};
    CHECK(hst_startup_parse_xid(f->bytes, (size_t)f->len, &offer));
    CHECK(offer.rates == HST_RATE_14400 && offer.options == 5 && offer.v42bis == v42bis);
    uint8_t built[HST_STARTUP_XID_MAX];
    CHECK(hst_startup_build_xid(built, sizeof(built), &offer) == (size_t)f->len);
    CHECK(memcmp(built, f->bytes, (size_t)f->len) == 0);
    CHECK(!hst_startup_build_xid(built, (size_t)f->len - 1, &offer));
    CHECK(memcmp(built, f->bytes, (size_t)f->len) == 0);
    for (int n = 0; n < f->len; ++n)
        CHECK(!hst_startup_parse_xid(f->bytes, (size_t)n, &offer));
    CHECK(offer.rates == HST_RATE_14400 && offer.options == 5 && offer.v42bis == v42bis);
    built[5]++; /* Wrong standard group length. */
    CHECK(!hst_startup_parse_xid(built, (size_t)f->len, &offer));
    built[5]--;
    built[f->len - 1] = 0x80; /* Not an observed rate bit. */
    CHECK(!hst_startup_parse_xid(built, (size_t)f->len, &offer));
}

int main(int argc, char **argv)
{
    if (argc == 3 && (!strcmp(argv[1], "caller") || !strcmp(argv[1], "answerer"))) {
        /* The label is the transmitter of the capture, not the local role. */
        struct replay r = replay(argv[2], !strcmp(argv[1], "answerer"));
        report(&r);
        return !r.count;
    }
    if (argc != 1) {
        fprintf(stderr, "Usage: %s [caller|answerer 8k-mulaw-tap]\n", argv[0]);
        return 2;
    }
    struct replay caller = replay("reference-data/hst-startup/14400-0.ulaw", false);
    struct replay answer = replay("reference-data/hst-startup/14400-1.ulaw", true);
    CHECK(caller.count == 2 && answer.count == 1);
    check_offer(&caller.frames[0], false);
    check_offer(&answer.frames[0], false);
    CHECK(caller.frames[0].sample < answer.frames[0].sample);
    CHECK(answer.frames[0].sample < caller.frames[1].sample);
    CHECK(hst_startup_is_dm(caller.frames[1].bytes, (size_t)caller.frames[1].len));
    struct replay compressed = replay("reference-data/hst-startup/compressed-0.ulaw", false);
    CHECK(compressed.count == 2);
    check_offer(&compressed.frames[0], true);
    CHECK(hst_startup_is_dm(compressed.frames[1].bytes, (size_t)compressed.frames[1].len));
    struct replay mixed = replay("reference-data/hst-startup/mixed-1.ulaw", true);
    CHECK(mixed.count == 2);
    hst_startup_offer_t unused;
    CHECK(mixed.frames[0].len == 25 && mixed.frames[0].bytes[1] == 0xaf);
    CHECK(!hst_startup_parse_xid(mixed.frames[0].bytes, (size_t)mixed.frames[0].len, &unused));
    CHECK(mixed.frames[1].len == 2 && mixed.frames[1].bytes[0] == 3 && mixed.frames[1].bytes[1] == 0x73);
    CHECK(!hst_startup_is_dm(mixed.frames[1].bytes, (size_t)mixed.frames[1].len));
    puts("HST startup: Courier V.22bis XIDs and DM, compressed XID, and mixed-rate LAPM control passed");
    return 0;
}
