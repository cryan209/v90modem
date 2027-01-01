/*
 * data_stack_test.c — unit tests for the V.14/raw DTE framing layer.
 */

#include "data_stack.h"
#include "mnp.h"
#include <spandsp.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint8_t tx_fifo[4096];
static int tx_fifo_len = 0;
static int tx_fifo_pos = 0;

static uint8_t rx_sink[4096];
static int rx_sink_len = 0;

static int pull_byte(void *ctx)
{
    (void) ctx;
    if (tx_fifo_pos >= tx_fifo_len)
        return -1;
    return tx_fifo[tx_fifo_pos++];
}

static void push_byte(void *ctx, uint8_t byte)
{
    (void) ctx;
    if (rx_sink_len < (int) sizeof(rx_sink))
        rx_sink[rx_sink_len++] = byte;
}

static void load_tx(const uint8_t *data, int len)
{
    memcpy(tx_fifo, data, (size_t) len);
    tx_fifo_len = len;
    tx_fifo_pos = 0;
    rx_sink_len = 0;
}

static int failures = 0;

#define CHECK(cond, name) \
    do { \
        if (cond) { \
            printf("PASS: %s\n", name); \
        } else { \
            printf("FAIL: %s\n", name); \
            failures++; \
        } \
    } while (0)

/* Round-trip: TX bits from one stack straight into RX of another. */
static void test_v14_roundtrip(void)
{
    data_stack_t tx, rx;
    const uint8_t payload[] = "Hello, V.14 world! \x00\xFF\x55\xAA binary too";

    ds_init(&tx, DS_FRAMING_V14, pull_byte, NULL, NULL, NULL);
    ds_init(&rx, DS_FRAMING_V14, NULL, NULL, push_byte, NULL);
    load_tx(payload, (int) sizeof(payload));

    /* Push some idle mark first: RX must stay in hunt. */
    for (int i = 0; i < 64; i++)
        ds_rx_put_bit(&rx, 1);

    for (int i = 0; i < (int) sizeof(payload) * 10 + 64; i++)
        ds_rx_put_bit(&rx, ds_tx_get_bit(&tx));

    CHECK(rx_sink_len == (int) sizeof(payload)
          && memcmp(rx_sink, payload, sizeof(payload)) == 0,
          "V.14 round-trip is byte exact");
    CHECK(tx.tx_chars == sizeof(payload) && rx.rx_chars == sizeof(payload),
          "V.14 round-trip character counters");
}

static void test_v14_idle_is_mark(void)
{
    data_stack_t tx;

    ds_init(&tx, DS_FRAMING_V14, pull_byte, NULL, NULL, NULL);
    load_tx((const uint8_t *) "", 0);
    int all_mark = 1;
    for (int i = 0; i < 100; i++)
        if (ds_tx_get_bit(&tx) != 1)
            all_mark = 0;
    CHECK(all_mark, "V.14 idle line rests at mark");
}

/* A transmitter that deletes stop bits (overspeed): data bits followed
 * immediately by the next start bit. The receiver must resynchronise and
 * still deliver every character. */
static void test_v14_deleted_stop_bits(void)
{
    data_stack_t rx;
    const uint8_t chars[] = { 0x41, 0x42, 0x43, 0x44 };

    ds_init(&rx, DS_FRAMING_V14, NULL, NULL, push_byte, NULL);
    rx_sink_len = 0;

    for (int i = 0; i < 16; i++)
        ds_rx_put_bit(&rx, 1);
    for (int c = 0; c < (int) sizeof(chars); c++) {
        ds_rx_put_bit(&rx, 0);                       /* start */
        for (int b = 0; b < 8; b++)
            ds_rx_put_bit(&rx, (chars[c] >> b) & 1); /* data */
        if (c == (int) sizeof(chars) - 1)
            ds_rx_put_bit(&rx, 1);                   /* final stop kept */
        /* other stop bits deleted: next start follows immediately */
    }

    CHECK(rx_sink_len == (int) sizeof(chars)
          && memcmp(rx_sink, chars, sizeof(chars)) == 0,
          "V.14 receiver tolerates deleted stop bits");
    CHECK(rx.rx_deleted_stop_bits == sizeof(chars) - 1,
          "V.14 deleted stop bits are counted");
}

static void test_v14_rate_adaptation(void)
{
    data_stack_t tx, rx;
    uint8_t payload[2400];

    for (int i = 0; i < (int)sizeof(payload); i++)
        payload[i] = (uint8_t)(0x30 + i);

    /* 2280 line bit/s for a 2400 bit/s DTE averages 9.5 line bits per
     * character: half the stop bits are deleted. */
    ds_init(&tx, DS_FRAMING_V14, pull_byte, NULL, NULL, NULL);
    ds_init(&rx, DS_FRAMING_V14, NULL, NULL, push_byte, NULL);
    ds_set_v14_rates(&tx, 2400, 2280);
    load_tx(payload, (int)sizeof(payload));
    for (int i = 0; i < 22800; i++)
        ds_rx_put_bit(&rx, ds_tx_get_bit(&tx));

    CHECK(rx_sink_len == (int)sizeof(payload)
          && memcmp(rx_sink, payload, sizeof(payload)) == 0,
          "V.14 fractional overspeed remains byte exact");
    CHECK(tx.tx_deleted_stop_bits == 1200
          && rx.rx_deleted_stop_bits == 1200,
          "V.14 fractional overspeed deletes the scheduled stop bits");

    /* A DTE running at half the synchronous line rate needs ten additional
     * mark bits after each normal 8N1 character. */
    ds_init(&tx, DS_FRAMING_V14, pull_byte, NULL, NULL, NULL);
    ds_set_v14_rates(&tx, 1200, 2400);
    load_tx(payload, 1);
    for (int i = 0; i < 20; i++)
        (void)ds_tx_get_bit(&tx);
    CHECK(tx.tx_extra_mark_bits == 10 && tx.tx_chars == 1,
          "V.14 underspeed inserts the scheduled idle marks");
}

static void test_v14_invalid_line_value_resets_receiver(void)
{
    data_stack_t rx;

    ds_init(&rx, DS_FRAMING_V14, NULL, NULL, push_byte, NULL);
    rx_sink_len = 0;
    ds_rx_put_bit(&rx, 0);
    ds_rx_put_bit(&rx, 1);
    ds_rx_put_bit(&rx, -1);

    CHECK(rx.rx_invalid_bits == 1 && rx.rx_hunting,
          "V.14 invalid line value is counted and resynchronises the receiver");
}

static void test_reset_clears_partial_character_and_rate_phase(void)
{
    data_stack_t tx, rx;
    const uint8_t payload[] = { 0x55, 0xAA };

    ds_init(&tx, DS_FRAMING_V14, pull_byte, NULL, NULL, NULL);
    ds_init(&rx, DS_FRAMING_V14, NULL, NULL, push_byte, NULL);
    ds_set_v14_rates(&tx, 2400, 2280);
    load_tx(payload, (int)sizeof(payload));
    for (int i = 0; i < 4; i++)
        ds_rx_put_bit(&rx, ds_tx_get_bit(&tx));

    ds_reset(&tx);
    ds_reset(&rx);
    CHECK(tx.tx_bits == 0 && tx.tx_mark_bits == 0 && tx.tx_rate_accum == 0
          && rx.rx_hunting && rx.rx_bits == 0,
          "data stack reset clears partial framing and rate phase");
}

static void test_raw_roundtrip(void)
{
    data_stack_t tx, rx;
    const uint8_t payload[] = { 0x00, 0x01, 0x7E, 0x80, 0xFF, 0x55 };

    ds_init(&tx, DS_FRAMING_RAW, pull_byte, NULL, NULL, NULL);
    ds_init(&rx, DS_FRAMING_RAW, NULL, NULL, push_byte, NULL);
    load_tx(payload, (int) sizeof(payload));

    for (int i = 0; i < (int) sizeof(payload) * 8; i++) {
        int bit = ds_tx_get_bit(&tx);
        if (bit == DS_TX_NO_DATA)
            break;
        ds_rx_put_bit(&rx, bit);
    }
    CHECK(rx_sink_len == (int) sizeof(payload)
          && memcmp(rx_sink, payload, sizeof(payload)) == 0,
          "RAW round-trip is byte exact");

    CHECK(ds_tx_get_bit(&tx) == DS_TX_NO_DATA,
          "RAW idle reports no data");
}

static void test_packed_byte_helpers(void)
{
    data_stack_t tx, rx;
    const uint8_t payload[] = "packed byte path \x00\x7f\xff test";
    uint8_t line[512];
    int line_bytes = ((int) sizeof(payload) * 10 + 7) / 8 + 8;

    ds_init(&tx, DS_FRAMING_V14, pull_byte, NULL, NULL, NULL);
    ds_init(&rx, DS_FRAMING_V14, NULL, NULL, push_byte, NULL);
    load_tx(payload, (int) sizeof(payload));

    ds_tx_fill_bytes(&tx, line, line_bytes);
    ds_rx_push_bytes(&rx, line, line_bytes);

    CHECK(rx_sink_len == (int) sizeof(payload)
          && memcmp(rx_sink, payload, sizeof(payload)) == 0,
          "V.14 packed-byte path is byte exact");

    /* Idle fill must be mark so the far-end receiver stays in hunt. */
    load_tx((const uint8_t *) "", 0);
    ds_tx_fill_bytes(&tx, line, 4);
    CHECK(line[0] == 0xFF && line[3] == 0xFF,
          "V.14 packed idle fill is mark");
}

/* V.90 consumes a non-byte-aligned number of bits per six-symbol frame.  This
 * mirrors its byte reservoir at d=29 and proves packed V.14 state remains
 * continuous across frame boundaries. */
static void test_v14_v90_style_reservoir(void)
{
    enum { PAYLOAD_LEN = 512, FRAME_BITS = 29, MAX_FRAMES = 2048 };
    data_stack_t tx, rx;
    uint8_t payload[PAYLOAD_LEN];
    uint64_t reservoir = 0;
    int reservoir_bits = 0;

    for (int i = 0; i < PAYLOAD_LEN; i++)
        payload[i] = (uint8_t)(i * 61 + 7);
    ds_init(&tx, DS_FRAMING_V14, pull_byte, NULL, NULL, NULL);
    ds_init(&rx, DS_FRAMING_V14, NULL, NULL, push_byte, NULL);
    load_tx(payload, PAYLOAD_LEN);

    for (int frame = 0; frame < MAX_FRAMES && rx_sink_len < PAYLOAD_LEN; frame++) {
        uint8_t packed[8];
        uint64_t frame_bits;
        int missing = FRAME_BITS - reservoir_bits;
        int needed = missing > 0 ? (missing + 7) / 8 : 0;

        ds_tx_fill_bytes(&tx, packed, needed);
        for (int i = 0; i < needed; i++) {
            reservoir |= (uint64_t)packed[i] << reservoir_bits;
            reservoir_bits += 8;
        }
        frame_bits = reservoir & ((1ULL << FRAME_BITS) - 1ULL);
        reservoir >>= FRAME_BITS;
        reservoir_bits -= FRAME_BITS;
        for (int i = 0; i < FRAME_BITS; i++)
            ds_rx_put_bit(&rx, (int)((frame_bits >> i) & 1ULL));
    }

    CHECK(rx_sink_len == PAYLOAD_LEN
          && memcmp(rx_sink, payload, PAYLOAD_LEN) == 0,
          "V.14 remains byte exact through V.90-style 29-bit frames");
}

typedef struct {
    uint8_t tx[2048];
    int tx_len;
    int tx_pos;
    uint8_t rx[2048];
    int rx_len;
    bool connected;
    bool xid;
    int xid_count;
    bool failed;
} lapm_endpoint_t;

static int lapm_pull(void *ctx)
{
    lapm_endpoint_t *ep = (lapm_endpoint_t *)ctx;

    return (ep->tx_pos < ep->tx_len) ? ep->tx[ep->tx_pos++] : -1;
}

static void lapm_push(void *ctx, uint8_t byte)
{
    lapm_endpoint_t *ep = (lapm_endpoint_t *)ctx;

    if (ep->rx_len < (int)sizeof(ep->rx))
        ep->rx[ep->rx_len++] = byte;
}

static void lapm_event(void *ctx, ds_link_event_t event)
{
    lapm_endpoint_t *ep = (lapm_endpoint_t *)ctx;

    if (event == DS_LINK_CONNECTED)
        ep->connected = true;
    else if (event == DS_LINK_XID_NEGOTIATED) {
        ep->xid = true;
        ep->xid_count++;
    }
    else if (event == DS_LINK_ERROR || event == DS_LINK_UNSUPPORTED)
        ep->failed = true;
}

typedef struct { uint8_t bytes[96]; int len, count; } live_xid_wire_t;

static void capture_live_xid(void *ctx,const uint8_t *p,int n,int ok)
{
    live_xid_wire_t *w = ctx;
    if (ok && n>=3 && n<=(int)sizeof(w->bytes) && (p[1]&0xef)==0xaf && p[2]==0x82) {
        memcpy(w->bytes,p,(size_t)n);
        w->len=n;
        w->count++;
    }
}

static bool xid_wire_contains(const live_xid_wire_t *w,const uint8_t *seq,int len)
{
    for (int i=0;i+len<=w->len;i++)
        if (!memcmp(w->bytes+i,seq,(size_t)len)) return true;
    return false;
}

/* V.42bis 5.1/5.6 and V.44 7.3/7.4.1: XID after SABME
   is not C-INIT. Exercise two independent codecs with a warmed dictionary,
   then inject a valid peer XID at the LAPM frame receive seam. The peer
   continues to encode/decode with its original dictionary. */
static void test_live_xid_dictionary(int compression, int p0, bool reverse,
                                     int full, bool pending)
{
    data_stack_t caller = {0}, answerer = {0};
    lapm_endpoint_t ce = {0}, ae = {0};
    bool ci = false, ai = false, ok = false;
    data_stack_t *target = reverse ? &caller : &answerer;
    v42_negotiated_parameters_t before, after;
    live_xid_wire_t captured = {0};
    hdlc_tx_state_t *injector = NULL;
    hdlc_rx_state_t *wire = NULL;
    uint8_t xid[96] = {reverse ? 1 : 3,0xaf,0x82,
        0x80,0,19,3,3,0x8a,0x89,0,5,2,4,0,6,2,4,0,7,1,15,8,1,15};
    int len = 25;
    uint8_t bis[] = {0xf0,0,15,0,3,'V','4','2',1,1,3,2,2,4,0,3,1,32};
    uint8_t v44[] = {0xff,0x40,3,'V','4','4',0x41,1,0,0x42,1,3,
        0x43,2,2,0,0x44,2,2,0,0x45,1,32,0x46,1,32,
        0x47,2,4,0,0x48,2,4,0};
    if (full) {
        bis[10] = full==2 ? (compression==0 ? 3 : 0) : reverse ? ((p0&1)<<1)|((p0&2)>>1) : p0;
        if (full==2) v44[11]=1;
        const uint8_t *tail = compression == 44 ? v44 : bis;
        int n = compression == 44 ? sizeof(v44) : sizeof(bis);
        memcpy(xid+len,tail,(size_t)n);
        len += n;
    }
    if (full==3) xid[5]=0xff; /* malformed group length: no response/commit */
    ce.tx_len = ae.tx_len = 1024;
    for (int i=0;i<2048;i++) {
        ce.tx[i]=(uint8_t)("ABCDABCCDCBA"[i%12] + (i%60)/12);
        ae.tx[i]=(uint8_t)("WXYZZYXXYYZZ"[i%12] + (i%60)/12);
    }
    if (compression == 44) {
        ci = ds_init_v44(&caller,true,false,9600,NULL,lapm_pull,&ce,lapm_push,&ce,lapm_event,&ce)==0;
        ai = ds_init_v44(&answerer,false,false,9600,NULL,lapm_pull,&ae,lapm_push,&ae,lapm_event,&ae)==0;
    } else {
        ci = ds_init_v42_ex(&caller,true,false,9600,p0,1024,32,lapm_pull,&ce,lapm_push,&ce,lapm_event,&ce)==0;
        ai = ds_init_v42_ex(&answerer,false,false,9600,p0,1024,32,lapm_pull,&ae,lapm_push,&ae,lapm_event,&ae)==0;
    }
    if (!ci || !ai) goto done;
    for (int i=0;i<9600*10;i++) {
        ds_rx_put_bit(&answerer,ds_tx_get_bit(&caller));
        ds_rx_put_bit(&caller,ds_tx_get_bit(&answerer));
        if (ce.rx_len==1024 && ae.rx_len==1024
            && ds_lapm_tx_drained(&caller) && ds_lapm_tx_drained(&answerer)) break;
    }
    if (ce.rx_len!=1024 || ae.rx_len!=1024
        || memcmp(ce.rx,ae.tx,1024) || memcmp(ae.rx,ce.tx,1024)
        || v42_get_negotiated_parameters(target->v42,&before)) goto done;
    if (before.single_srej) xid[8] |= 4;
    if (before.extended_fcs) xid[10] |= 1;
    wire = hdlc_rx_init(NULL,before.extended_fcs,false,1,capture_live_xid,&captured);
    if (!wire) goto done;
    if (pending) {
        ce.tx_len=ae.tx_len=2048;
        /* Ensure the next burst is still outstanding in LAPM when the
           negotiation arrives. DTE and compressor queues are live. */
        for (int i=0;i<128;i++) {
            ds_rx_put_bit(&answerer,ds_tx_get_bit(&caller));
            ds_rx_put_bit(&caller,ds_tx_get_bit(&answerer));
        }
        if (ds_lapm_tx_drained(target)) goto done;
        /* Inject at the decoded-frame seam while both streams continue
           clocking unchanged. This tests outstanding/partially sent data. */
        lapm_receive(target->v42,xid,len,1);
    } else {
        /* Both payload queues are drained. Introduce a complete HDLC XID
           with CRC and flags in the otherwise idle bit direction, and
           observe the response independently on the real HDLC path. */
        injector = hdlc_tx_init(NULL,before.extended_fcs,1,false,NULL,NULL);
        if (!injector) goto done;
        hdlc_tx_flags(injector,16);
        if (hdlc_tx_frame(injector,xid,len)) goto done;
        for (int i=0;i<2048;i++) {
            ds_rx_put_bit(target,hdlc_tx_get_bit(injector));
            int bit=ds_tx_get_bit(target);
            hdlc_rx_put_bit(wire,bit);
            ds_rx_put_bit(reverse?&answerer:&caller,bit);
        }
        ce.tx_len=ae.tx_len=2048;
    }
    if (v42_get_negotiated_parameters(target->v42,&after)) goto done;
    bool same = before.single_srej == after.single_srej
         && before.extended_fcs == after.extended_fcs
         && before.compression_p0 == after.compression_p0
         && before.v42bis_initiator_local == after.v42bis_initiator_local
         && before.compression_p1 == after.compression_p1
         && before.compression_p2 == after.compression_p2
         && before.v44_valid == after.v44_valid
         && (!before.v44_valid || !memcmp(&before.v44,&after.v44,sizeof(before.v44)));
    for (int i=0;i<9600*10;i++) {
        int cbit=ds_tx_get_bit(&caller);
        ds_rx_put_bit(&answerer,cbit);
        int abit=ds_tx_get_bit(&answerer);
        ds_rx_put_bit(&caller,abit);
        hdlc_rx_put_bit(wire,reverse?cbit:abit);
        if (ce.failed || ae.failed) break;
        if (ce.rx_len==2048 && ae.rx_len==2048
            && ds_lapm_tx_drained(&caller) && ds_lapm_tx_drained(&answerer)) break;
    }
    bool reply_ok;
    if (compression==44) {
        const uint8_t seq[] = {0xff,0x40,3,'V','4','4',0x41,1,0,0x42,1,
                               (uint8_t)before.v44.directions};
        reply_ok = xid_wire_contains(&captured,seq,sizeof(seq));
    } else {
        int reply_p0=reverse?((p0&1)<<1)|((p0&2)>>1):p0;
        const uint8_t seq[] = {0xf0,0,15,0,3,'V','4','2',1,1,(uint8_t)reply_p0,
                               2,2,4,0,3,1,32};
        reply_ok = xid_wire_contains(&captured,seq,sizeof(seq));
    }
    ok = same && (full==3 ? captured.count==0 : reply_ok && captured.count==1)
      && ce.xid_count==1 && ae.xid_count==1
      && ds_link_is_ready(&caller) && ds_link_is_ready(&answerer)
      && !ce.failed && !ae.failed && ce.rx_len==2048 && ae.rx_len==2048
      && !memcmp(ce.rx,ae.tx,2048) && !memcmp(ae.rx,ce.tx,2048);
    if (!ok) fprintf(stderr,"live XID comp=%d p0=%d reverse=%d full=%d pending=%d same=%d reply=%d count=%d rx=%d/%d failed=%d/%d\n",
                     compression,p0,reverse,full,pending,same,reply_ok,captured.count,ce.rx_len,ae.rx_len,ce.failed,ae.failed);
done:
    if (wire) hdlc_rx_free(wire);
    if (injector) hdlc_tx_free(injector);
    if (ci) ds_release(&caller);
    if (ai) ds_release(&answerer);
    char label[128];
    snprintf(label,sizeof(label),"%s live XID P0=%d role=%s %s %s preserves dictionary and data",
             compression==44?"V.44":compression==0?"plain LAPM":"V.42bis",p0,reverse?"caller":"answerer",
             full==3?"malformed":full==2?"attempted change":full?"same parameters":"link-only",pending?"pending":"drained");
    CHECK(ok,label);
}

/* V.42 7.7 and 8.7.1: drain compressor and acknowledged frame queue
   before L-RELEASE. Start a DISC only after the external source is empty
   and ds_lapm_tx_drained() reports true, not simply after pull() has run. */
static void test_orderly_drain(int compression)
{
    data_stack_t caller = {0}, answerer = {0};
    lapm_endpoint_t ce = {0}, ae = {0};
    bool initialized = false, peer_initialized = false, waiting_for_ack = false;
    bool release_started = false, ok = false;
    ce.tx_len = (int)sizeof(ce.tx);
    uint32_t seed = 0x10203040;
    for (int i=0; i<ce.tx_len; i++) {
        seed = seed*1664525U + 1013904223U;
        ce.tx[i] = i < ce.tx_len/2 ? (uint8_t)(seed >> 24) : (uint8_t)("MODEM"[i%5]);
    }
    if (compression == 44) {
        initialized = ds_init_v44(&caller,true,false,9600,NULL,
                                   lapm_pull,&ce,lapm_push,&ce,lapm_event,&ce) == 0;
        peer_initialized = ds_init_v44(&answerer,false,false,9600,NULL,
                                       lapm_pull,&ae,lapm_push,&ae,lapm_event,&ae) == 0;
    } else {
        initialized = ds_init_v42_ex(&caller,true,false,9600,compression,1024,32,
                                     lapm_pull,&ce,lapm_push,&ce,lapm_event,&ce) == 0;
        peer_initialized = ds_init_v42_ex(&answerer,false,false,9600,compression,1024,32,
                                           lapm_pull,&ae,lapm_push,&ae,lapm_event,&ae) == 0;
    }
    if (initialized && peer_initialized) {
        for (int tick=0; tick<9600*15; tick++) {
            int bit = ds_tx_get_bit(&caller);
            if (caller.link_ready && !release_started && tick%12001 == 0)
                bit ^= 1;
            ds_rx_put_bit(&answerer,bit);
            ds_rx_put_bit(&caller,ds_tx_get_bit(&answerer));
            if (!release_started && caller.link_ready && ce.tx_pos == ce.tx_len) {
                if (!ds_lapm_tx_drained(&caller))
                    waiting_for_ack = true;
                else {
                    if (ae.rx_len != ce.tx_len || memcmp(ae.rx,ce.tx,ce.tx_len))
                        break;
                    release_started = true;
                    ds_stop_link(&caller);
                }
            }
            if (release_started && !caller.link_ready && !answerer.link_ready) {
                ok = waiting_for_ack && !ce.failed && !ae.failed
                  && ae.rx_len == ce.tx_len && !memcmp(ae.rx,ce.tx,ce.tx_len)
                  && v42_get_release_result(caller.v42) == V42_RELEASE_CONFIRMED
                  && v42_get_release_result(answerer.v42) == V42_RELEASE_REMOTE;
                break;
            }
        }
    }
    const char *label = compression == 44 ? "V.44" : compression == 3 ? "V.42bis" : "plain LAPM";
    char desc[120];
    snprintf(desc,sizeof(desc),"%s orderly drain waits for final ACK and preserves payload before DISC",label);
    CHECK(ok,desc);
    if (initialized) ds_release(&caller);
    if (peer_initialized) ds_release(&answerer);
}

static void test_lapm_data_stack_case(bool detect, int offer, int peer_offer,
                                      bool repeated, bool corrupt, int dictionary, const char *label)
{
    data_stack_t caller;
    data_stack_t answerer;
    lapm_endpoint_t caller_ep;
    lapm_endpoint_t answerer_ep;
    bool caller_initialized;
    bool answerer_initialized;

    memset(&caller_ep, 0, sizeof(caller_ep));
    memset(&answerer_ep, 0, sizeof(answerer_ep));
    memset(&caller, 0, sizeof(caller));
    memset(&answerer, 0, sizeof(answerer));
    caller_ep.tx_len = 1024;
    answerer_ep.tx_len = 1024;
    for (int i = 0; i < 1024; i++) {
        caller_ep.tx[i] = (uint8_t)(repeated ? "ABCD"[i % 4] : (i * 29 + 3));
        answerer_ep.tx[i] = (uint8_t)(repeated ? "xyz0"[i % 4] : (i * 47 + 11));
    }

    caller_initialized = ds_init_v42_ex(&caller, true, detect, 9600, offer, dictionary > 2048 ? dictionary : 2048, 64,
                                     lapm_pull, &caller_ep,
                                     lapm_push, &caller_ep,
                                     lapm_event, &caller_ep) == 0;
    answerer_initialized = ds_init_v42_ex(&answerer, false, detect, 9600, peer_offer, dictionary, 32,
                                       lapm_pull, &answerer_ep,
                                       lapm_push, &answerer_ep,
                                       lapm_event, &answerer_ep) == 0;
    if (caller_initialized && answerer_initialized) {
        for (int tick = 0; tick < 9600 * 10; tick++) {
            int bit = ds_tx_get_bit(&caller);
            /* Finite burst of recurring faults; an unbounded fixed-period
               fault can phase-lock to T401 and destroy every retry. Retain
               the first loss and multiple retries, then demand exact recovery. */
            if (corrupt && caller.link_ready && tick < 9600*3 && tick % 1703 == 0)
                bit ^= 1;
            ds_rx_put_bit(&answerer, bit);
            ds_rx_put_bit(&caller, ds_tx_get_bit(&answerer));
            if (caller_ep.rx_len == answerer_ep.tx_len
                && answerer_ep.rx_len == caller_ep.tx_len) {
                break;
            }
        }
    }

    if (getenv("DS_TEST_DEBUG"))
        printf("debug %s: conn %d %d xid %d %d failed %d %d rx %d/%d %d/%d\n", label,
               caller_ep.connected, answerer_ep.connected, caller_ep.xid, answerer_ep.xid,
               caller_ep.failed, answerer_ep.failed, caller_ep.rx_len, answerer_ep.tx_len,
               answerer_ep.rx_len, caller_ep.tx_len);
    CHECK(caller_initialized && answerer_initialized
          && caller_ep.connected && answerer_ep.connected
          && caller_ep.xid && answerer_ep.xid
          && ds_link_is_ready(&caller) && ds_link_is_ready(&answerer)
          && !caller_ep.failed && !answerer_ep.failed
          && caller_ep.rx_len == answerer_ep.tx_len
          && answerer_ep.rx_len == caller_ep.tx_len
          && memcmp(caller_ep.rx, answerer_ep.tx,
                    (size_t)answerer_ep.tx_len) == 0
          && memcmp(answerer_ep.rx, caller_ep.tx,
                    (size_t)caller_ep.tx_len) == 0,
          label);
    if (caller_initialized && answerer_initialized)
    {
        v42_negotiated_parameters_t cp, ap;
        CHECK(v42_get_negotiated_parameters(caller.v42, &cp) == 0
              && v42_get_negotiated_parameters(answerer.v42, &ap) == 0
              && cp.compression_p0 == (offer & peer_offer)
              && ap.compression_p0 == cp.compression_p0
              && cp.compression_p1 == dictionary && ap.compression_p1 == dictionary
              && cp.compression_p2 == 32 && ap.compression_p2 == 32,
              "V.42bis directions and smaller dictionary/string limits agree");
        if (repeated && (offer & peer_offer))
        {
            CHECK(!(offer & peer_offer & 1) || caller.v42_tx_wire_bytes < 512,
                  "initiator compression reduces application bytes on the wire");
            CHECK(!(offer & peer_offer & 2) || answerer.v42_tx_wire_bytes < 512,
                  "responder compression reduces application bytes on the wire");
        }
        /* V.42 8.4.9.1: mid-call SABME must terminate rather than
           reset compression state underneath queued application data. */
        const uint8_t sabme[] = {1, 0x7f};
        lapm_receive(caller.v42, sabme, sizeof(sabme), 1);
        caller_ep.rx_len = 0;
        const uint8_t fresh[] = {1, 0, 0, 'O', 'K'};
        lapm_receive(caller.v42, fresh, sizeof(fresh), 1);
        CHECK(!ds_link_is_ready(&caller) && caller_ep.rx_len == 0,
              "V.42bis connected SABME terminates without delivering new bytes");
        /* New LAPM establishment must initialize a fresh codec/dictionary. */
        caller_ep.tx_pos = answerer_ep.tx_pos = 0;
        caller_ep.rx_len = answerer_ep.rx_len = 0;
        ds_reset(&caller);
        ds_reset(&answerer);
        for (int tick = 0; tick < 9600 * 10; tick++)
        {
            ds_rx_put_bit(&answerer, ds_tx_get_bit(&caller));
            ds_rx_put_bit(&caller, ds_tx_get_bit(&answerer));
            if (caller_ep.rx_len == 1024 && answerer_ep.rx_len == 1024)
                break;
        }
        CHECK(caller_ep.rx_len == 1024 && answerer_ep.rx_len == 1024
              && memcmp(caller_ep.rx, answerer_ep.tx, 1024) == 0
              && memcmp(answerer_ep.rx, caller_ep.tx, 1024) == 0,
              "V.42bis dictionaries restart with a new LAPM session");
    }
    if (caller_initialized)
        ds_release(&caller);
    if (answerer_initialized)
        ds_release(&answerer);
}

static int malformed_peer_frame(void *ctx, uint8_t *msg, int max_len)
{
    int n = 0;
    while (n < max_len)
    {
        int byte = lapm_pull(ctx);
        if (byte < 0)
            break;
        msg[n++] = (uint8_t)byte;
    }
    return n;
}

/* A CRC-valid LAPM I-frame can still contain invalid compression data. */
static void test_compression_error(void)
{
    data_stack_t caller;
    lapm_endpoint_t caller_ep = {0}, peer_ep = {0};
    /* ECM, then nine-bit code 291, absent from the fresh dictionary. */
    static const uint8_t invalid[] = {0, 0, 0x23, 0x01};
    memcpy(peer_ep.tx, invalid, sizeof(invalid));
    peer_ep.tx_len = sizeof(invalid);
    v42_state_t *peer = v42_init(NULL, false, false, malformed_peer_frame, NULL, &peer_ep);
    bool initialized = ds_init_v42(&caller, true, false, 9600,
                                   lapm_pull, &caller_ep, lapm_push, &caller_ep,
                                   lapm_event, &caller_ep) == 0;
    if (peer && initialized)
    {
        v42_set_compression(peer, 3, 512, 32);
        v42_restart(peer);
        for (int tick = 0; tick < 9600 * 5 && !caller_ep.failed; tick++)
        {
            v42_rx_bit(peer, ds_tx_get_bit(&caller));
            ds_rx_put_bit(&caller, v42_tx_bit(peer));
        }
    }
    CHECK(peer && initialized && caller_ep.failed && caller.compression_failed
          && !ds_link_is_ready(&caller) && caller_ep.rx_len == 0,
          "invalid compressed data reports link error without fabricated output");
    if (initialized && caller.v42bis)
    {
        const uint8_t sabme[] = {1, 0x7f};
        const uint8_t fresh[] = {1, 0, 0, 'O', 'K'};
        lapm_receive(caller.v42, sabme, sizeof(sabme), 1);
        lapm_receive(caller.v42, fresh, sizeof(fresh), 1);
        CHECK(caller.compression_failed && !ds_link_is_ready(&caller)
              && caller_ep.rx_len == 0,
              "V.42bis C-ERROR release cannot be cancelled by SABME");
        /* New physical session: negotiate again before resetting codec. */
        peer_ep.tx_len = peer_ep.tx_pos = 0;
        caller_ep.rx_len = 0;
        ds_reset(&caller);
        v42_restart(peer);
        for (int tick=0; tick<9600*5 && !ds_link_is_ready(&caller); tick++) {
            v42_rx_bit(peer,ds_tx_get_bit(&caller));
            ds_rx_put_bit(&caller,v42_tx_bit(peer));
        }
        lapm_receive(caller.v42, fresh, sizeof(fresh), 1);
        CHECK(!caller.compression_failed && ds_link_is_ready(&caller)
              && caller_ep.rx_len == 2 && !memcmp(caller_ep.rx, "OK", 2),
              "V.42bis C-ERROR clears on fresh negotiated physical session");

    }
    if (initialized)
        ds_release(&caller);
    if (peer)
        v42_free(peer);
}

static void test_v44_stack(int caller_direction, int answerer_direction,
                            bool detect, bool corrupt, bool plain_peer, const char *label)
{
    data_stack_t caller = {0}, answerer = {0};
    lapm_endpoint_t ce = {0}, ae = {0};
    v42_v44_parameters_t cp = {0, caller_direction, 1024, 768, 64, 48, 3072, 2048};
    v42_v44_parameters_t ap = {0, answerer_direction, 512, 2048, 32, 64, 1024, 4096};
    ce.tx_len = ae.tx_len = 1024;
    for (int i = 0; i < 1024; i++) {
        ce.tx[i] = (uint8_t)"ABCDEFGH"[i % 8];
        ae.tx[i] = (uint8_t)"01234567"[i % 8];
    }
    bool ci = ds_init_v44(&caller, true, detect, 9600, &cp,
                           lapm_pull,&ce,lapm_push,&ce,lapm_event,&ce) == 0;
    bool ai = plain_peer
        ? ds_init_v42_ex(&answerer,false,detect,9600,0,512,6,
                          lapm_pull,&ae,lapm_push,&ae,lapm_event,&ae) == 0
        : ds_init_v44(&answerer,false,detect,9600,&ap,
                      lapm_pull,&ae,lapm_push,&ae,lapm_event,&ae) == 0;
    if (ci && ai) {
        for (int tick = 0; tick < 9600 * 10; tick++) {
            int bit = ds_tx_get_bit(&caller);
            if (corrupt && caller.link_ready && tick % 1703 == 0) bit ^= 1;
            ds_rx_put_bit(&answerer,bit);
            ds_rx_put_bit(&caller,ds_tx_get_bit(&answerer));
            if (ce.rx_len == 1024 && ae.rx_len == 1024) break;
        }
    }
    CHECK(ci && ai && !ce.failed && !ae.failed && ce.connected && ae.connected
          && ce.rx_len == 1024 && ae.rx_len == 1024
          && memcmp(ce.rx,ae.tx,1024) == 0 && memcmp(ae.rx,ce.tx,1024) == 0, label);
    if (ci && ai) {
        v42_negotiated_parameters_t cn = {0}, an = {0};
        bool got = v42_get_negotiated_parameters(caller.v42,&cn) == 0
                   && v42_get_negotiated_parameters(answerer.v42,&an) == 0;
        int cd = plain_peer ? 0 : caller_direction
            & (((answerer_direction & 1) << 1) | ((answerer_direction & 2) >> 1));
        int ad = ((cd & 1) << 1) | ((cd & 2) >> 1);
        CHECK(got && cn.compression_p0 == 0 && an.compression_p0 == 0
              && (plain_peer ? !cn.v44_valid && !an.v44_valid
                  : cn.v44_valid && an.v44_valid && cn.v44.directions == cd
                    && an.v44.directions == ad && cn.v44.tx_codewords == 1024
                    && cn.v44.rx_codewords == 512 && cn.v44.tx_max_string == 64
                    && cn.v44.rx_max_string == 32 && cn.v44.tx_history == 3072
                    && cn.v44.rx_history == 1024
                    && cn.v44.tx_codewords == an.v44.rx_codewords
                    && cn.v44.rx_codewords == an.v44.tx_codewords
                    && cn.v44.tx_history == an.v44.rx_history
                    && cn.v44.rx_history == an.v44.tx_history),
              "V.44 negotiates complementary directions and asymmetric limits");
        CHECK(!(cd & 1) || caller.v42_tx_wire_bytes < 512,
              "V.44 caller compression reduces wire bytes");
        CHECK(!(ad & 1) || answerer.v42_tx_wire_bytes < 512,
              "V.44 answerer compression reduces wire bytes");
        /* Idle gaps and physical rate changes preserve the existing dictionaries. */
        for (int tick = 0; tick < 4096; tick++) {
            ds_rx_put_bit(&answerer,ds_tx_get_bit(&caller));
            ds_rx_put_bit(&caller,ds_tx_get_bit(&answerer));
        }
        v42_set_bit_rate(caller.v42,19200);
        v42_set_bit_rate(answerer.v42,19200);
        ce.tx_pos = ae.tx_pos = ce.rx_len = ae.rx_len = 0;
        for (int tick = 0; tick < 19200 * 5; tick++) {
            ds_rx_put_bit(&answerer,ds_tx_get_bit(&caller));
            ds_rx_put_bit(&caller,ds_tx_get_bit(&answerer));
            if (ce.rx_len == 1024 && ae.rx_len == 1024) break;
        }
        CHECK(ce.rx_len == 1024 && ae.rx_len == 1024
              && memcmp(ce.rx,ae.tx,1024) == 0 && memcmp(ae.rx,ce.tx,1024) == 0,
              "V.44 preserves dictionary context across idle and line-rate changes");
        ce.tx_pos = ae.tx_pos = ce.rx_len = ae.rx_len = 0;
        ds_reset(&caller); ds_reset(&answerer);
        for (int tick = 0; tick < 19200 * 10; tick++) {
            ds_rx_put_bit(&answerer,ds_tx_get_bit(&caller));
            ds_rx_put_bit(&caller,ds_tx_get_bit(&answerer));
            if (ce.rx_len == 1024 && ae.rx_len == 1024) break;
        }
        CHECK(ce.rx_len == 1024 && ae.rx_len == 1024
              && memcmp(ce.rx,ae.tx,1024) == 0 && memcmp(ae.rx,ce.tx,1024) == 0,
              "V.44 C-INIT restarts dictionaries with a new LAPM session");
        if (cd & 2) {
            /* Fresh negotiated dictionary, then invalid codeword. */
            const uint8_t sabme[] = {1,0x7f};
            const uint8_t invalid[] = {1,0,0,0x7f};
            const uint8_t fresh[] = {1,0,0,'O' << 1,'K' << 1};
            ce.tx_len = ae.tx_len = ce.tx_pos = ae.tx_pos = ce.rx_len = ae.rx_len = 0;
            ds_reset(&caller); ds_reset(&answerer);
            for (int tick=0; tick<19200*5 && !ds_link_is_ready(&caller); tick++) {
                ds_rx_put_bit(&answerer,ds_tx_get_bit(&caller));
                ds_rx_put_bit(&caller,ds_tx_get_bit(&answerer));
            }
            lapm_receive(caller.v42,invalid,sizeof(invalid),1);
            CHECK(ce.failed && caller.compression_failed && !ds_link_is_ready(&caller)
                  && !ce.rx_len, "V.44 invalid codeword stops delivery");
            lapm_receive(caller.v42,sabme,sizeof(sabme),1);
            lapm_receive(caller.v42,fresh,sizeof(fresh),1);
            CHECK(!ds_link_is_ready(&caller) && caller.compression_failed && !ce.rx_len,
                  "V.44 C-ERROR release cannot be cancelled by SABME");
            ds_reset(&caller); ds_reset(&answerer);
            for (int tick=0; tick<19200*5 && !ds_link_is_ready(&caller); tick++) {
                ds_rx_put_bit(&answerer,ds_tx_get_bit(&caller));
                ds_rx_put_bit(&caller,ds_tx_get_bit(&answerer));
            }
            lapm_receive(caller.v42,fresh,sizeof(fresh),1);
            CHECK(ds_link_is_ready(&caller) && !caller.compression_failed
                  && ce.rx_len == 2 && !memcmp(ce.rx,"OK",2),
                  "V.44 C-ERROR clears on fresh negotiated physical session");
        }
    }
    if (ci) ds_release(&caller);
    if (ai) ds_release(&answerer);
}

/* Random payloads through the bit interface with idle gaps between bursts. */
static void test_v14_bursty_random(void)
{
    data_stack_t tx, rx;
    uint8_t payload[1024];
    uint8_t expected[1024];
    int total = 0;

    srand(1234);
    ds_init(&tx, DS_FRAMING_V14, pull_byte, NULL, NULL, NULL);
    ds_init(&rx, DS_FRAMING_V14, NULL, NULL, push_byte, NULL);
    rx_sink_len = 0;

    for (int burst = 0; burst < 8; burst++) {
        int n = 1 + rand() % 128;

        for (int i = 0; i < n; i++)
            payload[i] = (uint8_t) rand();
        memcpy(expected + total, payload, (size_t) n);
        total += n;

        memcpy(tx_fifo, payload, (size_t) n);
        tx_fifo_len = n;
        tx_fifo_pos = 0;

        for (int i = 0; i < n * 10; i++)
            ds_rx_put_bit(&rx, ds_tx_get_bit(&tx));
        /* idle gap */
        for (int i = 0; i < rand() % 40; i++)
            ds_rx_put_bit(&rx, ds_tx_get_bit(&tx));
    }

    CHECK(rx_sink_len == total && memcmp(rx_sink, expected, (size_t) total) == 0,
          "V.14 bursty random payload is byte exact");
}

/* Numbered lines, as the live soak sends: compress well, like most DTE text. */
typedef struct {
    uint32_t tx_line;
    int tx_pos;
    char tx_buf[16];
    uint32_t rx_line;
    int rx_pos;
    char rx_buf[16];
    uint64_t rx_bytes;
    bool rx_bad;
    bool connected;
} lines_endpoint_t;

static int lines_pull(void *ctx)
{
    lines_endpoint_t *ep = (lines_endpoint_t *)ctx;

    if (ep->tx_pos == 0)
        snprintf(ep->tx_buf, sizeof(ep->tx_buf), "D%07u\r\n", (unsigned)ep->tx_line);
    {
        int c = (uint8_t)ep->tx_buf[ep->tx_pos++];

        if (ep->tx_pos == 10) {
            ep->tx_pos = 0;
            ep->tx_line++;
        }
        return c;
    }
}

static void lines_push(void *ctx, uint8_t byte)
{
    lines_endpoint_t *ep = (lines_endpoint_t *)ctx;

    if (ep->rx_pos == 0)
        snprintf(ep->rx_buf, sizeof(ep->rx_buf), "D%07u\r\n", (unsigned)ep->rx_line);
    if ((char)byte != ep->rx_buf[ep->rx_pos])
        ep->rx_bad = true;
    if (++ep->rx_pos == 10) {
        ep->rx_pos = 0;
        ep->rx_line++;
    }
    ep->rx_bytes++;
}

static void lines_event(void *ctx, ds_link_event_t event)
{
    lines_endpoint_t *ep = (lines_endpoint_t *)ctx;

    if (event == DS_LINK_CONNECTED)
        ep->connected = true;
}

/* V.42bis must fill I-frames.  LAPM's window is k FRAMES, and with a round
   trip longer than k frame times the window, not the line, sets the rate.
   A frame carrying the compressed form of only 128 DTE octets then caps the
   DTE rate at k*128 octets per round trip -- compression buys nothing --
   which is the ~20 kbit/s both ways a live 54666/31200 V.90 call delivered.
   Run both directions saturated through a 400 ms delay line each way. */
static void test_v42bis_fills_frames_on_long_round_trip(void)
{
    enum { RATE = 56000, ONE_WAY_BITS = RATE*400/1000, SECONDS = 20 };
    static uint8_t down_line[ONE_WAY_BITS], up_line[ONE_WAY_BITS];
    data_stack_t caller, answerer;
    lines_endpoint_t cep, aep;
    int pos = 0;
    uint64_t start_c = 0, start_a = 0;
    bool measuring = false;
    double rtt_s, window_bound, caller_rate, answerer_rate;

    memset(&caller, 0, sizeof(caller));
    memset(&answerer, 0, sizeof(answerer));
    memset(&cep, 0, sizeof(cep));
    memset(&aep, 0, sizeof(aep));
    memset(down_line, 1, sizeof(down_line));
    memset(up_line, 1, sizeof(up_line));
    if (ds_init_v42_ex(&caller, true, false, RATE, 3, 2048, 32,
                       lines_pull, &cep, lines_push, &cep, lines_event, &cep) != 0
        || ds_init_v42_ex(&answerer, false, false, RATE, 3, 2048, 32,
                          lines_pull, &aep, lines_push, &aep, lines_event, &aep) != 0) {
        CHECK(false, "V.42bis long round trip: init");
        return;
    }
    for (long tick = 0; tick < (long)RATE*(SECONDS + 5); tick++) {
        int cb = ds_tx_get_bit(&caller);
        int ab = ds_tx_get_bit(&answerer);

        ds_rx_put_bit(&answerer, up_line[pos]);
        ds_rx_put_bit(&caller, down_line[pos]);
        up_line[pos] = (uint8_t)cb;
        down_line[pos] = (uint8_t)ab;
        if (++pos == ONE_WAY_BITS)
            pos = 0;
        if (!measuring && cep.connected && aep.connected && tick >= RATE*3) {
            measuring = true;
            start_c = cep.rx_bytes;
            start_a = aep.rx_bytes;
            tick = 0;   /* measure exactly SECONDS from here */
            continue;
        }
        if (measuring && tick == (long)RATE*SECONDS)
            break;
    }
    caller_rate = (double)(cep.rx_bytes - start_c)/SECONDS;
    answerer_rate = (double)(aep.rx_bytes - start_a)/SECONDS;
    /* What 15 frames of 128 DTE octets per round trip would allow. */
    rtt_s = 0.8 + 131.0*8/RATE;
    window_bound = 15.0*128/rtt_s;
    printf("V.42bis 400 ms each way: %.0f and %.0f DTE octets/s "
           "(uncompressed-window bound %.0f, line %d)\n",
           caller_rate, answerer_rate, window_bound, RATE/8);
    CHECK(measuring && !cep.rx_bad && !aep.rx_bad
          && caller_rate > 2.0*window_bound && answerer_rate > 2.0*window_bound,
          "V.42bis fills I-frames: compression multiplies window-limited throughput");
    ds_release(&caller);
    ds_release(&answerer);
}

/* V.42 Appendix I.2/I.3 b): a non-error-correcting originator's DTE was
 * told to go ahead at CONNECT, so what it sends inside the answerer's T400
 * is user data.  The fallback must forward it, after the fallback event. */
static int fallback_events;
static int fallback_sink_at_event;

static void fallback_event(void *ctx, ds_link_event_t event)
{
    (void) ctx;
    if (event == DS_LINK_FALLBACK) {
        fallback_events++;
        fallback_sink_at_event = rx_sink_len;
    }
}

static void test_detection_fallback_forwards_early_data(void)
{
    static const uint8_t msg[] = "COURIER-X2-HOST-0123456789\r\n";
    data_stack_t peer;
    data_stack_t answerer;
    int len = (int) sizeof(msg) - 1;

    fallback_events = 0;
    fallback_sink_at_event = -1;
    load_tx(msg, len);
    ds_init(&peer, DS_FRAMING_V14, pull_byte, NULL, NULL, NULL);
    ds_set_v14_rates(&peer, 9600, 9600);
    if (ds_init_v42(&answerer, false, true, 9600, NULL, NULL, push_byte, NULL,
                    fallback_event, NULL) != 0) {
        CHECK(0, "V.42 detection fallback forwards data sent inside T400");
        return;
    }
    ds_set_fallback_buffered(&answerer, true);
    int answerer_zeros = 0;
    for (int tick = 0; tick < 9600 * 3; tick++) {
        ds_rx_put_bit(&answerer, ds_tx_get_bit(&peer));
        /* V.42 7.2.1.3: marks until detection ends, then V.14 idle -- no
           lone 0 for the peer to read as a start bit. */
        if (ds_tx_get_bit(&answerer) == 0)
            answerer_zeros++;
    }
    CHECK(answerer_zeros == 0, "V.42 answerer sends only marks through detection and fallback");
    CHECK(fallback_events == 1 && fallback_sink_at_event == 0
          && rx_sink_len == len && memcmp(rx_sink, msg, (size_t) len) == 0
          && answerer.framing == DS_FRAMING_V14,
          "V.42 detection fallback forwards data sent inside T400 (Appendix I.3 b)");
    ds_release(&answerer);
}

static int observed[2][16], observed_count[2];
static void observe_wire(data_stack_t *s, int dir, int bit)
{
    (void)s;
    if (observed_count[dir] < 16) observed[dir][observed_count[dir]++] = bit;
}
static void test_wire_observer(void)
{
    data_stack_t tx, rx;
    uint8_t payload = 0xa5;
    load_tx(&payload, 1);
    ds_init(&tx, DS_FRAMING_RAW, pull_byte, NULL, push_byte, NULL);
    ds_init(&rx, DS_FRAMING_RAW, pull_byte, NULL, push_byte, NULL);
    ds_set_wire_observer(observe_wire);
    for (int i = 0; i < 8; i++) ds_rx_put_bit(&rx, ds_tx_get_bit(&tx));
    CHECK(ds_tx_get_bit(&tx) == DS_TX_NO_DATA, "wire observer preserves idle status");
    ds_set_wire_observer(NULL);
    CHECK(observed_count[0] == 8 && observed_count[1] == 9, "wire observer sees each line bit once");
    int exact = 1;
    for (int i = 0; i < 8; i++)
        if (observed[0][i] != ((payload >> i) & 1) || observed[1][i] != observed[0][i]) exact = 0;
    CHECK(exact && rx_sink_len == 1 && rx_sink[0] == payload, "passive observer leaves payload byte-exact");
    ds_release(&tx); ds_release(&rx);
}


/* V.42 A.3.6 / 8.1.1.6.1 against the catalogued check values over
 * "123456789": CRC-16/ARC 0xBB3D, and CRC-16/X-25 (the LAPM FCS) 0x906E. */
static void test_mnp_fcs_check_values(void)
{
    static const uint8_t check[] = "123456789";

    CHECK(mnp_crc16(0, check, 9) == 0xBB3D,
          "MNP octet-oriented CRC is x^16+x^15+x^2+1 (A.3.6)");
    CHECK((uint16_t) ~mnp_fcs16(0xFFFF, check, 9) == 0x906E,
          "MNP bit-oriented FCS is the 8.1.1.6.1 FCS (A.4.4)");
}

/* Assemble start-stop octets from a bit source until n are collected. */
static int collect_async(int (*bit)(void *), void *ctx, uint8_t *out, int n, int max_bits)
{
    int got = 0, hunting = 1, bits = 0;
    uint8_t sh = 0;

    for (int i = 0; i < max_bits && got < n; i++) {
        int b = bit(ctx);

        if (hunting) {
            if (b == 0) { hunting = 0; bits = 0; sh = 0; }
        } else if (bits < 8) {
            sh |= (uint8_t) (b << bits++);
        } else {
            out[got++] = sh;
            hunting = 1;
        }
    }
    return got;
}

static int mnp_bit(void *ctx)
{
    return mnp_tx_bit((mnp_t *) ctx);
}

/* Table A.2: the initiating LR, octet-oriented (A.6.4), field by field. */
static void test_mnp_lr_encoding(void)
{
    static const uint8_t want[] = {
        0x16, 0x10, 0x02,                       /* SYN DLE STX (A.3.1) */
        23, 1, 2,                               /* LI, LR, constant parameter 1 */
        1, 6, 1, 0, 0, 0, 0, 255,               /* constant parameter 2 */
        2, 1, 3,                                /* framing mode 3 */
        3, 1, 8,                                /* k = 8 */
        4, 2, 64, 0,                            /* N401 = 64 */
        8, 1, 3,                                /* 256-octet LTs, fixed-field LT/LA */
        0x10, 0x03                              /* DLE ETX (A.3.5) */
    };
    uint8_t got[sizeof(want) + 2];
    uint16_t crc;
    mnp_t *m = mnp_init(true, 3, 9600, NULL, NULL, NULL, NULL);
    int n = collect_async(mnp_bit, m, got, (int) sizeof(got), 9600);

    crc = mnp_crc16(mnp_crc16(0, want + 3, (int) sizeof(want) - 5), want + sizeof(want) - 1, 1);
    CHECK(n == (int) sizeof(got) && memcmp(got, want, sizeof(want)) == 0
          && got[sizeof(want)] == (uint8_t) crc && got[sizeof(want) + 1] == (uint8_t) (crc >> 8),
          "MNP initiating LR matches Table A.2, octet-oriented with the A.3.6 FCS");
    mnp_free(m);
}

static void mnp_async_octet(mnp_t *m, uint8_t byte)
{
    mnp_rx_bit(m, 0);
    for (int i = 0; i < 8; i++) mnp_rx_bit(m, (byte >> i) & 1);
    mnp_rx_bit(m, 1);
}

static void test_mnp5_lr_selection(void)
{
    /* The CX93001's live offer is 09 01 05: MNP5 plus V.42bis/512.
       Select 01, not 05. Unknown algorithms alone must not enable MNP5. */
    uint8_t body[] = {26,1,2,1,6,1,0,0,0,0,255,2,1,3,3,1,8,4,2,64,0,8,1,3,9,1,5};
    for (int enabled = 0; enabled <= 1; enabled++) {
        for (int mask = 4; mask <= 5; mask++) {
            mnp_t *m = mnp_init(false, 3, 9600, NULL, NULL, NULL, NULL);
            CHECK(m && mnp_set_compression(m, enabled) == 0, "MNP5 offer configured before establishment");
            body[26] = (uint8_t)mask;
            uint8_t etx = 3;
            uint16_t crc = mnp_crc16(mnp_crc16(0, body, sizeof(body)), &etx, 1);
            uint8_t frame[sizeof(body)+7];
            frame[0]=0x16; frame[1]=0x10; frame[2]=2;
            memcpy(frame+3, body, sizeof(body));
            frame[30]=0x10; frame[31]=3; frame[32]=(uint8_t)crc; frame[33]=(uint8_t)(crc>>8);
            for (int i=0;i<20;i++) mnp_rx_bit(m,1);
            for (size_t i=0;i<sizeof(frame);i++) {
                mnp_async_octet(m,frame[i]);
                /* DLE doubling in body and FCS, not the delimiters. */
                if ((i>=3 && i<30) || i>=32)
                    if (frame[i]==0x10) mnp_async_octet(m,0x10);
            }
            mnp_stats_t st;
            mnp_get_stats(m,&st);
            bool agreed = enabled && mask == 5;
            CHECK(st.lr_rx == 1 && st.compression == (agreed ? 5 : 0),
                  "MNP5: LR capability-mask intersection, disabled and unknown-algorithm refusal");
            uint8_t response[34];
            int n=collect_async(mnp_bit,m,response,sizeof(response),9600);
            CHECK(n>=31 && (agreed ? response[3]==26 && response[27]==9 && response[28]==1 && response[29]==1
                                 : response[3]==23 && response[27]==0x10 && response[28]==3),
                  "MNP5: response selects only algorithm 01, or omits parameter 9");
            CHECK(mnp_set_compression(m,!enabled) == -1, "MNP5: cannot change offer during establishment");
            mnp_free(m);
        }
    }
}

static int restore_status[4];
static void restore_status_fn(void *user, int status)
{
    (void) user;
    if (status == MNP_STATUS_ESTABLISH_FAILED)
        restore_status[0]++;
}

/* Bits of transmit clock until the answerer gives up on its response LR, or
 * max_bits.  restore_at > 0 calls mnp_line_restored() at that bit, as the
 * engine does when a V.34 11.6 renegotiation completes. */
static long answerer_lr_give_up_bits(long restore_at, long max_bits)
{
    uint8_t body[] = {23,1,2,1,6,1,0,0,0,0,255,2,1,3,3,1,8,4,2,64,0,8,1,3};
    uint8_t etx = 3;
    uint16_t crc = mnp_crc16(mnp_crc16(0, body, sizeof(body)), &etx, 1);
    uint8_t frame[sizeof(body) + 7];
    mnp_t *m = mnp_init(false, 3, 9600, NULL, NULL, restore_status_fn, NULL);
    long t;

    restore_status[0] = 0;
    frame[0] = 0x16; frame[1] = 0x10; frame[2] = 2;
    memcpy(frame + 3, body, sizeof(body));
    frame[3 + sizeof(body)] = 0x10; frame[4 + sizeof(body)] = 3;
    frame[5 + sizeof(body)] = (uint8_t) crc; frame[6 + sizeof(body)] = (uint8_t) (crc >> 8);
    for (int i = 0; i < 20; i++) mnp_rx_bit(m, 1);
    for (size_t i = 0; i < sizeof(frame); i++) {
        mnp_async_octet(m, frame[i]);
        if ((i >= 3 && i < 3 + sizeof(body)) || i >= 5 + sizeof(body))
            if (frame[i] == 0x10) mnp_async_octet(m, 0x10);
    }
    for (t = 0; t < max_bits && !restore_status[0]; t++) {
        if (t == restore_at)
            mnp_line_restored(m);
        mnp_tx_bit(m);
    }
    mnp_free(m);
    return restore_status[0] ? t : -1;
}

static void test_mnp_establishment_survives_renegotiation(void)
{
    /* A live Broadcom V.34 call (2026-11-30): the caller sent its LR, then
       renegotiated (11.6) because its receiver was failing; our response LRs
       went into that, and A.7.1.3's resend budget ran out 1.5 s after the
       renegotiation ended -- no error control.  A restored line restarts the
       exchange. */
    long plain = answerer_lr_give_up_bits(-1, 200000);
    long restored = answerer_lr_give_up_bits(plain - 100, 400000);

    CHECK(plain > 0, "MNP answerer: no LA rejects the establishment (A.7.1.3)");
    CHECK(restored > plain + 9600,
          "MNP answerer: a line restored late in the LR exchange restarts it");
}

static void test_mnp5_data_path(void)
{
    static uint8_t payload[4096];
    for (size_t i=0;i<sizeof(payload);i++) payload[i]=(uint8_t)(i/7);
    for (int mode=2;mode<=3;mode++) {
        for (int offers=0;offers<4;offers++) {
            data_stack_t a,b;
            CHECK(ds_init_mnp(&a,true,9600,0,pull_byte,NULL,NULL,NULL,NULL,NULL)==0
                  && ds_init_mnp(&b,false,9600,0,NULL,NULL,push_byte,NULL,NULL,NULL)==0,
                  "MNP5 data path: initialize both link roles");
            load_tx(payload,0);
            ds_set_mnp_framing_mode(&a,mode); ds_set_mnp_framing_mode(&b,mode);
            CHECK(ds_set_mnp5(&a,(offers&1)!=0)==0 && ds_set_mnp5(&b,(offers&2)!=0)==0,
                  "MNP5 data path: independent offers configured");
            for (int i=0;i<9600*5 && !(ds_link_is_ready(&a)&&ds_link_is_ready(&b));i++) {
                ds_rx_put_bit(&b,ds_tx_get_bit(&a)); ds_rx_put_bit(&a,ds_tx_get_bit(&b));
            }
            int scheme; bool tx,rx;
            ds_compression_state(&a,&scheme,&tx,&rx);
            CHECK(ds_link_is_ready(&a)&&ds_link_is_ready(&b)
                  && scheme==(offers==3?3:0) && tx==(offers==3) && rx==(offers==3),
                  "MNP5 negotiated only with mutual consent (mode 2 and 3)");
            load_tx(payload,sizeof(payload));
            for (int i=0;i<9600*12 && rx_sink_len<(int)sizeof(payload);i++) {
                ds_rx_put_bit(&b,ds_tx_get_bit(&a)); ds_rx_put_bit(&a,ds_tx_get_bit(&b));
            }
            CHECK(rx_sink_len==sizeof(payload) && !memcmp(rx_sink,payload,sizeof(payload)),
                  "MNP5 and declined-compression MNP deliver byte-exact binary payloads");
            CHECK(ds_set_mnp5(&a,false)==-1, "MNP5 active dictionary cannot be disabled mid-call");
            ds_release(&a); ds_release(&b);
        }
    }
}

typedef struct {
    uint8_t ring[65536];
    int head, used, tx_pos, tx_len, delivered, bad, overruns;
} mnp5_flow_t;

static int mnp5_flow_pull(void *user)
{
    mnp5_flow_t *e=user;
    if (e->tx_pos==e->tx_len) return -1;
    return (e->tx_pos++/4096)&255;
}
static void mnp5_flow_push(void *user, uint8_t byte)
{
    mnp5_flow_t *e=user;
    if (e->used==sizeof(e->ring)) { e->overruns++; return; }
    e->ring[(e->head+e->used++)%sizeof(e->ring)]=byte;
}
static int mnp5_flow_room(void *user)
{
    mnp5_flow_t *e=user;
    return (int)sizeof(e->ring)-e->used;
}
typedef struct { uint8_t bits[2][4800]; int pos; } mnp5_delay_t;
static void mnp5_delayed_tick(data_stack_t *tx, data_stack_t *rx, mnp5_delay_t *delay)
{
    int a=ds_tx_get_bit(tx), b=ds_tx_get_bit(rx);
    ds_rx_put_bit(rx,delay->bits[0][delay->pos]);
    ds_rx_put_bit(tx,delay->bits[1][delay->pos]);
    delay->bits[0][delay->pos]=(uint8_t)a;
    delay->bits[1][delay->pos]=(uint8_t)b;
    delay->pos=(delay->pos+1)%4800;
}
static void test_mnp5_expansion_busy(void)
{
    static mnp5_flow_t a,b;
    data_stack_t tx,rx;
    mnp5_delay_t delay;
    memset(delay.bits,1,sizeof(delay.bits)); delay.pos=0;
    memset(&a,0,sizeof(a)); memset(&b,0,sizeof(b));
    CHECK(ds_init_mnp(&tx,true,9600,0,mnp5_flow_pull,&a,NULL,NULL,NULL,NULL)==0
          && ds_init_mnp(&rx,false,9600,0,NULL,NULL,mnp5_flow_push,&b,NULL,NULL)==0,
          "MNP5 expansion: initialize link");
    CHECK(ds_set_mnp5(&tx,true)==0 && ds_set_mnp5(&rx,true)==0,
          "MNP5 expansion: enable codecs");
    ds_set_rx_room(&rx,mnp5_flow_room,&b,32768,49152);
    for (int i=0;i<9600*5 && !(ds_link_is_ready(&tx)&&ds_link_is_ready(&rx));i++)
        mnp5_delayed_tick(&tx,&rx,&delay);
    a.tx_len=262144;
    /* A blocked PTY for 5 s, then drain 40 KB/s. With 500 ms EACH WAY the
       sender has multiple highly compressed, full-size LTs already in flight
       when the receiver advertises zero credit. */
    for (int i=0;i<9600*30 && b.delivered<a.tx_len;i++) {
        if (i>=9600*5 && i%24==0) {
            for (int n=0;n<100 && b.used;n++) {
                b.bad += b.ring[b.head] != ((b.delivered/4096)&255);
                b.head=(b.head+1)%sizeof(b.ring); b.used--; b.delivered++;
            }
        }
        mnp5_delayed_tick(&tx,&rx,&delay);
    }
    mnp_stats_t st;
    mnp_get_stats(tx.mnp,&st);
    if (b.delivered!=a.tx_len || b.bad || b.overruns)
        printf("MNP5 expansion: delivered %d/%d, bad %d, overruns %d\n",
               b.delivered,a.tx_len,b.bad,b.overruns);
    CHECK(b.delivered==a.tx_len && !b.bad && !b.overruns && rx.rx_busy_spells>0 && st.retransmitted>0
          && ds_link_is_ready(&tx) && ds_link_is_ready(&rx),
          "MNP5: 256 KB verified after stalled DTE, no overrun or dictionary drift on busy retries");
    ds_release(&tx); ds_release(&rx);
}

/* LR parameter 8 bit 1 (A.6.4.1.8) agreed: our LTs carry up to 256 octets.
 * Live against the RasFinder a 72-octet LT is delivered whole (docs/mnp.md);
 * its login field, not MNP, is what stops at 64 characters. */
typedef struct {
    uint8_t src[512];
    int len, pos;
    int delivered;
} n401_end_t;

static int n401_get(void *user, uint8_t *buf, int max)
{
    n401_end_t *e = user;
    int n = e->len - e->pos;

    if (n > max)
        n = max;
    memcpy(buf, e->src + e->pos, (size_t) n);
    e->pos += n;
    return n;
}

static void n401_put(void *user, const uint8_t *buf, int len)
{
    (void) buf;
    ((n401_end_t *) user)->delivered += len;
}

static void test_mnp_n401_facility(void)
{
    static n401_end_t a, b;
    mnp_t *ma = mnp_init(true, 3, 9600, n401_get, n401_put, NULL, &a);
    mnp_t *mb = mnp_init(false, 3, 9600, n401_get, n401_put, NULL, &b);
    mnp_stats_t st;
    int i;

    for (i = 0; i < 9600 * 5 && !(mnp_is_connected(ma) && mnp_is_connected(mb)); i++) {
        mnp_rx_bit(mb, mnp_tx_bit(ma));
        mnp_rx_bit(ma, mnp_tx_bit(mb));
    }
    a.len = 200;
    memset(a.src, 'a', 200);
    for (i = 0; i < 9600 * 3 && b.delivered < 200; i++) {
        mnp_rx_bit(mb, mnp_tx_bit(ma));
        mnp_rx_bit(ma, mnp_tx_bit(mb));
    }
    mnp_get_stats(ma, &st);
    CHECK(b.delivered == 200 && st.optimisation == 3 && st.n401 == 256 && st.lt_tx == 1,
          "MNP: 256-octet facility agreed, 200 octets go in one LT (A.6.4.1.8)");
    mnp_free(ma);
    mnp_free(mb);
}

/* V.42 7.9: detection fails, the alternative procedure fails (a plain V.14
 * answerer never answers LR), and only then the buffered fallback.  What the
 * peer sent meanwhile is still delivered (Appendix I.3 b)), and the caller's
 * own data flows once V.14 is up. */
static uint8_t alt_c2p[64], alt_p2c[64];
static int alt_c2p_pos, alt_p2c_pos;
static uint8_t alt_at_peer[8192], alt_at_caller[256];
static int alt_at_peer_len, alt_at_caller_len, alt_events[16];

static int alt_pull_caller(void *ctx)
{
    (void) ctx;
    return alt_c2p_pos < (int) sizeof(alt_c2p) ? alt_c2p[alt_c2p_pos++] : -1;
}
static int alt_pull_peer(void *ctx)
{
    (void) ctx;
    return alt_p2c_pos < (int) sizeof(alt_p2c) ? alt_p2c[alt_p2c_pos++] : -1;
}
static void alt_push_peer(void *ctx, uint8_t b)
{
    (void) ctx;
    if (alt_at_peer_len < (int) sizeof(alt_at_peer)) alt_at_peer[alt_at_peer_len++] = b;
}
static void alt_push_caller(void *ctx, uint8_t b)
{
    (void) ctx;
    if (alt_at_caller_len < (int) sizeof(alt_at_caller)) alt_at_caller[alt_at_caller_len++] = b;
}
static void alt_event(void *ctx, ds_link_event_t e)
{
    (void) ctx;
    if ((int) e < 16) alt_events[e]++;
}

/* V.42 7.2.1.3: the answerer's T400 is about the incoming bit stream.  Here
 * transmit runs ahead of receive (1214 bits, 506 ms, measured live with a
 * CX93001 caller): an ODP the far end starts 0.5 s into the data phase must
 * still be seen, and a caller that sends only marks still falls back after
 * 750 ms of them. */
static ds_link_event_t t400_events[16];
static int t400_event_count;

static void t400_event(void *ctx, ds_link_event_t e)
{
    (void) ctx;
    if (t400_event_count < 16)
        t400_events[t400_event_count++] = e;
}

static int t400_none(void *ctx) { (void) ctx; return -1; }
static void t400_sink(void *ctx, uint8_t b) { (void) ctx; (void) b; }

static bool t400_saw(ds_link_event_t e)
{
    for (int i = 0; i < t400_event_count; i++)
        if (t400_events[i] == e)
            return true;
    return false;
}

/* Bits the answerer receives: marks, then ODP from bit odp_at (or never). */
static int t400_rx_bit(long i, long odp_at)
{
    /* DC1 even parity, 9 marks, DC1 odd parity, 9 marks (V.42 7.2.1.2). */
    static const char odp[] = "0100010001" "111111111" "0100010011" "111111111";
    long k;

    if (odp_at < 0  ||  i < odp_at)
        return 1;
    k = (i - odp_at) % (long) (sizeof(odp) - 1);
    return odp[k] - '0';
}

static long t400_run(long odp_at, int rx_rate, int *fallback_at)
{
    static data_stack_t s;
    long detected_at = -1;

    t400_event_count = 0;
    *fallback_at = -1;
    ds_init_v42(&s, false, true, 2400, t400_none, NULL, t400_sink, NULL, t400_event, NULL);
    ds_set_fallback_buffered(&s, true);
    if (rx_rate) {
        ds_v42_set_t400_rx_rate(&s, rx_rate);
        ds_v42_restart_t400(&s, 0);
    }
    for (int i = 0; i < 1214; i++)
        ds_tx_get_bit(&s);
    for (long i = 0; i < 2400 * 3; i++) {
        ds_tx_get_bit(&s);
        ds_rx_put_bit(&s, t400_rx_bit(i, odp_at));
        if (detected_at < 0  &&  t400_saw(DS_LINK_DETECTED))
            detected_at = i;
        if (*fallback_at < 0  &&  t400_saw(DS_LINK_FALLBACK))
            *fallback_at = (int) i;
    }
    ds_release(&s);
    return detected_at;
}

/* At 300 bit/s (V.21, Bell 103) a millisecond is less than one bit: the end of
 * T400 must still come, 225 bits in. */
static void test_v42_answerer_t400_at_300(void)
{
    static data_stack_t s;
    int fallback_at = -1;

    t400_event_count = 0;
    ds_init_v42(&s, false, true, 300, t400_none, NULL, t400_sink, NULL, t400_event, NULL);
    ds_set_fallback_buffered(&s, true);
    for (int i = 0; i < 900 && fallback_at < 0; i++) {
        ds_tx_get_bit(&s);
        ds_rx_put_bit(&s, 1);
        if (t400_saw(DS_LINK_FALLBACK))
            fallback_at = i;
    }
    ds_release(&s);
    CHECK(fallback_at >= 220 && fallback_at <= 230,
          "V.42 answerer: T400 ends at 300 bit/s too (9.1.1)");
}

static void test_v42_answerer_t400_on_received_bits(void)
{
    int fallback_at;
    long detected = t400_run(1200, 0, &fallback_at);

    CHECK(detected > 1200 && fallback_at < 0,
          "V.42 answerer: ODP 0.5 s in is seen though transmit leads receive by 506 ms (7.2.1.3)");
    detected = t400_run(-1, 0, &fallback_at);
    CHECK(detected < 0 && fallback_at >= 1790 && fallback_at <= 1810,
          "V.42 answerer: no ODP falls back after T400 = 750 ms of received bits (9.1.1)");
    detected = t400_run(-1, 4800, &fallback_at);
    CHECK(detected < 0 && fallback_at >= 3590 && fallback_at <= 3610,
          "V.42 answerer: T400 is 750 ms at the receive rate where that is the faster (9.1.1)");
}

static void test_mnp_alternative_then_v14_fallback(void)
{
    data_stack_t caller, peer;

    for (int i = 0; i < 64; i++) {
        alt_c2p[i] = (uint8_t) ('A' + i % 26);
        alt_p2c[i] = (uint8_t) ('a' + i % 26);
    }
    alt_c2p_pos = alt_p2c_pos = alt_at_peer_len = alt_at_caller_len = 0;
    memset(alt_events, 0, sizeof(alt_events));
    ds_init(&peer, DS_FRAMING_V14, alt_pull_peer, NULL, alt_push_peer, NULL);
    ds_set_v14_rates(&peer, 9600, 9600);
    if (ds_init_v42(&caller, true, true, 9600, alt_pull_caller, NULL, alt_push_caller, NULL,
                    alt_event, NULL) != 0) {
        CHECK(0, "MNP alternative then V.14 fallback");
        return;
    }
    ds_set_fallback_buffered(&caller, true);
    ds_set_alternative(&caller, true);
    for (int tick = 0; tick < 9600 * 10; tick++) {
        ds_rx_put_bit(&peer, ds_tx_get_bit(&caller));
        ds_rx_put_bit(&caller, ds_tx_get_bit(&peer));
    }
    CHECK(alt_events[DS_LINK_ALTERNATIVE] == 1 && alt_events[DS_LINK_FALLBACK] == 1
          && alt_events[DS_LINK_UNSUPPORTED] == 0 && caller.framing == DS_FRAMING_V14,
          "V.42 caller tries MNP after detection fails, then falls back to V.14 (7.9)");
    CHECK(alt_at_caller_len == 64 && memcmp(alt_at_caller, alt_p2c, 64) == 0,
          "peer data sent during V.42 detection and the MNP attempt reaches the caller's DTE");
    CHECK(alt_at_peer_len >= 64
          && memcmp(alt_at_peer + alt_at_peer_len - 64, alt_c2p, 64) == 0,
          "caller data flows to a V.14 peer after the fallback");
    ds_release(&caller);
}

int main(void)
{
    test_wire_observer();
    test_v14_roundtrip();
    test_v14_idle_is_mark();
    test_v14_deleted_stop_bits();
    test_v14_rate_adaptation();
    test_v14_invalid_line_value_resets_receiver();
    test_reset_clears_partial_character_and_rate_phase();
    test_raw_roundtrip();
    test_packed_byte_helpers();
    test_v14_v90_style_reservoir();
    for (int comp=3; comp<=44; comp+=41)
        for (int reverse=0; reverse<2; reverse++)
            for (int full=0; full<2; full++)
                for (int pending=0; pending<2; pending++)
                    test_live_xid_dictionary(comp,3,reverse,full,pending);
    for (int p0=1; p0<=2; p0++)
        for (int reverse=0; reverse<2; reverse++)
            for (int full=0;full<2;full++)
                test_live_xid_dictionary(3,p0,reverse,full,false);
    for (int comp=3;comp<=44;comp+=41)
        for (int reverse=0;reverse<2;reverse++)
            test_live_xid_dictionary(comp,3,reverse,2,false);
    for (int comp=3;comp<=44;comp+=41)
        for (int reverse=0;reverse<2;reverse++)
            test_live_xid_dictionary(comp,3,reverse,3,false);
    for (int reverse=0;reverse<2;reverse++)
        test_live_xid_dictionary(0,0,reverse,2,false);
    test_orderly_drain(0);
    test_orderly_drain(3);
    test_orderly_drain(44);
    test_lapm_data_stack_case(true, 3, 3, false, false, 512,
          "data stack LAPM detection negotiates and transfers byte-exact payloads");
    test_lapm_data_stack_case(false, 3, 3, false, false, 512,
          "data stack LAPM bypass negotiates and transfers byte-exact payloads");
    test_lapm_data_stack_case(false, 3, 3, true, true, 512,
          "compressed LAPM retries preserve dictionaries and exact payloads");
    test_lapm_data_stack_case(false, 1, 3, true, false, 512,
          "V.42bis initiator-only compression transfers both directions");
    test_lapm_data_stack_case(false, 2, 3, true, false, 512,
          "V.42bis responder-only compression transfers both directions");
    test_lapm_data_stack_case(false, 3, 0, true, false, 512,
          "V.42bis refusal falls back to plain LAPM in both directions");
    test_lapm_data_stack_case(false, 3, 3, true, false, 65535,
          "V.42bis full two-octet P1 negotiation and transfer");
    test_detection_fallback_forwards_early_data();
    test_mnp_fcs_check_values();
    test_mnp_lr_encoding();
    test_mnp5_lr_selection();
    test_mnp5_data_path();
    test_mnp5_expansion_busy();
    test_mnp_n401_facility();
    test_mnp_establishment_survives_renegotiation();
    test_v42_answerer_t400_on_received_bits();
    test_v42_answerer_t400_at_300();
    test_mnp_alternative_then_v14_fallback();
    test_compression_error();
    test_v44_stack(3,3,true,false,false,"V.44 detection and duplex compressed transfer");
    test_v44_stack(3,3,false,true,false,"V.44 retransmission preserves dictionary synchronization");
    test_v44_stack(1,3,false,false,false,"V.44 caller-only compression");
    test_v44_stack(2,3,false,false,false,"V.44 answerer-only compression");
    test_v44_stack(3,0,false,false,false,"V.44 direction refusal uses plain LAPM");
    test_v44_stack(3,3,false,false,true,"V.44 unsupported peer falls back to plain LAPM");
    test_v14_bursty_random();
    test_v42bis_fills_frames_on_long_round_trip();

    if (failures) {
        printf("data_stack_test: %d FAILURES\n", failures);
        return 1;
    }
    printf("data_stack_test: OK\n");
    return 0;
}
