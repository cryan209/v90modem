/* On-hook USB transmit-path probe: loopprobe <fixed|fb> <seconds> [rx.s16]
 *
 * Si3056 5.30 digital loopback (register 10 bit 0) returns each sample the DAA
 * would have played.  A known non-repeating pattern goes out at 9600 Hz with
 * the bench's own packet pacing, either the fixed 9/10 pattern or sized from
 * the IN packets (implicit feedback, USB Audio 1.0 3.7.2.2).  Every returned
 * sample is then located in the pattern, so a dropped, repeated or replaced
 * sample shows as an event with its time and lag change.  Needs no phone line
 * and never goes off hook.  The analogue side is not exercised.
 *
 * LP_POLL=1 reads five line registers every second, as a call does.
 * LP_STALL_MS=n stops USB servicing for n ms, LP_STALL_COUNT times (default
 * once) from LP_STALL_AT seconds (default 5), one second apart: a late host.
 *
 * Exit: 0 clean, 1 events found, 2 set-up failed, 4 USB input silent. */
#include <unistd.h>
#include <fcntl.h>
#include <stdint.h>
#include <math.h>
#include <time.h>
#include <signal.h>
#include <sys/time.h>
#define main apple_original_main
#include "apple_usb_modem_probe.c"
#undef main
#define N 8
#define SLOTS 4
#define RATE 9600u
typedef struct {struct libusb_transfer *t; unsigned char buf[24*N]; int rx,live;} slot;
static slot slots[2*SLOTS];
static int active, dying, fail, fb_on;
static volatile sig_atomic_t interrupted;
static unsigned char fb_ring[1024]; static unsigned fb_w, fb_r, rfpos;
static unsigned long fb_used, fb_fallback;
static int16_t *pat, *rx; static unsigned cap, npat, nrx, pkts, pkt_bad;
static unsigned rxlen[13]; static unsigned gap_at[64], gaps;
static void sig(int n){(void)n;interrupted=1;}
static double seconds(void){struct timespec a;clock_gettime(CLOCK_MONOTONIC,&a);return a.tv_sec+1e-9*a.tv_nsec;}
static void fill(slot *s)
{
    unsigned bytes = 0;
    for (int k = 0; k < N; k++) {
        unsigned count;
        if (fb_on && fb_r != fb_w) { count = fb_ring[fb_r++%sizeof fb_ring]; fb_used++; }
        else { count = (rfpos+RATE)/1000; rfpos = (rfpos+RATE)%1000; fb_fallback++; }
        s->t->iso_packet_desc[k].length = 2*count;
        for (unsigned j = 0; j < count; j++) {
            uint16_t v = npat < cap ? (uint16_t)pat[npat++] : 0;
            s->buf[bytes++] = v&255; s->buf[bytes++] = v>>8;
        }
    }
    s->t->length = bytes;
}
static void LIBUSB_CALL cb(struct libusb_transfer *t)
{
    slot *s = t->user_data; s->live = 0; active--;
    if (dying) return;
    if (t->status != LIBUSB_TRANSFER_COMPLETED) { fprintf(stderr,"USB transfer status %d\n",t->status); fail = 1; return; }
    for (int k = 0; k < N; k++) {
        struct libusb_iso_packet_descriptor z = t->iso_packet_desc[k];
        if (z.status != LIBUSB_TRANSFER_COMPLETED) { pkt_bad++; continue; }
        if (!s->rx) continue;
        unsigned n = z.actual_length/2;
        if (n > 12) n = 12;
        if (nrx || n) {
            pkts++; rxlen[n]++;
            if (!n && gaps < 64) gap_at[gaps] = nrx;
            if (!n) gaps++;
        }
        if (fb_on && fb_w-fb_r < sizeof fb_ring) fb_ring[fb_w++%sizeof fb_ring] = (unsigned char)n;
        for (unsigned j = 0; j < n && nrx < cap; j++)
            rx[nrx++] = (int16_t)(s->buf[24*k+2*j] | s->buf[24*k+2*j+1]<<8);
    }
    if (s->rx) libusb_set_iso_packet_lengths(t,24); else fill(s);
    if (libusb_submit_transfer(t) < 0) { fail = 1; return; }
    s->live = 1; active++;
}
/* Locate rx in the pattern.  A run of 8 equal 14-bit samples fixes the lag. */
static int match(unsigned i, long p){if(p<(long)RATE||p+8>(long)cap||i+8>nrx)return 0;for(int j=0;j<8;j++)if(rx[i+j]!=pat[p+j])return 0;return 1;}
static int analyze(void)
{
    /* The first samples back are what the device's ring held from the session
       before; the pattern itself starts at 1 s. */
    unsigned i = RATE*9/10; long p = -1; int events = 0; unsigned long lost = 0, good = 0;
    for (; i+8 < nrx && p < 0; i++) {
        if (!rx[i]) continue;
        for (long c = RATE; c < (long)RATE*3; c++) if (match(i,c)) { p = c; break; }
        if (p >= 0) break;
    }
    if (p < 0) { printf("RESULT no pattern returned (%u samples)\n",nrx); return 2; }
    printf("first lag %ld samples (%.1f ms) at %.3f s\n",(long)i-p,((long)i-p)*1000.0/RATE,i/(double)RATE);
    while (i+8 < nrx) {
        if (rx[i] == pat[p]) { i++; p++; good++; continue; }
        unsigned at = i; long lag = (long)i-p, found = -1;
        for (unsigned w = 0; w < 4800 && found < 0 && i+8 < nrx; w++, i++)
            for (long d = 0; d <= 1200 && found < 0; d++) {
                if (match(i,(long)i-lag+d)) found = (long)i-lag+d;
                else if (match(i,(long)i-lag-d)) found = (long)i-lag-d;
            }
        if (found < 0) { printf("event %.4f s: pattern lost for good\n",at/(double)RATE); events++; break; }
        i--;                                   /* the loop stepped past the match */
        long now = (long)i-found; lost += i-at;
        if (events < 40) printf("event %.4f s: %u wrong samples, lag %+ld (now %ld)\n",at/(double)RATE,i-at,now-lag,now);
        events++; p = found;
    }
    printf("RESULT events=%d wrong=%lu good=%lu seconds=%.1f\n",events,lost,good,nrx/(double)RATE);
    return events ? 1 : 0;
}
int main(int argc,char **argv)
{
    if (argc < 3 || (strcmp(argv[1],"fixed") && strcmp(argv[1],"fb"))) { fprintf(stderr,"loopprobe <fixed|fb> <seconds> [rx.s16]\n"); return 2; }
    double run = atof(argv[2]); int result = 2, hook = -1, saved[4], changed = 0, ready = 0;
    static const unsigned char regs[4] = {1,2,6,10}, hz[3] = {RATE&255,RATE>>8,0};
    if (run < 2 || run > 600) return 2;
    fb_on = !strcmp(argv[1],"fb");
    signal(SIGINT,sig); signal(SIGTERM,sig);
    cap = (unsigned)((run+2)*RATE); pat = calloc(cap,2); rx = calloc(cap,2);
    if (!pat || !rx) return 2;
    uint32_t st = 0x6d56a108u^((uint32_t)time(NULL)*2654435761u);
    if (!st) st = 1;
    for (unsigned i = 0; i < cap; i++) { st ^= st<<13; st ^= st>>17; st ^= st<<5; pat[i] = i < RATE ? 0 : (int16_t)((st&16383)-8192); }
    if (libusb_init(NULL) < 0) return 2;
    h = libusb_open_device_with_vid_pid(NULL,VID,PID);
    if (!h) { fprintf(stderr,"modem not found\n"); return 2; }
    if (claim_command_path() < 0) goto done;
    hook = reg_read(5);
    if (hook < 0 || (hook&1)) { fprintf(stderr,"modem not idle on hook (%d)\n",hook); hook = -1; goto done; }
    for (int i = 0; i < 4; i++) if ((saved[i] = reg_read(regs[i])) < 0) goto done;
    for (int i = 0; i < 4; i++) {
        int v = i == 0 ? saved[i]&~2 : i == 1 ? saved[i]|2 : i == 2 ? saved[i]&~16 : saved[i]|1;
        changed = i+1;
        if (reg_write(regs[i],(unsigned char)v) < 0 || reg_read(regs[i]) != v) { fprintf(stderr,"register %d did not latch\n",regs[i]); goto done; }
    }
    if (reg_write(5,(unsigned char)(hook|8)) < 0) goto done;   /* bit 3: on-hook receive path; bit 0 (off hook) is never set */
    if (libusb_claim_interface(h,3) < 0 || libusb_claim_interface(h,4) < 0 ||
        libusb_set_interface_alt_setting(h,3,1) < 0 || libusb_set_interface_alt_setting(h,4,1) < 0) goto done;
    if (libusb_control_transfer(h,0x22,1,0x100,0x82,(unsigned char *)hz,3,600) != 3 ||
        libusb_control_transfer(h,0x22,1,0x100,0x03,(unsigned char *)hz,3,600) != 3) goto done;
    for (int i = 0; i < 2*SLOTS; i++) {
        slot *s = &slots[i]; s->rx = i < SLOTS;
        if (!(s->t = libusb_alloc_transfer(N))) goto done;
        libusb_fill_iso_transfer(s->t,h,s->rx?0x82:0x03,s->buf,24*N,N,cb,s,500);
        if (s->rx) libusb_set_iso_packet_lengths(s->t,24); else fill(s);
        if (libusb_submit_transfer(s->t) < 0) goto done;
        s->live = 1; active++;
    }
    double t0 = seconds();
    const char *e; int poll_regs = (e = getenv("LP_POLL")) && atoi(e) > 0;
    int stall = (e = getenv("LP_STALL_MS")) ? atoi(e) : 0, left = (e = getenv("LP_STALL_COUNT")) ? atoi(e) : 1;
    double stall_at = t0+((e = getenv("LP_STALL_AT")) ? atof(e) : 5), poll_at = t0+1;
    while (!interrupted && !fail && seconds()-t0 < run) {
        double now = seconds();
        if (poll_regs && now >= poll_at) { poll_at += 1; reg_read(5); reg_read(12); reg_read(29); reg_read(11); reg_read(19); }
        if (stall > 0 && left > 0 && now >= stall_at) { printf("stall %d ms at rx %.3f s\n",stall,nrx/(double)RATE); usleep(stall*1000); left--; stall_at += 1; }
        struct timeval tv = {0,30000}; libusb_handle_events_timeout(NULL,&tv);
        if (!nrx && seconds()-t0 > 1.4) { fprintf(stderr,"USB input silent\n"); result = 4; goto done; }
    }
    ready = !interrupted && !fail;
done:
    dying = 1;
    for (int i = 0; i < 2*SLOTS; i++) if (slots[i].live) libusb_cancel_transfer(slots[i].t);
    while (active) { struct timeval t = {0,30000}; libusb_handle_events_timeout(NULL,&t); }
    int restored = 1;
    for (int i = changed-1; i >= 0; i--) if (reg_write(regs[i],(unsigned char)saved[i]) < 0 || reg_read(regs[i]) != saved[i]) restored = 0;
    if (hook >= 0 && (reg_write(5,(unsigned char)hook) < 0 || reg_read(5) != hook)) restored = 0;
    if (ready) {
        printf("arm=%s tx=%u rx=%u packets=%u rate_ppm=%+.0f bad=%u empty_in=%u sized=%lu pattern=%lu lengths",argv[1],npat,nrx,pkts,(nrx/(pkts*9.6)-1)*1e6,pkt_bad,gaps,fb_used,fb_fallback);
        for (int i = 0; i < 13; i++) if (rxlen[i]) printf(" %d=%u",i,rxlen[i]);
        printf("\n");
        for (unsigned i = 0; i < gaps && i < 8; i++) printf("empty IN at %.4f s\n",gap_at[i]/(double)RATE);
        result = analyze();
        FILE *f = argc > 3 ? fopen(argv[3],"wb") : NULL;
        if (f) { fwrite(rx,2,nrx,f); fclose(f); }
    }
    printf("registers restored: %s\n",restored?"yes":"NO");
    libusb_set_interface_alt_setting(h,4,0); libusb_set_interface_alt_setting(h,3,0);
    libusb_close(h); libusb_exit(NULL);
    return restored ? result : 2;
}
