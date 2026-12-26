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
#include "modem_engine.h"
#include "data_interface.h"
#include "apple_rs.h"
#include "near_echo.h"
static struct resamp r8,r16,rtx;
static unsigned rate=9600;
static void init_rates(void){
 if(getenv("APPLE_BENCH_9000"))rate=9000;
 if(rate==9000){rs_init(&r8,8,9);rs_init(&r16,16,9);rs_init(&rtx,9,8);}
 else{rs_init(&r8,5,6);rs_init(&r16,5,3);rs_init(&rtx,6,5);}
}
static int16_t r8buf[80]; static unsigned r8n;
static double dc_prev,dc_out;
static int tone_consecutive; static int dial_ready;
static unsigned rfpos;
#define N 8
#define SLOTS 4
#define Q 4096
static const char *number;  /* APPLE_BENCH_NUMBER: the digital modem to dial */
static int16_t q[Q];
static unsigned qr,qw,ns,nb,txsamples,skip,empty,nerr,rx_total,rx_pkts;
static unsigned rxlen[13];
static int start,mode,dying,fail,active,claimed3,claimed4,changed;
static volatile sig_atomic_t interrupted;
static FILE *audio;
static FILE *tx_tap;
static near_echo_t *ec; static int ec_dry; /* APPLE_BENCH_EC_DRY: run the canceller, subtract nothing */
static double fit_phase, fit_re, fit_im, fit_e;
static double sw,st,stt,sp,stp,spp,prev;
static double phase_delta[100];static int last_tone_block;
static int clock_on, fit_fill, fit_block, fit_hits, fit_miss,fit_done;
static void bench_apply_ppm(double ppm) {
 double a=1+ppm*1e-6;
 rs_set_factor(&r8,a); rs_set_factor(&r16,a); rs_set_factor(&rtx,1/a);
}
/* Loop timing in data mode (V.34 5.2).  The ANS fit above is one 2 s reading;
   what it leaves over, and any drift, walks the sampling instant off the frozen
   equaliser.  Second-order loop on the engine's decision-directed lateness,
   0.1 s readings: about 0.35 rad/s, damping 1; the offset it learns survives a
   renegotiation.  APPLE_BENCH_LOOP_TIMING=0 only reports. */
static double clk_base, lt_freq; static int lt_mode=-1; static unsigned long lt_n; static double lt_abs, lt_ok;
/* Downstream lost: a receiver that has held 95% trusted decisions for 0.5 s and
   then reads under 85% for 2 s asks for a retrain (V.90 9.5.2.1), at most 3
   times.  One lost USB packet is ten samples, which the frozen equaliser never
   recovers from.  APPLE_BENCH_RETRAIN_ON_LOSS=0 only reports. */
static void loss_watch(double ok){
 static int up,down,armed,n;
 if(ok>=0.95){down=0;if(up<5&&++up==5)armed=1;}
 else{up=0;if(ok<0.85)down++;else down=0;}
 if(!armed||down<20)return;
 armed=0;down=0;
 const char *e=getenv("APPLE_BENCH_RETRAIN_ON_LOSS");
 const int act=(!e||atoi(e)>0)&&n<3;
 fprintf(stderr,"[LOSS] downstream lost at %.3f s (trusted %.2f for 2 s): %s\n",rx_total/(double)rate,ok,act?"asking for a retrain":"reported only");
 if(act){n++;if(!me_v90a_request_retrain("downstream lost"))fprintf(stderr,"[LOSS] retrain refused\n");}
}
static void loop_timing(void) {
 double late,ok;
 if(lt_mode<0){const char *e=getenv("APPLE_BENCH_LOOP_TIMING");lt_mode=e?atoi(e):1;}
 if(!me_v90a_rx_timing(800,&late,&ok))return;
 lt_abs+=fabs(late);lt_ok+=ok;loss_watch(ok);
 if(lt_mode>0&&ok>0.5&&fabs(late)<0.5){
  lt_freq-=late*0.77;
  if(lt_freq>30)lt_freq=30;if(lt_freq< -30)lt_freq=-30;
  bench_apply_ppm(clk_base+lt_freq-late*44.0);
 }
 if(++lt_n%50==0){fprintf(stderr,"[LOOP] %.0f s of data: late %+.4f (mean |late| %.4f) T/2, trusted %.3f, clock %+.3f ppm from the ANS fit\n",lt_n*0.1,late,lt_abs/50,lt_ok/50,lt_freq);lt_abs=lt_ok=0;}
}
static void bench_clock_feed(int16_t x) {
 if(!clock_on||!mode||fit_done)return;
 fit_re+=x*cos(fit_phase);fit_im-=x*sin(fit_phase);fit_e+=(double)x*x;
 fit_phase+=2*M_PI*2100/rate;if(fit_phase>=2*M_PI)fit_phase-=2*M_PI;
 if(++fit_fill<(int)rate/50)return;
 double a=fit_re,b=fit_im,w=a*a+b*b;
 if(w>0.15*(rate/50)*fit_e && fit_e>(rate/50)*2500.0) {
  double p=atan2(2*a*b,a*a-b*b),t=(fit_block+0.5)*0.02;
  if(fit_hits){
   while(p-prev>M_PI)p-=2*M_PI;while(p-prev< -M_PI)p+=2*M_PI;
   phase_delta[fit_hits]=(p-prev)/(fit_block-last_tone_block);
  }
  last_tone_block=fit_block;
  prev=p;w=sqrt(w);sw+=w;st+=w*t;stt+=w*t*t;sp+=w*p;stp+=w*t*p;spp+=w*p*p;
  fit_hits++;fit_miss=0;
 } else if(fit_hits)fit_miss++;
 fit_re=fit_im=fit_e=0;fit_fill=0;fit_block++;
 if(fit_hits>=100||fit_miss>=5||fit_block>=250) {
  fit_done=1;
  if(fit_hits<35){fprintf(stderr,"Clock fit skipped: %d good tone blocks\n",fit_hits);return;}
  double slope=(sw*stp-st*sp)/(sw*stt-st*st), i=(sp-slope*st)/sw;
  double residual=sqrt(fmax(0,(spp-2*i*sp-2*slope*stp+i*i*sw+2*i*slope*st+slope*slope*stt)/sw));
  double ppm=(2100.0/(2100.0+slope/(4*M_PI))-1)*1e6;
  fprintf(stderr,"Clock fit: %.2f ppm, %d blocks, %.4f rad residual\n",ppm,fit_hits,residual);
  if(fabs(ppm)<=1000&&residual<0.15)bench_apply_ppm(clk_base=ppm);
  else if(rate==9000){
   double step[100]; int n=0;
   for(int i=1;i<fit_hits;i++)if(fabs(phase_delta[i])<0.15)step[n++]=phase_delta[i];
   for(int i=1;i<n;i++){double x=step[i];int k=i;while(k&&step[k-1]>x){step[k]=step[k-1];k--;}step[k]=x;}
   if(n>35 && n>=0.90*(fit_hits-1)&&step[(n*9)/10]-step[n/10]<0.04){
    double robust=(2100.0/(2100.0+step[n/2]/(0.02*4*M_PI))-1)*1e6;
    fprintf(stderr,"Clock fit (robust 9k): %.2f ppm, %d/%d consistent steps\n",robust,n,fit_hits-1);
    bench_apply_ppm(clk_base=robust);
   }
  }
 }
}

#include <errno.h>
#include "hwloop.h"
typedef struct {struct libusb_transfer *t; unsigned char buf[24*N]; int rx,live;} slot;
static slot slots[2*SLOTS];
static double seconds(void){struct timespec a;clock_gettime(CLOCK_MONOTONIC,&a);return a.tv_sec+1e-9*a.tv_nsec;}
static void sig(int n){(void)n;interrupted=1;}
static apple_modem_line_t health(void){
 apple_modem_line_t a;
 a.hook=reg_read(5);a.status=reg_read(12);a.sense=reg_read(29);a.revision=reg_read(11);a.auxiliary=reg_read(19);return a;
}
static void queue(int16_t v){if(qw-qr==Q){qr++;skip++;}q[qw++%Q]=v;}
static unsigned dial_slow;
static double probe_seg, probe_hz=1000; static unsigned long probe_pk; static int probe_phase; static double probe_ph;
static int16_t next(void){
 if(!dial_ready) return 0;
 if(probe_seg>0){int16_t v=(int16_t)(3000*sin(probe_ph));probe_ph+=2*M_PI*probe_hz/9600;if(probe_ph>2*M_PI)probe_ph-=2*M_PI;return v;}
 const unsigned pos=(unsigned)((uint64_t)txsamples++*9600/rate);
 const unsigned wait=dial_slow?11520:7680, stride=dial_slow?2880:1824;
 const unsigned tone=dial_slow?1440:960;
 if(pos<wait)return 0;
 unsigned off=pos-wait,d=off/stride,k=off%stride;
 if(d<strlen(number)){
  if(k>=tone)return 0;
  const char *keys="123A456B789C*0#D",*p=strchr(keys,number[d]);
  int j=(int)(p-keys);
  const double lo[]={697,770,852,941},hi[]={1209,1336,1477,1633};
  double env=k<32?k/32.0:k>tone-33?(tone-1-k)/32.0:1;
  return (int16_t)(5500*env*(sin(2*M_PI*lo[j/4]*k/9600)+sin(2*M_PI*hi[j%4]*k/9600)));
 }
 if(off<strlen(number)*stride+tone)return 0;
 start=1;
 if(!mode) return 0;
 static int ready=0;
 if(!ready){if(qw-qr<240)return 0;ready=1;}
 if(qr==qw){empty++;return 0;}
 return q[qr++%Q];
}
/* Implicit feedback (bench A/B, 2026-12-10).  The OUT endpoint 0x03 is
   asynchronous and names IN 0x82 as its implicit feedback (USB Audio 1.0
   3.7.2.2 / the endpoint's bmAttributes): the host should send, in each OUT
   packet, as many samples as the device delivered in an IN packet, so the
   DAC is fed at the codec's own rate.  The fixed 9/10 pattern below sends
   exactly 9.6 per ms while IN runs +115 to +215 ppm faster.
   APPLE_BENCH_IMPLICIT_FB=1 (the default since 2026-12-26; 0 = the fixed
   pattern) sizes each OUT packet from the oldest IN packet
   not yet used; with none queued it falls back to the pattern. */
static int fb_on; static unsigned char fb_ring[1024]; static unsigned fb_w, fb_r; static unsigned long fb_used, fb_fallback, fb_dropped;
static void fb_push(int count){if(!fb_on)return;if(fb_w-fb_r==sizeof fb_ring){fb_r++;fb_dropped++;}fb_ring[fb_w++%sizeof fb_ring]=(unsigned char)count;}
/* Ring check (2026-12-26).  About 1 audio session in 30 opens with the device's
   80-sample OUT ring already at its wrap: it then plays samples from 80 earlier
   for as long as the stream runs, however it is paced.  Before going off hook,
   send 0.4 s of a known pattern through Si3056 5.30 digital loopback (register
   10 bit 0) and refuse the session if a sample is wrong or the round trip is
   the bad one (136 samples; good sessions read 83-122).  The echo canceller,
   the taps and the engine see silence meanwhile.  APPLE_BENCH_RING_CHECK=0
   skips it. */
#define RCN 3840
static int rc_on; static unsigned rc_tx, rc_rx; static int16_t rc_pat[RCN], rc_in[RCN+960];
static int ring_check(void){
 const char *e=getenv("APPLE_BENCH_RING_CHECK"); if(e&&atoi(e)==0)return 0;
 const int r10=reg_read(10); if(r10<0)return 0;
 uint32_t x=0x6d56a108u^((uint32_t)time(NULL)*2654435761u); if(!x)x=1;
 for(int i=0;i<RCN;i++){x^=x<<13;x^=x>>17;x^=x<<5;rc_pat[i]=(int16_t)((x&16383)-8192);}
 /* The stream settles in its first 0.1-0.2 s (an empty IN packet and its
    catch-up packets), which is not the fault looked for. */
 {const double until=seconds()+0.5;while(!interrupted&&!fail&&seconds()<until){struct timeval tv={0,5000};libusb_handle_events_timeout(NULL,&tv);}}
 int lag=-1,wrong=0,ok=reg_write(10,(unsigned char)(r10|1))==0&&reg_read(10)==(r10|1);
 if(ok){
  rc_tx=rc_rx=0;rc_on=1;
  const double until=seconds()+1.0;
  while(!interrupted&&!fail&&rc_rx<RCN+960&&seconds()<until){struct timeval tv={0,5000};libusb_handle_events_timeout(NULL,&tv);}
  for(int l=0;l<900&&lag<0;l++){int m=0;for(int k=1000;k<1200;k++)m+=rc_in[k+l]==rc_pat[k];if(m>100)lag=l;}
  if(lag>=0)for(int k=0;k<RCN;k++)wrong+=rc_in[k+lag]!=rc_pat[k];
  rc_on=2;
 }
 if(reg_write(10,(unsigned char)r10)<0||reg_read(10)!=r10){fprintf(stderr,"[RING] register 10 not restored\n");fail=1;return 1;}
 {const double until=seconds()+0.08;while(!interrupted&&!fail&&seconds()<until){struct timeval tv={0,5000};libusb_handle_events_timeout(NULL,&tv);}}
 rc_on=0;
 if(!ok||rc_rx<RCN+960||lag<0){fprintf(stderr,"[RING] check gave no reading (latched %d, %u samples); carrying on\n",ok,rc_rx);return 0;}
 lag-=SLOTS*N*(int)rate/1000;   /* our own OUT queue */
 const int bad=wrong>0||lag>=128;
 fprintf(stderr,"[RING] transmit check: %d of %d samples wrong, round trip %d: %s\n",wrong,RCN,lag,bad?"BAD":"good");
 return bad;
}
static void fill(slot *s){
 unsigned bytes=0;
 for(int k=0;k<N;k++){
  if(probe_seg>0&&dial_ready){int want=(int)(probe_pk++/(unsigned long)(probe_seg*1000))%5;
   while(probe_phase!=want){rfpos=(rfpos+200)%1000;probe_phase=(probe_phase+1)%5;}}
  unsigned count;
  if(fb_on&&fb_r!=fb_w){count=fb_ring[fb_r++%sizeof fb_ring];fb_used++;}
  else{count=(rfpos+rate)/1000; rfpos=(rfpos+rate)%1000; if(fb_on)fb_fallback++;}
  s->t->iso_packet_desc[k].length=2*count;
  int16_t samples[12];
  for(unsigned j=0;j<count;j++){samples[j]=next();if(hw_mode==1&&dial_ready)samples[j]=hw_xchg(samples[j]);uint16_t v=(uint16_t)samples[j];if(rc_on==1&&rc_tx<RCN)v=(uint16_t)rc_pat[rc_tx++];s->buf[bytes++]=v&255;s->buf[bytes++]=v>>8;}
  if(ec)near_echo_tx(ec,samples,count);
  if(tx_tap)fwrite(samples,2,count,tx_tap);
 }
 s->t->length=bytes;
}
/* Duplex guard (bench): on some calls the Apple transmit path throws 3-5 ms
   broadband bursts (reaching 4.4 kHz, past the HT802 DAC) once both directions
   are loud.  Measure the 4.0-4.6 kHz band against the 1.4-2.2 kHz band over the
   2.0-3.0 s after ANS (our CM against the peer JM); APPLE_BENCH_DUPLEX_GUARD=<dB>
   drops our TX by APPLE_BENCH_DUPLEX_DB (default 3) when the ratio exceeds it. */
static void dg_check(void); static void trn_feed(double h); static void ri_feed(double x);
static double tx_gain=1.0, dg_e1, dg_e2; static int dg_done, dg_hangup;
static double dg_z[5][2];
static double dg_bq(int i,const double *c,double x){double y=c[0]*x+dg_z[i][0];dg_z[i][0]=c[1]*x-c[4]*y+dg_z[i][1];dg_z[i][1]=c[2]*x-c[5]*y;return y;}
static const double dg_hf1[6]={0.000964088478806,-0.00106738295971,0.000964088478806,1,1.62563911947,0.68384679831},dg_hf2[6]={1,0.65217382628,1,1,1.59360214454,0.795738207966},dg_hf3[6]={1,1.0870155289,1,1,1.60065550148,0.932512669349};
static const double dg_jm1[6]={0.0494899562687,0.0989799125374,0.0494899562687,1,-0.34556538504,0.670074561764},dg_jm2[6]={1,-2,1,1,-0.953769366279,0.712744935153};
/* Window: our CM +0.5 to +1.5 s (CM start taken from the engine TX output).
   Offline over 64 calls: good <= -56.1 dB, bad >= -49.5 dB. */
static long dg_t, dg_cm=-1; static int dg_cm_seen;
static void dg_feed(double x){
 double h=dg_bq(4,dg_hf3,dg_bq(1,dg_hf2,dg_bq(0,dg_hf1,x))), m=dg_bq(3,dg_jm2,dg_bq(2,dg_jm1,x));
 dg_t++;
 trn_feed(h); ri_feed(x);
 if(dg_cm<0||dg_done)return;
 if(dg_t>=dg_cm+4800&&dg_t<dg_cm+14400){dg_e1+=h*h;dg_e2+=m*m;}
 else if(dg_t>=dg_cm+14400)dg_check();
}
static void dg_tx_block(const int16_t *o,int n){
 if(dg_cm>=0)return; double e=0; for(int i=0;i<n;i++)e+=(double)o[i]*o[i];
 if(e>n*1000.0*1000.0){if(++dg_cm_seen>=3){dg_cm=dg_t;fprintf(stderr,"[DUPLEX] CM start at %.2f s after ANS\n",dg_t/9600.0);}}else dg_cm_seen=0;
}
static void dg_check(void){
 if(dg_done)return; dg_done=1;
 double a=dg_e1,b=dg_e2;
 double rel=10*log10((a+1e-9)/(b+1e-9));
 const char *g=getenv("APPLE_BENCH_DUPLEX_GUARD"), *d=getenv("APPLE_BENCH_DUPLEX_DB");
 double db=d?atof(d):3.0; int act=g&&rel>atof(g);
 /* APPLE_BENCH_BURST_HANGUP=1: a bursting session is not worth carrying on
    (the 10 dB cut saved 3 of 9), so hang up; the caller resets and redials.
    Without it (the caller's last attempt), cut TX instead. */
 if(act&&getenv("APPLE_BENCH_BURST_HANGUP")&&atoi(getenv("APPLE_BENCH_BURST_HANGUP"))>0){
  dg_hangup=1;
  fprintf(stderr,"[DUPLEX] CM+0.5-1.5 s: >3.9 kHz %.1f dB re 1.4-2.2 kHz -> bursts; hanging up (exit 5: reset and redial)\n",rel);
  return;
 }
 if(act)tx_gain=pow(10,-db/20);
 fprintf(stderr,"[DUPLEX] CM+0.5-1.5 s: >3.9 kHz %.1f dB re 1.4-2.2 kHz%s\n",rel,act?" -> bursts; TX lowered":"");
 if(act)fprintf(stderr,"[DUPLEX] TX gain %.3f (-%.1f dB)\n",tx_gain,db);
}
/* TRN guard (bench, 2026-12-10): a session can start bursting after the CM
   window, at the end of INFO1 or at our TRN.  v90d then never answers our Ja
   (no Sd) and the call dies at the 9.3.2 deadline 3 s later.  v90d is silent
   during our TRN, so the 4.0-4.6 kHz band holds only our own bursts: over
   TRN+0.1-0.5 s (engine hook me_bench_v90a_trn_entries) 374 bench calls that
   got Sd read -81.9 dBFS or less (one re-armed, misaligned call aside), and
   31 of the 33 Ja deadlines read -70.6 or more.  APPLE_BENCH_TRN_GUARD=<dBFS>
   (default -76) hangs up there under APPLE_BENCH_BURST_HANGUP (exit 5). */
extern volatile int me_bench_v90a_trn_entries;
static long trn_at=-1; static double trn_e; static int trn_n, trn_done;
static void trn_feed(double h){
 if(trn_done||trn_at<0||dg_t<trn_at)return;
 trn_e+=h*h; if(++trn_n<3840)return;
 trn_done=1;
 double v=10*log10(trn_e/trn_n+1e-9)-20*log10(32768.0);
 const char *g=getenv("APPLE_BENCH_TRN_GUARD"); double lim=g?atof(g):-76.0;
 int hang=v>lim&&getenv("APPLE_BENCH_BURST_HANGUP")&&atoi(getenv("APPLE_BENCH_BURST_HANGUP"))>0;
 fprintf(stderr,"[DUPLEX] TRN+0.1-0.5 s: 4.0-4.6 kHz %.1f dBFS (limit %.1f)%s\n",v,lim,
         v>lim?(hang?" -> bursts; hanging up (exit 5: reset and redial)":" -> bursts"):"");
 if(hang)dg_hangup=1;
}
static void trn_poll(void){if(trn_at<0&&me_bench_v90a_trn_entries>0)trn_at=dg_t+960;}
/* Ri guard (bench, 2026-12-10): bursts that start after TRN (most likely
   when our TX resumes after J'd) stop v90d accepting our CPt, so it sends Ri
   until the 12 s Phase 4 deadline (9.4.1.1/9.4.1.2) and the retrain lands in
   the same bursts.  v90d's Ri fills 4.0-4.6 kHz with its own 4000 Hz
   component, but Ri repeats every 6 symbols = 36 samples at 9600 Hz, so
   x[n]-x[n-36] cancels it.  Over Ri+0.12-0.27 s that band read -85.2 to -85.4
   dBFS on good calls and -58.3 to -67.4 on 5 of 6 recorded 12 s Ri stalls.
   APPLE_BENCH_RI_GUARD=<dBFS> (default -75) hangs up there under
   APPLE_BENCH_BURST_HANGUP (exit 5).  Engine hook: me_bench_v90a_ri_entries. */
extern volatile int me_bench_v90a_ri_entries;
static long ri_at=-1; static double ri_e, ri_z[3][2], ri_d[36]; static int ri_n, ri_done, ri_k;
static void ri_feed(double x){
 double v=x-ri_d[ri_k]; ri_d[ri_k]=x; ri_k=(ri_k+1)%36;
 static const double *c[3]={dg_hf1,dg_hf2,dg_hf3};
 for(int i=0;i<3;i++){double y=c[i][0]*v+ri_z[i][0];ri_z[i][0]=c[i][1]*v-c[i][4]*y+ri_z[i][1];ri_z[i][1]=c[i][2]*v-c[i][5]*y;v=y;}
 if(ri_done||ri_at<0||dg_t<ri_at)return;
 ri_e+=v*v; if(++ri_n<1440)return;
 ri_done=1;
 double l=10*log10(ri_e/ri_n+1e-9)-20*log10(32768.0);
 const char *g=getenv("APPLE_BENCH_RI_GUARD"); double lim=g?atof(g):-75.0;
 int hang=l>lim&&getenv("APPLE_BENCH_BURST_HANGUP")&&atoi(getenv("APPLE_BENCH_BURST_HANGUP"))>0;
 fprintf(stderr,"[DUPLEX] Ri+0.12-0.27 s: 4.0-4.6 kHz of x[n]-x[n-36] %.1f dBFS (limit %.1f)%s\n",l,lim,
         l>lim?(hang?" -> bursts; hanging up (exit 5: reset and redial)":" -> bursts"):"");
 if(hang)dg_hangup=1;
}
static void ri_poll(void){if(ri_at<0&&me_bench_v90a_ri_entries>0)ri_at=dg_t+1152;}
/* Special information tone before answer (950, 1400, 1800 Hz, about 330 ms
   each: number unobtainable).  On this bench it follows a misdial: the TX tap's
   DTMF is clean but the exchange got other digits.  Each tone must hold 100 ms
   with over 60% of the block's power in its Goertzel bin, so dial tone and DTMF
   pairs do not pass.  Offline: all 4 known misdials at 7.4 s after dialling, no
   answered call.  APPLE_BENCH_SIT_HANGUP=1 hangs up on it (exit 6). */
static int sit_stage, sit_run, sit_idle, sit_hangup;
static void sit_block(const int16_t *x){
 static const double hz[3]={950,1400,1800};
 double s1=0,s2=0,p=0,co=2*cos(2*M_PI*hz[sit_stage]/8000);
 for(int k=0;k<80;k++){double v=x[k]+co*s1-s2;s2=s1;s1=v;p+=(double)x[k]*x[k];}
 int ok=p>80*400.0*400.0&&(s1*s1+s2*s2-co*s1*s2)>p*25.0;
 if(ok){sit_idle=0;if(++sit_run>=10){sit_run=0;if(++sit_stage==3){sit_stage=0;
   fprintf(stderr,"[SIT] 950/1400/1800 Hz before answer: number unobtainable (misdial)\n");
   if(getenv("APPLE_BENCH_SIT_HANGUP")&&atoi(getenv("APPLE_BENCH_SIT_HANGUP"))>0)sit_hangup=1;}}}
 else{sit_run=0;if(sit_stage>0&&++sit_idle>30){sit_stage=0;sit_idle=0;}}
}
static void rx_native(int16_t *b,int count){
   if(ec&&ec_dry){int16_t t[12];memcpy(t,b,2*count);near_echo_rx(ec,t,count);}
   else if(ec)near_echo_rx(ec,b,count);
   for(int j=0;j<count;j++){
    int16_t wave[8]; double w[8];
    double x=b[j];bench_clock_feed(b[j]);if(mode)dg_feed(x);
    double ac=x-dc_prev+0.97416*dc_out;dc_prev=x;dc_out=ac;
    int z=rs_put(&r16,ac,w,8);
    for(int k=0;k<z;k++)wave[k]=clip16(w[k]);
    if(mode)me_rx_v90a_16k(wave,z);
    z=rs_put(&r8,ac,w,8);
    for(int k=0;k<z;k++)r8buf[r8n++]=clip16(w[k]);
    if(r8n==80){
     r8n=0;
     if(start&&!mode)sit_block(r8buf);
     if(start&&!mode){
      double s1=0,s2=0,p=0,co=2*cos(2*M_PI*2100/8000);
      for(int k=0;k<80;k++){double v=r8buf[k]+co*s1-s2;s2=s1;s1=v;p+=(double)r8buf[k]*r8buf[k];}
      double tone=s1*s1+s2*s2-co*s1*s2;
      if(p>80*400.0*400.0&&tone>p*12.0)tone_consecutive++;
      else tone_consecutive=0;
      if(tone_consecutive>=7){mode=1;me_on_sip_connected();fprintf(stderr,"ANS detected: engine running at native %u with T/2 PCM\n",rate);}
     }
     if(mode){
      int16_t out[80];
      me_rx_audio(r8buf,80);me_tx_audio(out,80);dg_tx_block(out,80);trn_poll();ri_poll();loop_timing();
      for(int k=0;k<80;k++){z=rs_put(&rtx,out[k],w,8);for(int a=0;a<z;a++)queue(clip16(w[a]*tx_gain));}
      ns+=80;
     }
    }
   }
}
static int pty_fd=-1;
static char ptydir[]="/tmp/apple-v90-bench.XXXXXX";
static int bench_dte_open(void) {
 char path[128];
 if(!mkdtemp(ptydir))return -1;
 snprintf(path,sizeof(path),"%s/modem",ptydir);
 if(di_open(path)<0){rmdir(ptydir);return -1;}
 pty_fd=open(path,O_RDONLY|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
 if(pty_fd<0){di_close();rmdir(ptydir);return -1;}
 return 0;
}
static void bench_dte_close(void) {if(pty_fd>=0)close(pty_fd);di_close();rmdir(ptydir);}
static int replay(const char *name,const char *offer){
 FILE *f=fopen(name,"rb"); if(!f)return 2;
 if(getenv("APPLE_BENCH_EC")&&atoi(getenv("APPLE_BENCH_EC"))>0) {fclose(f);return 2;}
 clock_on=getenv("APPLE_BENCH_CLOCK")!=0;
 init_rates();
 me_set_verbose(1);me_init();me_set_law(ME_LAW_ULAW);me_set_analogue_network_access(true);
 if(bench_dte_open()<0){fclose(f);me_destroy();return 2;}
 if(me_set_modulation_offer(offer,0)<0){fclose(f);bench_dte_close();me_destroy();return 2;}
 me_dial(number);
 int16_t b[12]; unsigned phase=0;
 int seen_data=0,full=getenv("APPLE_BENCH_FULL_REPLAY")!=NULL;
 while(1){
  unsigned n=(phase+rate)/1000;phase=(phase+rate)%1000;
  if(fread(b,2,n,f)!=n)break;
  rx_total+=n;if(rx_total>3*rate)start=1;
  rx_native(b,n);qr=qw;
  if(!seen_data && me_get_state()==ME_DATA) {
   seen_data=1;
   fprintf(stderr,"REPLAY_RESULT: DATA %s at %.3f s\n",me_modulation_to_str(me_get_modulation()),rx_total/(double)rate);
   if(!full) break;
  }
 }
 if(!seen_data) fprintf(stderr,"REPLAY_RESULT: no data\n");
 bench_dte_close();me_destroy();fclose(f);return 0;
}
static unsigned bad_run; static double bad_t0;
static void LIBUSB_CALL cb(struct libusb_transfer *t){
 slot *s=t->user_data;s->live=0;active--;
 if(dying)return;
 if(t->status!=LIBUSB_TRANSFER_COMPLETED){fprintf(stderr,"USB transfer status %d\n",t->status);fail=1;return;}
 if(s->rx){
  int16_t b[12];
  for(int k=0;k<N;k++){
   struct libusb_iso_packet_descriptor z=t->iso_packet_desc[k];
   const unsigned char *p=s->buf+24*k;
   /* An empty IN packet is the device delivering 0 samples that frame:
      mirror it as an empty OUT packet.  Skipping it here sent a 9/10-sample
      fallback packet instead, about 10 samples the DAC had no room for; the
      device answered ~80-95 ms later with another empty packet and twelve
      11-sample catch-up packets, a loop seen as trains of [USBGAP]. */
   if(z.status==LIBUSB_TRANSFER_COMPLETED&&!z.actual_length)fb_push(0);
   if(z.status!=LIBUSB_TRANSFER_COMPLETED||!z.actual_length||z.actual_length>24||z.actual_length%2){nerr++;if(!bad_run++)bad_t0=seconds();continue;}
   if(bad_run){fprintf(stderr,"[USBGAP] %u empty/bad IN packets ending at rx sample %u (%.3f s into stream), mode %d engine state %d\n",bad_run,rx_total,rx_total/(double)rate,mode,mode?me_get_state():-1);bad_run=0;}
   int count=z.actual_length/2;rxlen[count]++;rx_pkts++;rx_total+=count;
   fb_push(count);
   for(int j=0;j<count;j++)b[j]=(int16_t)(p[j*2]|p[j*2+1]<<8);
   if(rc_on)for(int j=0;j<count;j++){if(rc_on==1&&rc_rx<RCN+960)rc_in[rc_rx++]=b[j];b[j]=0;}
  if(hw_mode==2&&dial_ready)for(int j=0;j<count;j++)b[j]=hw_xchg(b[j]);
  if(hw_mode&&dial_ready){static double at=-1;static unsigned from;if(at<0){const char *e=getenv("HWLOOP_DROP_AT");at=e?atof(e):0;from=rx_total;}
   if(at>0&&rx_total-from>at*rate){at=0;fprintf(stderr,"[HWLOOP] dropped one %d-sample packet at %.3f s\n",count,rx_total/(double)rate);continue;}}
  if(audio)fwrite(b,2,count,audio);
   rx_native(b,count);
  }
 }else fill(s);
 if(libusb_submit_transfer(t)<0)fail=1;
 else{s->live=1;active++;}
}
static unsigned ppp_fcs(const uint8_t *p,unsigned n)
{
 unsigned crc=0xffff;
 while(n--){crc^=*p++;for(int k=0;k<8;k++)crc=(crc>>1)^((crc&1)?0x8408:0);}
 return crc;
}
static int ppp_send(const uint8_t *p,unsigned n)
{
 uint8_t raw[512],wire[1026];unsigned w=0;
 if(n>sizeof(raw)-6)return 0;
 memcpy(raw,"\xff\x03\xc0\x21",4);memcpy(raw+4,p,n);
 n+=4;unsigned crc=ppp_fcs(raw,n)^0xffff;raw[n++]=crc&255;raw[n++]=crc>>8;
 wire[w++]=0x7e;
 for(unsigned i=0;i<n;i++){
   unsigned x=raw[i];
   if(x<32||x==0x7d||x==0x7e){wire[w++]=0x7d;x^=0x20;}
   wire[w++]=(uint8_t)x;
 }
 wire[w++]=0x7e;
 if(me_put_space()<(int)w)return 0;
 return me_put_data(wire,w)==(int)w;
}
static const uint8_t ppp_request[]={1,0x4e,0,10,5,6,0x24,0x67,0x4b,0xdd};
static const uint8_t ppp_echo[]={9,0x4f,0,16,0x24,0x67,0x4b,0xdd,0,0xff,0x7d,0x7e,0xad,0xee,0x11,0x80};
static int ack_peer,ack_me,checked_echo;
static unsigned ppp_all_valid,ppp_lcp_rx,ppp_bad;
static void ppp_feed(const uint8_t *b,int n)
{
 static uint8_t msg[8192];
 static unsigned len=0,escape=0,overflow=0;
 for(int i=0;i<n;i++) {
   unsigned x=b[i];
   if(x==0x7e){
    if(!overflow&&!escape&&len>=6&&ppp_fcs(msg,len)==0xf0b8){
      ppp_all_valid++;
      unsigned a=(msg[0]==0xff&&msg[1]==3)?2:0;
      if(len>=a+8&&msg[a]==0xc0&&msg[a+1]==0x21){
       uint8_t *v=msg+a+2;unsigned m=(v[2]<<8)|v[3];
       if(m>=4&&m==len-(a+4)){
        ppp_lcp_rx++;
        if(ppp_lcp_rx<45)fprintf(stderr,"LCP valid code=%u id=%u len=%u\n",v[0],v[1],m);
        if(v[0]==1){v[0]=2;ack_peer|=ppp_send(v,m);}
        else if(v[0]==2&&m==sizeof(ppp_request)&&!memcmp(v+1,ppp_request+1,m-1))ack_me=1;
        else if(v[0]==10&&m==sizeof(ppp_echo)&&v[1]==ppp_echo[1]&&!memcmp(v+8,ppp_echo+8,m-8))checked_echo=1;
       }
      }
    } else if(len>5) ppp_bad++;
    len=escape=overflow=0;
   }else if(escape||x!=0x7d){
    if(len==sizeof(msg))overflow=1;
    else msg[len++]=(uint8_t)(x^(escape?0x20:0));
    escape=0;
   } else escape=1;
 }
}

/* Wait with the USB audio serviced.  Only 32 ms are queued (SLOTS*N packets),
   and a longer hole leaves the read and write positions of the device's
   80-sample OUT ring next to each other: seconds later it plays samples from 80
   earlier, the "TX bursts" (loopprobe.c, 2026-12-26).  A plain usleep here did
   that on every call. */
static void stream_wait(double s){
 const double until=seconds()+s;
 while(!interrupted&&!fail&&seconds()<until){struct timeval tv={0,5000};libusb_handle_events_timeout(NULL,&tv);}
}

static int hw_r10=-1;
int main(int argc,char **argv){
 if(argc<2||argc>3)return 2;
 signal(SIGINT,sig);signal(SIGTERM,sig);setenv("ME_V90_ROLE","analogue",1);
 /* Bench default upstream level: the Apple DAA transmit path starts to overload
    between -19 and -18 dBm0 on the HT802 line (sweep 2026-12-09: -14 gives 35 dB
    downstream SNR, -17 gives 51.5 dB with 24000 upstream).  An explicit
    ME_V34_TX_DBM0 still wins. */
 setenv("ME_V34_TX_DBM0","-17",0);
 /* Duplex guard on by default (2026-12-09): a session whose TX bursts reads
    >3.9 kHz above -55 dB re 1.4-2.2 kHz over CM+0.5-1.5 s (good calls -56.0 dB
    or lower; -54.1 dB lost m-21 under the old -53).  With
    APPLE_BENCH_BURST_HANGUP the call hangs up and is redialled; otherwise TX
    drops 10 dB (3/6/8 dB never saved a call, 10 dB saved 3 of 9). */
 setenv("APPLE_BENCH_DUPLEX_GUARD","-55",0); setenv("APPLE_BENCH_DUPLEX_DB","10",0);
 number=getenv("APPLE_BENCH_NUMBER");
 if(!number||!*number||strspn(number,"0123456789")!=strlen(number)||strlen(number)>20){fprintf(stderr,"set APPLE_BENCH_NUMBER to the number to dial (digits only)\n");return 2;}
 const char *replay_path=getenv("APPLE_BENCH_REPLAY");
 if(replay_path)return replay(replay_path,argv[1]);
 setenv("APPLE_BENCH_IMPLICIT_FB","1",0);
 fb_on=atoi(getenv("APPLE_BENCH_IMPLICIT_FB"))>0;
 if(fb_on)fprintf(stderr,"[BENCH] OUT packets sized from IN packets (implicit feedback)\n");
 /* The echo canceller is the default since 2026-12-10: without it our data-mode
    decisions err on clean signal at 36000 and above (APPLE_BENCH_EC=0 turns it off).
    After the replay branch: a replay refuses the canceller, which is live-only. */
 if(getenv("APPLE_BENCH_HWLOOP")){ /* no echo path in the loopback, and no line to judge bursts on */
  setenv("APPLE_BENCH_EC","0",0);setenv("APPLE_BENCH_DUPLEX_GUARD","99",1);
 }
 setenv("APPLE_BENCH_EC","1",0);
 if(libusb_init(NULL)<0)return 2;
 h=libusb_open_device_with_vid_pid(NULL,VID,PID);
 if(!h){libusb_exit(NULL);return 2;}
 int result=2,p=-1,engine=0,v=-1,dte=0;unsigned char hz[]={0x80,0x25,0};
 init_rates();hz[0]=rate&255;hz[1]=rate>>8;
 /* Before the audio opens: the far end takes seconds to start. */
 if(hw_start()<0){fprintf(stderr,"[HWLOOP] set-up failed\n");goto done;}
 if(claim_command_path()<0)goto done;
 apple_modem_line_t a=health();v=a.hook;p=reg_read(17);
 if(!apple_line_valid(&a)||v<0||(v&1)||p<0)goto done;
 if(libusb_claim_interface(h,3)<0)goto done;claimed3=1;
 if(libusb_claim_interface(h,4)<0)goto done;claimed4=1;
 if(libusb_set_interface_alt_setting(h,3,1)<0||libusb_set_interface_alt_setting(h,4,1)<0)goto done;
 if(libusb_control_transfer(h,0x22,1,0x100,0x82,hz,3,600)!=3||libusb_control_transfer(h,0x22,1,0x100,0x03,hz,3,600)!=3)goto done;
 if(argc==3 && !(audio=fopen(argv[2],"wb")))goto done;
 const char *f=getenv("APPLE_BENCH_TX_TAP");
 if(f&&!(tx_tap=fopen(f,"wb")))goto done;
 clock_on=getenv("APPLE_BENCH_CLOCK")!=0;
 dial_slow=getenv("APPLE_BENCH_DTMF_SLOW")!=0;
 if(getenv("APPLE_BENCH_PROBE_HZ"))probe_hz=atof(getenv("APPLE_BENCH_PROBE_HZ"));if(getenv("APPLE_BENCH_PHASE_PROBE"))probe_seg=atof(getenv("APPLE_BENCH_PHASE_PROBE"));
 if(getenv("APPLE_BENCH_EC")&&atoi(getenv("APPLE_BENCH_EC"))>0){
  /* Window in device samples.  On this bench the whole echo of our transmit
     lies within 25 ms of the TX tap (peak 17.4-18.8 ms on every call measured,
     regularised LS fits in Phase 4 and data), so the coupler-era 240 (25 ms
     onward, for its 118 ms USB round trip) modelled none of it and subtracted
     only misadjustment.  Default 48/480: 5-55 ms. */
  ec_dry=getenv("APPLE_BENCH_EC_DRY")&&atoi(getenv("APPLE_BENCH_EC_DRY"))>0;
  int ec_lag=getenv("APPLE_BENCH_EC_LAG")?atoi(getenv("APPLE_BENCH_EC_LAG")):48;
  int ec_taps=getenv("APPLE_BENCH_EC_TAPS")?atoi(getenv("APPLE_BENCH_EC_TAPS")):480;
  ec=near_echo_init(ec_lag,ec_taps,4800);
  if(!ec||near_echo_set_threaded(ec,1)<0)goto done;
 }
 me_set_verbose(1);me_init();engine=1;me_set_law(ME_LAW_ULAW);me_set_analogue_network_access(true);
 if(bench_dte_open()<0)goto done;
 dte=1;
 if(me_set_modulation_offer(argv[1],0)<0)goto done;
 me_dial(number);
 unsigned wanted=(rate==9000?150:1);
 /* After a call, the Apple often streams only zero-length IN packets for the
    whole of the next audio session; closing that session and opening another
    restores it (2026-12-09: dead for all of a 10 s session, then live 7 ms into
    the next).  But a session re-armed that way reaches PPP 11 times in 49
    against 81 in 90 for one live from the start: its TX corrupts DTMF and
    throws broadband bursts.  So by default exit with status 4 before going
    off hook, and let the caller (txlevel_ab.sh) reset the device and run again.
    APPLE_BENCH_REARM=1 keeps the in-place re-arm, up to 3 times. */
 int rearm=getenv("APPLE_BENCH_REARM")&&atoi(getenv("APPLE_BENCH_REARM"))>0;
 for(int arm=0;arm<4;arm++){
  if(arm&&!rearm){fprintf(stderr,"USB input silent at start; no call placed (exit 4: reset the device and retry)\n");result=4;goto done;}
  if(arm){
   fprintf(stderr,"USB input silent; re-arming audio interfaces (attempt %d)\n",arm);
   dying=1;
   for(int i=0;i<2*SLOTS;i++)if(slots[i].live)libusb_cancel_transfer(slots[i].t);
   while(active){struct timeval t={0,30000};libusb_handle_events_timeout(NULL,&t);}
   dying=0;fail=0;
   /* The dead session sent only pre-dial zeros; restart the TX tap so it stays
      sample-aligned with the RX file, which got nothing from that session. */
   if(tx_tap){fflush(tx_tap);if(ftruncate(fileno(tx_tap),0)==0)rewind(tx_tap);}
   libusb_set_interface_alt_setting(h,3,0);libusb_set_interface_alt_setting(h,4,0);
   usleep(200000);
   if(libusb_set_interface_alt_setting(h,3,1)<0||libusb_set_interface_alt_setting(h,4,1)<0)goto done;
   if(libusb_control_transfer(h,0x22,1,0x100,0x82,hz,3,600)!=3||libusb_control_transfer(h,0x22,1,0x100,0x03,hz,3,600)!=3)goto done;
  }
  fb_r=fb_w;
  for(int i=0;i<2*SLOTS;i++){
   slot *s=&slots[i];s->rx=i<SLOTS;
   if(!s->t)s->t=libusb_alloc_transfer(N);
   if(!s->t)goto done;
   libusb_fill_iso_transfer(s->t,h,s->rx?0x82:0x03,s->buf,24*N,N,cb,s,500);
   if(s->rx)libusb_set_iso_packet_lengths(s->t,24); else fill(s);
   if(libusb_submit_transfer(s->t)<0)goto done;s->live=1;active++;
  }
  double until=seconds()+1.4;
  while(!interrupted&&!fail&&rx_pkts<wanted&&seconds()<until){
   struct timeval tv={0,25000};libusb_handle_events_timeout(NULL,&tv);
  }
  if(rx_total||interrupted)break;
 }
 if(!rx_total||interrupted||fail){fprintf(stderr,"No USB input while on-hook; no call placed\n");goto done;}
 if(rate==9000 && (rx_pkts<wanted||fabs((double)rx_total/rx_pkts-9.0)>0.13)){
  fprintf(stderr,"9k capture has wrong packet cadence: %u samples in %u packets; no call placed\n",rx_total,rx_pkts);
  goto done;
 }
 

 if(ring_check()){
  if(!fail){fprintf(stderr,"USB transmit ring bad at start; no call placed (exit 4: reset the device and retry)\n");result=4;}
  goto done;
 }

 {
  if(hw_mode){
   hw_r10=reg_read(10);
   if(hw_r10<0||reg_write(10,(unsigned char)(hw_r10|1))<0||reg_read(10)!=(hw_r10|1)){fprintf(stderr,"[HWLOOP] loopback did not latch\n");goto done;}
   fprintf(stderr,"[HWLOOP] on hook, digital loopback, %s leg through the modem\n",hw_mode==1?"downstream":"upstream");
   goto connected;
  }}
 changed=1;
 if(reg_write(17,p&~8)<0||reg_write(5,v|9)<0)goto done;
 {int r=reg_read(5);if(r<0||!(r&1))goto done;}
 stream_wait(0.025);
 if(reg_write(17,p|8)<0)goto done;
 stream_wait(0.150);
 a=health();
 fprintf(stderr,"Off hook: hook=%d, status=%d, sense=%d, aux=%d\n",a.hook,a.status,a.sense,a.auxiliary);
 if(!apple_line_seized(&a))goto done;
connected:
 dial_ready=1;

 double begin=seconds(),last=begin,hit=0,lcp_next=0;
 int old=-1;
 result=1;
 while(!interrupted&&!fail&&seconds()-begin<55){
  struct timeval tv={0,30000};
  if(libusb_handle_events_timeout(NULL,&tv)<0){if(interrupted)break;fail=1;break;}
  double now=seconds();
  if(probe_seg>0&&now-begin>10*probe_seg+0.5)break;
  if(now-begin>1.5&&!rx_total){fprintf(stderr,"USB did not start RX; no valid call\n");break;}
  if(now-last>1.0){last=now;a=health();{static int ph=-1,ps=-1,pse=-1,pa=-1,pr=-1;if(a.hook!=ph||a.status!=ps||a.sense!=pse||a.auxiliary!=pa||a.revision!=pr){fprintf(stderr,"[LINE] %.2fs hook=%d status=%d sense=%d aux=%d rev=%d\n",now-begin,a.hook,a.status,a.sense,a.auxiliary,a.revision);ph=a.hook;ps=a.status;pse=a.sense;pa=a.auxiliary;pr=a.revision;}}if(hw_dead){fail=1;break;}if(!hw_mode&&!apple_line_seized(&a)){fprintf(stderr,"Loop lost\n");fail=1;break;}}
  if(dg_hangup){result=5;break;}
  if(sit_hangup){result=6;break;}
  int state=me_get_state();
  if(state!=old){fprintf(stderr,"Engine state %d, modulation %s at %.2fs\n",state,me_modulation_to_str(me_get_modulation()),now-begin);old=state;}
  if(state==ME_DATA){
   if(!hit)hit=now;
   uint8_t b[256];int n;
   while((n=read(pty_fd,b,sizeof b))>0){nb+=n;ppp_feed(b,n);}

   if(checked_echo){result=0;break;}
   if(now>=lcp_next){
    if(!ack_me)ppp_send(ppp_request,sizeof(ppp_request));
    else if(ack_peer)ppp_send(ppp_echo,sizeof(ppp_echo));
    lcp_next=now+0.9;
   }
   if(now-hit>21.0)break;
  } else if(state==ME_HANGUP) {break;
  }
 }
 fprintf(stderr,"PPP verified: acknowledged_peer=%d our_request_acked=%d exact_echo_cookie=%d valid_frames=%u lcp_frames=%u bad_fcs=%u\n",ack_peer,ack_me,checked_echo,ppp_all_valid,ppp_lcp_rx,ppp_bad);
 fprintf(stderr,"MODE_RESULT %s state=%d ppp_octets=%u modem_samples=%u rx_samples=%u rx_packets=%u usb_bad=%u queue_skip=%u queue_empty=%u\n",me_modulation_to_str(me_get_modulation()),me_get_state(),nb,ns,rx_total,rx_pkts,nerr,skip,empty);
done:
 dying=1;
 for(int i=0;i<2*SLOTS;i++)if(slots[i].live)libusb_cancel_transfer(slots[i].t);
 while(active){struct timeval t={0,30000};libusb_handle_events_timeout(NULL,&t);}
 if(hw_r10>=0)fprintf(stderr,"Loopback register restored: %s\n",reg_write(10,(unsigned char)hw_r10)==0&&reg_read(10)==hw_r10?"yes":"NO");
 hw_finish();
 if(changed){int r=apple_line_release(reg_read,reg_write);fprintf(stderr,"On-hook confirmed: %s\n",r==0?"yes":"no");if(r!=0)result=2;}
 if(dte)bench_dte_close();
 if(engine)me_destroy();
 if(rx_pkts){
  fputs("USB RX lengths (samples):",stderr);
  for(unsigned i=1;i<13;i++)if(rxlen[i])fprintf(stderr," %u=%u",i,rxlen[i]);
  fputc('\n',stderr);
 }
 if(fb_on)fprintf(stderr,"Implicit feedback: %lu OUT packets sized from IN, %lu by the fixed pattern, %lu IN sizes dropped\n",fb_used,fb_fallback,fb_dropped);
 if(audio)fclose(audio);
 if(tx_tap)fclose(tx_tap);
 if(ec){fprintf(stderr,"Echo estimate: rms %.2f of %.2f, fits %d from %ld blocks\n",
   near_echo_rms_echo(ec),near_echo_rms_in(ec),near_echo_solved(ec),near_echo_blocks_used(ec));near_echo_free(ec);}
 for(int i=0;i<2*SLOTS;i++)if(slots[i].t)libusb_free_transfer(slots[i].t);
 if(claimed4){libusb_set_interface_alt_setting(h,4,0);libusb_release_interface(h,4);}
 if(claimed3){libusb_set_interface_alt_setting(h,3,0);libusb_release_interface(h,3);}
 libusb_close(h);libusb_exit(NULL);
 return result;
}

