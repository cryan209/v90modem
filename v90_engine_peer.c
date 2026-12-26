/* Synchronous raw-G.711 closed-loop peer. The driver supplies the clock.
 * Every frame returned here is generated after consuming peer RX, never replayed.
 *
 *   v90_engine_peer [pty-link] [--call] [--alaw]
 *                   [--tx-file path --tx-at bearer-samples]
 *
 * --call makes this end the calling modem (as an ATD would), otherwise it
 * answers.  Frames on stdin are a 2-byte little-endian length then that many
 * received codewords; the same number of transmitted codewords go to stdout.
 *
 * --interactive (the Modem Lab's two terminals) leaves the call to the DTE:
 * ATD, ATA and ATH reach the host through peer_events(), and the host rings,
 * connects and disconnects this end with peer_ring(), peer_connected() and
 * peer_disconnected(), as sip_modem.c does over SIP.  peer_frame() then
 * runs only while the call is up.
 *
 * --linear makes this end an analogue modem with its own converters, as the
 * HSF coupler (hsf_fxo_probe.c) is: after the length n come n int16 samples
 * at 8 kHz for me_rx_audio() and then 2n at 16 kHz for me_rx_v90a_16k(),
 * and n int16 samples from me_tx_audio() go back.  Native byte order; the
 * driver is engine_pair_test --fdm-call-linear on the same machine.
 * ENGINE_PEER_LINEAR_TX=1 tests just the me_tx_audio transmit API, encoding
 * its output onto the ordinary deterministic G.711 test bearer.
 * ENGINE_PEER_LINEAR_RX=1 expands that bearer into the me_rx_audio API.
 * ENGINE_PEER_REALTIME=1: the frames come from a real clock (the Apple's USB
 * audio, tools/ht802_bench/hwloop.h), so never wait for background workers.
 * ENGINE_PEER_V90A_RETRAIN_AFTER_MS=n: the V.90 analogue role asks for a
 * retrain (9.5.2.1) once, n ms after it first reached data.
 *
 * peer_setup(), peer_frame() and peer_finish() are the whole peer; main()
 * only moves frames over the pipes.  The browser test suite
 * (web/modem-lab/suite, docs/labs.md) calls the same three functions with
 * the frames passed in memory, as V90_ENGINE_PEER_NO_MAIN. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "modem_engine.h"
#include "async_capture.h"
#include "data_interface.h"
#include "spandsp.h"
static void dial(const char *uri, void *p) {(void)uri;(void)p;}
static void control(void *p) {(void)p;}

static int call, linear, linear_tx, linear_rx, hung, interactive;
/* --interactive: what the DTE asked for since the host last looked. */
enum { PEER_EV_DIAL = 1, PEER_EV_ANSWER = 2, PEER_EV_HANGUP = 4 };
static int events;
/* sip_modem.c's on_dial(): the engine keeps the number and becomes the
   originator (V.8 CI/CM side); the host places the call. */
static void interactive_dial(const char *uri, void *p) {(void)p; hung=0; me_dial(uri); events|=PEER_EV_DIAL;}
static void interactive_answer(void *p) {(void)p; events|=PEER_EV_ANSWER;}
/* ATH: let the engine send cleardown and report ME_HANGUP, even when
   the harness provides dial/answer itself. */
static void hangup(void *p) {(void)p; me_hangup();}
static int realtime;
static me_law_t law=ME_LAW_ULAW;
static const char *source_path;
static unsigned long source_at=120000, count, capture_flushed;
static uint8_t source[4096];
static size_t source_len, source_pos;

int peer_setup(int argc,char **argv) {
 const char *pty="/tmp/x2-loop-pty", *data_pty=NULL;
 const char *linear_tx_env=getenv("ENGINE_PEER_LINEAR_TX");
 linear_tx=linear_tx_env && !strcmp(linear_tx_env,"1");
 const char *rt=getenv("ENGINE_PEER_REALTIME"); realtime=rt && !strcmp(rt,"1");
 const char *linear_rx_env=getenv("ENGINE_PEER_LINEAR_RX");
 linear_rx=linear_rx_env && !strcmp(linear_rx_env,"1");
 for(int i=1;i<argc;i++){
  if(!strcmp(argv[i],"--call"))call=1;
  else if(!strcmp(argv[i],"--interactive"))interactive=1;
  else if(!strcmp(argv[i],"--alaw"))law=ME_LAW_ALAW;
  else if(!strcmp(argv[i],"--linear"))linear=1;
  else if(!strcmp(argv[i],"--data-pty") && i+1<argc)data_pty=argv[++i];
  else if(!strcmp(argv[i],"--tx-file") && i+1<argc)source_path=argv[++i];
  else if(!strcmp(argv[i],"--tx-at") && i+1<argc){
   char *end; const char *value=argv[++i]; source_at=strtoul(value,&end,10);
   if(*value=='-' || !*value || *end)return 2;
  }
  else if(argv[i][0]!='-')pty=argv[i];
  else {fprintf(stderr,"usage: %s [pty-link] [--call] [--alaw] [--linear] [--tx-file path --tx-at samples]\n",argv[0]);return 2;}
 }
 if(source_path){
  FILE *f=fopen(source_path,"rb");if(!f){perror(source_path);return 2;}
  source_len=fread(source,1,sizeof(source),f);
  int invalid=ferror(f)||fgetc(f)!=EOF;fclose(f);if(invalid)return 2;
 }
 /* Performance baselines must not include verbose formatting/section clocks.
    Keep the existing diagnostic default for ordinary interoperability tests. */
 const char *quiet=getenv("ENGINE_PEER_QUIET");
 me_set_verbose(!(quiet && atoi(quiet)!=0)); me_init();
 if(interactive) di_set_callbacks(interactive_dial,interactive_answer,hangup,NULL);
 else di_set_callbacks(dial,control,hangup,NULL);
 if((data_pty ? di_open_split(pty,data_pty) : di_open(pty))<0)return 2;
 me_set_law(law);
 return 0;
}

int peer_is_linear(void) { return linear; }

/* One frame of n samples: rx (G.711) or rx8/rx16 (--linear) in, tx or tx8
   out.  Returns nonzero on a malformed frame. */
int peer_frame(int n, const uint8_t *rx, const int16_t *rx8_in, const int16_t *rx16,
               uint8_t *tx, int16_t *tx8) {
 int16_t rx8[1024];
 /* The call starts with the first frame, so a driver can configure the
    modem over its PTY (AT+MS, ...) beforehand, as a DTE would. */
 if(count==0 && !interactive){ if(call)me_dial("closed-loop"); me_on_sip_connected(); }
 if(!n||n>4096)return 3;
 if(linear && n>1024)return 3;
 /* DTE payload into the engine, through the same helper sip_modem.c and the
    couplers use, so engine_pair_test covers it. */
 (void)me_pump_dte();
 if(linear){
  /* hsf_fxo_probe.c's order: the T/2 stream first, then the 8 kHz one */
  me_rx_v90a_16k(rx16,2*n);
  memcpy(rx8,rx8_in,(size_t)n*sizeof(int16_t));
  me_rx_audio(rx8,n);
 } else if(linear_rx){
  if(n>1024)return 3;
  for(int i=0;i<n;i++)rx8[i]=law==ME_LAW_ALAW ? alaw_to_linear(rx[i]) : ulaw_to_linear(rx[i]);
  me_rx_audio(rx8,n);
 } else me_rx_g711(rx,n);
 /* The V.90 CP and Ja workers' results land at a fixed frame boundary, as
    in v90_engine_replay --sync, so a run is repeatable and the WebAssembly
    build (no threads: the work is done right here) runs the same receiver
    at the same point. */
 if(!realtime)me_replay_wait_workers();
 /* Diagnostic source injection through the normal byte ring. This does
  * not synthesize CONNECT or lift any protocol qualification gate. */
 if(source_path && count>=source_at && source_pos<source_len){
  int accepted=me_put_data(source+source_pos,(int)(source_len-source_pos));
  if(accepted>0){source_pos+=(size_t)accepted;
   fprintf(stderr,"closed loop: queued %d source bytes at bearer sample %lu\n",accepted,count);}
 }
 if(linear){
  me_tx_audio(tx8,n);
 } else {
  /* Exercise a hardware frontend's linear TX API while retaining the
     deterministic G.711 test bearer. V.90 9.4.1.5 must enter DATA at B1d
     completion through this API too, before any upstream status callback. */
  if(linear_tx){
   if(n>1024)return 3;
   me_tx_audio(tx8,n);
   for(int i=0;i<n;i++)tx[i]=law==ME_LAW_ALAW ? linear_to_alaw(tx8[i]) : linear_to_ulaw(tx8[i]);
  }else{
   (void)me_tx_g711(tx,n); /* diagnostic writers drain at shutdown */
  }
 }
 if(!realtime)me_replay_wait_workers();
 count+=n;
 /* Offline control only: batch barriers keep even cheap, unpaced simulated
    bearers lossless without reinstating a disk wait after every frame.
    Live SIP media callbacks never perform this drain. */
 if(!realtime && count-capture_flushed>=ASYNC_CAPTURE_DEFAULT_CAPACITY/4){
  me_flush_diagnostic_captures();capture_flushed=count;
 }
 { /* V.90 9.5.2.1 on the host's judgement, as the Apple bench asks for it. */
  static long at=-2; static unsigned long data_from;
  if(at==-2){ const char *e=getenv("ENGINE_PEER_V90A_RETRAIN_AFTER_MS"); at=e ? atol(e) : -1; }
  if(at>=0 && me_get_state()==ME_DATA){
   if(!data_from) data_from=count;
   if(count-data_from>=(unsigned long)at*8){
    at=-1;
    fprintf(stderr,"closed loop: analogue retrain request %s\n",
            me_v90a_request_retrain("host request") ? "accepted" : "refused");
   }
  }
 }
 /* sip_modem.c turns an engine hang-up request (a V.42 failure, +ES/+DS
    "required" not met) into a SIP BYE and so into me_on_sip_disconnected();
    there is no SIP here, so do the local half of that once. */
 if(!hung && me_get_state()==ME_HANGUP){ hung=1; me_on_sip_disconnected(); events|=PEER_EV_HANGUP; }
 return 0;
}

/* --interactive host interface. */
int peer_events(void) {
 int e=events; events=0;
 if(!hung && me_get_state()==ME_HANGUP){ hung=1; me_on_sip_disconnected(); e|=PEER_EV_HANGUP; }
 return e;
}
void peer_ring(void) { di_on_ring(); }
void peer_connected(void) { hung=0; me_on_sip_connected(); }
/* The far end hung up, or the call failed before it connected (status: a
   SIP final response, e.g. 486 busy or 480 no answer, which the engine turns
   into the V.250 result code; 0 = an ordinary BYE). */
void peer_disconnected(int status) {
 if(!hung){ hung=1; me_on_sip_disconnected_status(status>0 ? status : -1); }
}

void peer_finish(void) {
 me_diag_snapshot_t s; me_get_diag_snapshot(&s);
 fprintf(stderr,"closed loop: samples=%lu state=%s modulation=%s rx=%llu tx=%llu\n",count,me_state_to_str(s.state),me_modulation_to_str(s.modulation),(unsigned long long)s.g711_rx_octets,(unsigned long long)s.g711_tx_octets);
 di_close(); me_destroy();
}

#ifndef V90_ENGINE_PEER_NO_MAIN
int main(int argc,char **argv) {
 /* stdout is the frame pipe: anything the engine prints, from setup on,
    goes to stderr. */
 int wire=dup(STDOUT_FILENO); if(wire<0)return 2;
 dup2(STDERR_FILENO,STDOUT_FILENO);
 FILE *output=fdopen(wire,"wb"); if(!output)return 2;
 int rc=peer_setup(argc,argv); if(rc)return rc;
 uint8_t header[2],rx[4096],tx[4096];
 int16_t rx8[1024],rx16[2048],tx8[1024];
 while(fread(header,1,2,stdin)==2) {
  int n=header[0]|header[1]<<8; if(!n||n>4096)return 3;
  if(linear){
   if(n>1024)return 3;
   if(fread(rx8,sizeof(int16_t),n,stdin)!=(size_t)n
      || fread(rx16,sizeof(int16_t),2*n,stdin)!=(size_t)(2*n))return 3;
  } else if(fread(rx,1,n,stdin)!=(size_t)n)return 3;
  if(peer_frame(n,rx,rx8,rx16,tx,tx8))return 3;
  if(linear){
   if(fwrite(tx8,sizeof(int16_t),n,output)!=(size_t)n || fflush(output))return 3;
  } else if(fwrite(tx,1,n,output)!=(size_t)n || fflush(output))return 3;
 }
 peer_finish(); fclose(output); return 0;
}
#endif
