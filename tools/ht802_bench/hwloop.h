/* A whole V.90 call through the Apple's USB hardware with no phone line.
 *
 * APPLE_BENCH_HWLOOP=down|up puts our own digital modem (v90_engine_peer, a
 * child process) at the far end and one direction of the call through Si3056
 * 5.30 digital loopback, on hook: "down" plays the digital side's PCM out of
 * the USB OUT endpoint and receives it from IN; "up" does so with our V.34
 * upstream.  The other direction stays in software.  Everything the bench
 * does in a live call runs in real time: packet pacing, resamplers, clock fit,
 * loop timing, loss trigger.  Not exercised: the DAA's analogue side, the
 * line, echo, and v90d itself.
 *
 * HWLOOP_PPM / HWLOOP_DRIFT_PPM: the far end's clock against the codec's, at
 * the start and the change per 100 s.  HWLOOP_DROP_AT=s: lose ten received
 * samples once, s seconds in, as one empty USB packet does.
 * HWLOOP_BAND_HZ: the line's upper edge (3700; 4000 is flat).
 * HWLOOP_DELAY_MS: software bearer delay (320).
 * HWLOOP_PEER, HWLOOP_PTY, HWLOOP_LOG: peer binary, its DTE, its log. */
#ifndef HWLOOP_H
#define HWLOOP_H
#include <pthread.h>
#include <sys/wait.h>
#define HW_FRAME 160
#define HW_RING 8192
static int hw_mode;                         /* 0 off, 1 down, 2 up */
static pid_t hw_pid = -1; static int hw_w = -1, hw_r = -1, hw_dead;
static pthread_t hw_thread; static int hw_threaded, hw_stop;
static pthread_mutex_t hw_mx = PTHREAD_MUTEX_INITIALIZER; static pthread_cond_t hw_cv = PTHREAD_COND_INITIALIZER;
static uint8_t hw_up[HW_RING], hw_dn[HW_RING]; static unsigned hw_uw, hw_ur, hw_dw, hw_dr;
static struct resamp hw_rup, hw_rdn; static double hw_dnbuf[16]; static int hw_dnn, hw_dni;
static double hw_ppm, hw_drift, hw_gain = 0.35; static unsigned long hw_n, hw_under, hw_over; static unsigned hw_minfill = HW_RING;
static int16_t hw_ulaw_dec(uint8_t u){u=(uint8_t)~u;int t=((u&15)<<3)+0x84;t<<=(u>>4)&7;return (int16_t)((u&0x80)?0x84-t:t-0x84);}
static uint8_t hw_ulaw_enc(int v){int s=0;if(v<0){v=-v;s=0x80;}if(v>32635)v=32635;v+=0x84;int e=7;for(int m=0x4000;e>0&&!(v&m);m>>=1)e--;return (uint8_t)~(s|(e<<4)|((v>>(e+3))&15));}
static int hw_all(int fd,uint8_t *b,size_t n,int wr){while(n){ssize_t k=wr?write(fd,b,n):read(fd,b,n);if(k<=0){if(k<0&&errno==EINTR)continue;return -1;}b+=k;n-=(size_t)k;}return 0;}
static void *hw_main(void *a){
 (void)a; uint8_t f[2+HW_FRAME];
 for(;;){
  pthread_mutex_lock(&hw_mx);
  while(!hw_stop&&hw_uw-hw_ur<HW_FRAME)pthread_cond_wait(&hw_cv,&hw_mx);
  if(hw_stop){pthread_mutex_unlock(&hw_mx);return NULL;}
  f[0]=HW_FRAME;f[1]=0;for(int i=0;i<HW_FRAME;i++)f[2+i]=hw_up[hw_ur++%HW_RING];
  pthread_mutex_unlock(&hw_mx);
  if(hw_all(hw_w,f,sizeof f,1)<0||hw_all(hw_r,f,HW_FRAME,0)<0){hw_dead=1;return NULL;}
  pthread_mutex_lock(&hw_mx);
  for(int i=0;i<HW_FRAME;i++)hw_dn[hw_dw++%HW_RING]=f[i];
  pthread_mutex_unlock(&hw_mx);
 }
}
/* Recut the far end's 8000 -> 9600 filter at `hz`: a line passes almost nothing at
   4 kHz, where two thirds of Sd lies (V.90 8.4.4).  With a flat channel the
   receiver takes Sd by its waveform fit, which live calls do not (2 of 616). */
static void hw_band(struct resamp *r,double hz){
 const int n=RS_TAPS*RS_NPH; const double fc=hz/8000.0/RS_NPH;
 for(int i=0;i<n;i++){double t=i-(n-1)/2.0,x=2*M_PI*fc*t;r->h[i]=(fabs(x)<1e-9?1:sin(x)/x)*(0.54-0.46*cos(2*M_PI*i/(n-1)));}
 for(int p=0;p<RS_NPH;p++){double q=0;for(int j=0;j<RS_TAPS;j++)q+=r->h[j*RS_NPH+p];for(int j=0;j<RS_TAPS;j++)r->h[j*RS_NPH+p]/=q;}
}
static int hw_start(void){
 const char *m=getenv("APPLE_BENCH_HWLOOP"),*e; if(!m||!*m)return 0;
 hw_mode=!strcmp(m,"down")?1:!strcmp(m,"up")?2:0; if(!hw_mode)return -1;
 if(rate!=9600)return -1;
 if((e=getenv("HWLOOP_PPM")))hw_ppm=atof(e);
 if((e=getenv("HWLOOP_DRIFT_PPM")))hw_drift=atof(e);
 rs_init(&hw_rup,5,6);rs_init(&hw_rdn,6,5);
 hw_band(&hw_rdn,(e=getenv("HWLOOP_BAND_HZ"))?atof(e):3700);
 int a[2],b[2]; if(pipe(a)||pipe(b))return -1;
 const char *bin=getenv("HWLOOP_PEER"),*pty=getenv("HWLOOP_PTY"),*log=getenv("HWLOOP_LOG");
 if(!bin)bin="./v90_engine_peer"; if(!pty)pty="/tmp/hwloop-pty"; if(!log)log="/dev/null";
 signal(SIGPIPE,SIG_IGN);
 hw_pid=fork(); if(hw_pid<0)return -1;
 if(!hw_pid){
  int l=open(log,O_WRONLY|O_CREAT|O_TRUNC,0600);
  dup2(a[0],0);dup2(b[1],1);if(l>=0)dup2(l,2);
  for(int i=3;i<256;i++)close(i);
  /* The far end is an ordinary digital modem: none of our settings. */
  static const char *const drop[]={"ME_V90_ROLE","ME_V34_TX_DBM0","ME_V90_ANALOGUE_JA_SD_BAR_MS","ME_V90A_TRACK_MU","V90A_RX_CODEWORD_DUMP","DS_RX_BIT_DUMP","ME_V90_ANALOGUE_UPSTREAM_MAX_N"};
  for(unsigned i=0;i<sizeof drop/sizeof *drop;i++)unsetenv(drop[i]);
  setenv("ENGINE_PEER_REALTIME","1",1);
  execl(bin,bin,pty,(char *)NULL);_exit(127);
 }
 close(a[0]);close(b[1]);hw_w=a[1];hw_r=b[0];
 fcntl(hw_w,F_SETFD,FD_CLOEXEC);fcntl(hw_r,F_SETFD,FD_CLOEXEC);
 /* Bearer delay, taken from the far end itself so that its start-up is over.
    Its slowest callback, at the CP solve, reaches 225 ms on the bench's Celeron. */
 int dl=(e=getenv("HWLOOP_DELAY_MS"))?atoi(e):320;
 for(int k=0;k<dl/20&&k<40;k++){
  uint8_t f[2+HW_FRAME];f[0]=HW_FRAME;f[1]=0;memset(f+2,0xff,HW_FRAME);
  if(hw_all(hw_w,f,sizeof f,1)<0||hw_all(hw_r,f,HW_FRAME,0)<0)return -1;
  for(int i=0;i<HW_FRAME;i++)hw_dn[hw_dw++%HW_RING]=f[i];
 }
 if(pthread_create(&hw_thread,NULL,hw_main,NULL))return -1;
 hw_threaded=1;return 1;
}
/* One device-rate sample of upstream in, one of downstream out. */
static int16_t hw_xchg(int16_t up){
 double w[8];
 if(hw_n%960==0){double f=1+1e-6*(hw_ppm+hw_drift*(hw_n/9600.0)/100.0);rs_set_factor(&hw_rup,1/f);rs_set_factor(&hw_rdn,f);}
 hw_n++;
 int z=rs_put(&hw_rup,up,w,8);
 pthread_mutex_lock(&hw_mx);
 for(int i=0;i<z;i++){if(hw_uw-hw_ur==HW_RING){hw_ur++;hw_over++;}hw_up[hw_uw++%HW_RING]=hw_ulaw_enc((int)lrint(clip16(w[i])));}
 if(hw_uw-hw_ur>=HW_FRAME)pthread_cond_signal(&hw_cv);
 while(hw_dni==hw_dnn){
  int16_t v=0;
  unsigned have=hw_dw-hw_dr; if(hw_n>9600&&have<hw_minfill)hw_minfill=have;
  if(have)v=hw_ulaw_dec(hw_dn[hw_dr++%HW_RING]);else hw_under++;
  hw_dnn=rs_put(&hw_rdn,v*hw_gain,hw_dnbuf,16);hw_dni=0;
 }
 pthread_mutex_unlock(&hw_mx);
 return clip16(hw_dnbuf[hw_dni++]);
}
static void hw_finish(void){
 if(!hw_mode)return;
 if(hw_threaded){pthread_mutex_lock(&hw_mx);hw_stop=1;pthread_cond_signal(&hw_cv);pthread_mutex_unlock(&hw_mx);}
 if(hw_w>=0)close(hw_w);
 if(hw_threaded)pthread_join(hw_thread,NULL);
 if(hw_r>=0)close(hw_r);
 if(hw_pid>0){int st;for(int i=0;i<40;i++){if(waitpid(hw_pid,&st,WNOHANG)==hw_pid){hw_pid=-1;break;}usleep(50000);}if(hw_pid>0){kill(hw_pid,SIGTERM);waitpid(hw_pid,&st,0);}}
 fprintf(stderr,"[HWLOOP] %.1f s, peer %s, bearer underruns %lu overruns %lu, least fill %u samples\n",hw_n/9600.0,hw_dead?"DIED":"ok",hw_under,hw_over,hw_minfill);
}
#endif
