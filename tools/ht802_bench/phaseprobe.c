/* Apple modem OUT-cadence phase probe (on-hook).  Plays a 1000 Hz tone on the
   OUT endpoint and shifts the 9/10-sample packet pattern by one packet every
   SEG seconds (5 phases, twice), recording IN audio and the IN/OUT packet
   length sequences.  usage: phaseprobe <out-prefix> [seg_s=1.0] [amp=2000] */
#include <libusb.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#define NP 8
static FILE *fin,*fout,*fseq;
static unsigned long outpk,inpk; static unsigned acc; static int phase; static double seg=1.0;
static double ph; static int amp=2000; static volatile int stop;
static unsigned outsamp;
static void LIBUSB_CALL icb(struct libusb_transfer *t){
 if(t->status!=0){stop=1;return;}
 for(int k=0;k<NP;k++){int n=t->iso_packet_desc[k].actual_length/2;
  fwrite(libusb_get_iso_packet_buffer_simple(t,k),2,n,fin); fprintf(fseq,"I %lu %d\n",inpk++,n);}
 if(!stop)libusb_submit_transfer(t);
}
static void fill(struct libusb_transfer *t){
 unsigned char *b=t->buffer; unsigned bytes=0;
 for(int k=0;k<NP;k++){
  int want=(int)(outpk/(unsigned long)(seg*1000))%5;
  while(phase!=want){acc=(acc+200)%1000; phase=(phase+1)%5;}  /* shift the 9/10 pattern by one 1-ms slot */
  unsigned n=(acc+9600)/1000; acc=(acc+9600)%1000;
  t->iso_packet_desc[k].length=2*n;
  for(unsigned j=0;j<n;j++){int16_t v=(int16_t)(amp*sin(ph));ph+=2*M_PI*1000/9600;if(ph>2*M_PI)ph-=2*M_PI;
   b[bytes++]=v&255;b[bytes++]=(v>>8)&255;fwrite(&v,2,1,fout);}
  fprintf(fseq,"O %lu %u %d\n",outpk++,n,phase); outsamp+=n;
 }
 t->length=bytes;
}
static void LIBUSB_CALL ocb(struct libusb_transfer *t){ if(t->status!=0){stop=1;return;} if(!stop){fill(t);libusb_submit_transfer(t);} }
int main(int c,char**v){
 char p[256]; if(c<2)return 2; if(c>2)seg=atof(v[2]); if(c>3)amp=atoi(v[3]);
 snprintf(p,256,"%s.in.s16",v[1]);fin=fopen(p,"wb");snprintf(p,256,"%s.out.s16",v[1]);fout=fopen(p,"wb");snprintf(p,256,"%s.seq",v[1]);fseq=fopen(p,"w");
 libusb_init(NULL);libusb_device_handle*h=libusb_open_device_with_vid_pid(NULL,0x05ac,0x1401);
 if(!h){puts("open failed");return 2;}
 for(int i=3;i<=4;i++){libusb_detach_kernel_driver(h,i);if(libusb_claim_interface(h,i)<0){printf("claim %d failed\n",i);return 2;}}
 libusb_set_interface_alt_setting(h,3,0);libusb_set_interface_alt_setting(h,4,0);usleep(200000);
 libusb_set_interface_alt_setting(h,3,1);libusb_set_interface_alt_setting(h,4,1);
 unsigned char hz[3]={0x80,0x25,0};
 libusb_control_transfer(h,0x22,1,0x100,0x82,hz,3,600);libusb_control_transfer(h,0x22,1,0x100,0x03,hz,3,600);
 for(int i=0;i<4;i++){struct libusb_transfer*t=libusb_alloc_transfer(NP);unsigned char*buf=malloc(24*NP);
  libusb_fill_iso_transfer(t,h,0x82,buf,24*NP,NP,icb,0,500);libusb_set_iso_packet_lengths(t,24);libusb_submit_transfer(t);}
 for(int i=0;i<4;i++){struct libusb_transfer*t=libusb_alloc_transfer(NP);unsigned char*buf=calloc(1,24*NP);
  libusb_fill_iso_transfer(t,h,0x03,buf,24*NP,NP,ocb,0,500);fill(t);libusb_submit_transfer(t);}
 struct timespec a,b;clock_gettime(CLOCK_MONOTONIC,&a);
 while(!stop){struct timeval tv={0,20000};libusb_handle_events_timeout(NULL,&tv);
  clock_gettime(CLOCK_MONOTONIC,&b);if(b.tv_sec-a.tv_sec+(b.tv_nsec-a.tv_nsec)*1e-9>seg*10+0.5)stop=1;}
 struct timeval tv={0,100000};libusb_handle_events_timeout(NULL,&tv);libusb_handle_events_timeout(NULL,&tv);
 printf("in_packets=%lu out_packets=%lu out_samples=%u\n",inpk,outpk,outsamp);
 libusb_set_interface_alt_setting(h,3,0);libusb_set_interface_alt_setting(h,4,0);
 libusb_release_interface(h,3);libusb_release_interface(h,4);libusb_close(h);libusb_exit(NULL);return 0;}
