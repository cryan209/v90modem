/* ecpost <rx.s16> <tx.s16> <out.s16>: run the bench's echo canceller (window
   48/480) over saved taps, so a call recorded before it can be replayed as the
   receiver heard it (APPLE_BENCH_REPLAY refuses APPLE_BENCH_EC=1).  Output is
   byte-identical to the live canceller's on baud-45k-post-ec-20261219.
   gcc -O2 -I. ecpost.c near_echo.o -o ecpost -lm -lpthread */
#include <stdio.h>
#include "near_echo.h"
int main(int c,char **v){if(c<4)return 2;FILE *r=fopen(v[1],"rb"),*t=fopen(v[2],"rb"),*o=fopen(v[3],"wb");if(!r||!t||!o)return 2;
 near_echo_t *e=near_echo_init(48,480,4800);int16_t b[400];int n=(int)fread(b,2,307,t);near_echo_tx(e,b,n);unsigned ph=0;
 for(;;){unsigned k=(ph+9600)/1000;ph=(ph+9600)%1000;int m=(int)fread(b,2,k,t);if(m>0)near_echo_tx(e,b,m);
  m=(int)fread(b,2,k,r);if(m<=0)break;near_echo_rx(e,b,m);fwrite(b,2,m,o);}
 printf("fits %d rms echo %.1f\n",near_echo_solved(e),near_echo_rms_echo(e));return 0;}
