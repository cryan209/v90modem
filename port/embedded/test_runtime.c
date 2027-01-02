/* Test-only Linux EABI pipe transport for the freestanding newlib core.
 * No host libc or POSIX modem stack is linked. The DS port will replace this
 * transport with hardware PCM and DTE callbacks, not emulate Linux syscalls. */
#include <stdint.h>
#include <stddef.h>
#include <errno.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <stdlib.h>
#include <string.h>
#include <malloc.h>
#include <time.h>
#include <unistd.h>
#include <dirent.h>
#include "peer.h"
#include "platform.h"


int syscall3(int nr,int a,uintptr_t b,size_t c){
    register int r7 __asm__("r7")=nr;
    register int r0 __asm__("r0")=a;
    register uintptr_t r1 __asm__("r1")=b;
    register size_t r2 __asm__("r2")=c;
    __asm__ volatile("svc #0":"+r"(r0):"r"(r7),"r"(r1),"r"(r2):"memory");
    return r0;
}
int embedded_platform_write(const void *p,size_t n){return syscall3(4,2,(uintptr_t)p,n);}
void embedded_platform_exit(int status){syscall3(1,status,0,0);for(;;){}}
static int raw_read(void *p,unsigned n){return syscall3(3,0,(uintptr_t)p,n);}
static int raw_write(const void *p,unsigned n){return syscall3(4,1,(uintptr_t)p,n);}
static int get(void *p,unsigned n){unsigned char *q=p;while(n){int r=raw_read(q,n);if(r<=0)return 0;q+=r;n-=r;}return 1;}
static int put(const void *p,unsigned n){const unsigned char *q=p;while(n){int r=raw_write(q,n);if(r<=0)return 0;q+=r;n-=r;}return 1;}
int main(int argc,char **argv){
    int calling=argc>1&&argv[1][0]=='c',mode=argc>2?atoi(argv[2]):90;
    /* Linux pipe test only: newlib has no crt environment initialisation. */
    for(int i=3;i<argc;i++){
        char *sep=strchr(argv[i],'=');
        if(!sep||sep==argv[i])return 1;
        *sep=0;
        if(setenv(argv[i],sep+1,1))return 1;
    }
    embedded_init(mode,calling);
    uint8_t in[16384],out[16384],header[4];
    for(;;){
        if(!get(header,4))break;
        unsigned n=header[2]|header[3]<<8;
        if(n>sizeof in)break;
        if(header[0]==1){
            if(!n||n>320||!get(in,n))break;
            embedded_clock_advance(n);embedded_step(in,out,n);
            if(!put(out,n))break;
        }else if(header[0]==2){
            if(!get(in,n))break;
            int r=embedded_send(in,n);if(!put(&r,4))break;
        }else if(header[0]==3){
            int k=embedded_received(out,sizeof out);
            uint32_t info[]={embedded_rate(),embedded_rx_rate(),embedded_tx_rate(),k,embedded_heap_high(),embedded_lapm(),embedded_pcm_mode()};
            if(!put(info,sizeof info)||!put(out,k))break;
        }else if(header[0]==5&&(n==32||n==34||n==90||n==91||n==92)) {
            /* Switch modes in the same process and same arena. The working
             * set must be reclaimed on close, not just hidden in the heap. */
            uint32_t live[3];
            live[0]=(uint32_t)mallinfo().uordblks;
            embedded_destroy();
            live[1]=(uint32_t)mallinfo().uordblks;
            embedded_init((int)n,calling);
            live[2]=(uint32_t)mallinfo().uordblks;
            if(!put(live,sizeof live))break;
        }else if(header[0]==4)break;
        else break;
    }
    embedded_destroy();return 0;
}
