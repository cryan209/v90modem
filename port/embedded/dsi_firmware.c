/* 16 MiB TWL-mode ARM9 endpoint. This is a mailbox-driven development
 * executable, not a bootable DS game card and not an analogue interface.
 * A future ARM7 frontend/host feeds byte-exact G.711 and DTE bytes. */
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "peer.h"
#include "platform.h"
#include "dsi_mailbox.h"
#define M (*(volatile dsi_mailbox_t *)DSI_MAILBOX_ADDRESS)
static uint8_t in[16384],out[16384];
static void fence(void){uint32_t z=0;__asm__ volatile("mcr p15,0,%0,c7,c10,4"::"r"(z):"memory");}
int embedded_platform_write(const void *p,size_t n){(void)p;return (int)n;}
void embedded_platform_exit(int status){M.exit_status=(uint32_t)status;fence();for(;;){}}
static void status(void){
    M.rate=embedded_rate();M.rx_rate=embedded_rx_rate();M.tx_rate=embedded_tx_rate();
    M.lapm=embedded_lapm();M.pcm=embedded_pcm_mode();M.heap_high=(uint32_t)embedded_heap_high();
}
void dsi_main(void){
    memset((void*)&M,0,sizeof M);fence();M.magic=DSI_MODEM_MAGIC;fence();
    unsigned initialized=0;
    for(;;){
        uint32_t seq=M.request;
        if(seq==M.done)continue;
        unsigned cmd=M.command,n=M.length;
        int result=-1;M.rx_bytes=0;
        if(cmd==DSI_INIT&&!initialized&&(M.mode==32||M.mode==34||M.mode==90||M.mode==91||M.mode==92)&&M.calling<=1){
            result=embedded_init((int)M.mode,(int)M.calling);initialized=result==0;
        }else if(initialized){
            if(cmd==DSI_PCM&&n&&n<=320){
                for(unsigned k=0;k<n;k++)in[k]=M.ingress[k];
                embedded_clock_advance(n);result=embedded_step(in,out,n);
                for(unsigned k=0;k<n;k++)M.egress[k]=out[k];
                M.rx_bytes=n;
            }else if(cmd==DSI_SEND&&n<=sizeof in){
                for(unsigned k=0;k<n;k++)in[k]=M.ingress[k];
                result=embedded_send(in,n);
            }else if(cmd==DSI_RECEIVE&&n<=sizeof out){
                result=embedded_received(out,n);
                if(result>=0){for(int k=0;k<result;k++)M.egress[k]=out[k];M.rx_bytes=(uint32_t)result;}
            }else if(cmd==DSI_QUERY)result=0;
            else if(cmd==DSI_CLOSE){embedded_destroy();initialized=0;result=0;}
        }
        status();M.result=result;fence();M.done=seq;fence();
    }
}
