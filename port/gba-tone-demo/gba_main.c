#include <stdint.h>
#include "demo.h"
#include "font5x7.h"
#include "protocol_fixture.h"
#define REG16(a) (*(volatile uint16_t *)(a))
#define REG32(a) (*(volatile uint32_t *)(a))
#define DISPCNT REG16(0x04000000)
#define SOUND_H REG16(0x04000082)
#define SOUND_X REG16(0x04000084)
#define SOUND_BIAS REG16(0x04000088)
#define FIFO_A REG32(0x040000a0)
#define FIFO_B REG32(0x040000a4)
#define TM0D REG16(0x04000100)
#define TM0C REG16(0x04000102)
#define TM1D REG16(0x04000104)
#define TM1C REG16(0x04000106)
#define KEYINPUT REG16(0x04000130)
#define IF REG16(0x04000202)
#define IME REG16(0x04000208)
#define TIMER1_BIT 0x10
#define PAL ((volatile uint16_t *)0x05000000)
#define VRAM ((volatile uint16_t *)0x06000000)
#define RGB(r,g,b) ((uint16_t)((r)|((g)<<5)|((b)<<10)))
#define MUTED RGB(9,13,15)
#define ACTIVE RGB(6,31,22)
#define FINISHED RGB(12,23,18)
typedef struct {
    uint32_t magic, produced, crc, stage, deadline_misses, repeats, peak;
    uint32_t source_symbols, source_crc, up_symbols, up_crc, dil_crc, overlap;
} debug_t;
#define DEBUG (*(volatile debug_t *)0x02000000)
static demo_t tones;
static void pixel(int x,int y,unsigned c)
{
    if((unsigned)x>=240 || (unsigned)y>=160) return;
    volatile uint16_t *p=VRAM+y*120+x/2;
    uint16_t old=*p;
    *p=(uint16_t)((x&1)?((old&255)|(c<<8)):((old&0xff00)|c));
}
static void text(int x,int y,const char *s,unsigned c,int scale)
{
    for(;*s;s++,x+=6*scale) {
        unsigned i=(unsigned char)*s;
        if(i<32 || i>90) continue;
        for(int col=0;col<5;col++)
            for(int row=0;row<7;row++)
                if(font5x7[i-32][col]&(1u<<row))
                    for(int dy=0;dy<scale;dy++)
                        for(int dx=0;dx<scale;dx++)
                            pixel(x+col*scale+dx,y+row*scale+dy,c);
    }
}
static void draw(void)
{
    DISPCNT=0x0404; REG16(0x04000020)=0x100; REG16(0x04000026)=0x100;
    for(unsigned i=0;i<240*160/2;i++) VRAM[i]=0;
    PAL[0]=RGB(1,3,5); PAL[1]=RGB(18,31,25); PAL[2]=RGB(13,20,23);
    PAL[3]=RGB(31,23,8);
    text(12,8,"BAUD MODEM",1,2);
#ifdef GBA_BIS_ONLY
    text(12,28,"V.8BIS / MRE ESR MS ACK1",2,1);
#else
    text(12,28,DIL_NAME,2,1);
#endif
#ifdef GBA_DUPLEX
    text(12,40,"CALLER L / ANSWER R - SCRIPTED",3,1);
#else
    text(12,40,"SCRIPTED LINE - NO REAL CONNECTION",3,1);
#endif
    static const char *const groups[]={
#ifdef GBA_BIS_ONLY
        "WAIT","MRE","GAP","ESR","MS V.21H","GAP","ACK V.21L","COMPLETE"
#else
        "DIAL / V.8","INFO / PROBE","UPSTREAM PH3","DOWNSTREAM PH3",
        "DIL","PHASE 4","DATA","COMPLETE"
#endif
    };
    for(unsigned i=0;i<8;i++) {
        int x=i<4?12:128;
        int y=53+14*(int)(i<4?i:i-4);
        PAL[10+i]=MUTED;text(x,y,groups[i],10+i,1);
    }
    text(12,116,"SIGNAL PROGRESS",2,1);
    for(unsigned i=0;i<STAGES;i++) {
        PAL[32+i]=MUTED;
#ifdef GBA_BIS_ONLY
        if(i<BIS_WAIT)continue;
        unsigned j=i-BIS_WAIT;
        for(int y=127;y<135;y++)for(int x=12+(int)j*24;x<32+(int)j*24;x++)
            pixel(x,y,32+i);
#else
        for(int y=127;y<135;y++)for(int x=12+(int)i*4;x<15+(int)i*4;x++)
            pixel(x,y,32+i);
#endif
    }
    text(12,144,"A RESTART    B STOP",2,1);
}
static void status(unsigned stage)
{
#ifdef GBA_BIS_ONLY
    unsigned group=stage>=BIS_END?7:stage-BIS_WAIT;
#else
    unsigned group=(stage<=CJ||stage==CI)?0:stage<=INFO_A1?1:stage<=UP_JA?2:
                   stage<=UP_SBAR2?3:stage<=UP_SBAR3?4:stage<=B1D?5:(stage==DATA||stage==UP_DATA)?6:7;
#endif
    for(unsigned i=0;i<8;i++)PAL[10+i]=i==group?ACTIVE:i<group?FINISHED:MUTED;
    for(unsigned i=0;i<STAGES;i++)PAL[32+i]=i==stage?ACTIVE:i<stage?FINISHED:MUTED;
    DEBUG.stage=stage;
}
static void reset(void)
{
    demo_reset(&tones);
    DEBUG.produced=0; DEBUG.crc=UINT32_C(2166136261);
    DEBUG.peak=0; DEBUG.deadline_misses=0; DEBUG.repeats++;
    DEBUG.source_symbols=0; DEBUG.source_crc=tones.source_crc;
    DEBUG.up_symbols=0;DEBUG.up_crc=tones.up_crc;DEBUG.dil_crc=tones.dil_crc;DEBUG.overlap=0;
    status(tones.stage);
}
void gba_main(void)
{
    IME=0; TM0C=0; TM1C=0;
    DEBUG.magic=UINT32_C(0x42415544); DEBUG.repeats=0;
    draw(); reset();
    SOUND_X=0x80; SOUND_BIAS=0x200;
    /* Direct Sound A, both speakers, full volume, timer 0, FIFO reset. */
#ifdef GBA_DUPLEX
    /* FIFO A = caller (left), FIFO B = answerer (right), both timer 0. */
    SOUND_H=0x9a0c;
    FIFO_B=0; FIFO_B=0; FIFO_B=0; FIFO_B=0;
#else
    SOUND_H=0x0b04;
#endif
    FIFO_A=0; FIFO_A=0; FIFO_A=0; FIFO_A=0;
    /* 16.777216 MHz / 2048 = 8192 Hz; timer 1 cascades every four samples.
     * IRQ flag is polled with IME disabled; one packed word per tick.
     * The FIFO's initial 16 zero samples are the only queued audio. */
    IF=TIMER1_BIT;
    TM0D=(uint16_t)-2048; TM1D=(uint16_t)-4; TM1C=0xc4; TM0C=0x80;
    unsigned previous_keys=0;
    for(;;) {
        while(!(IF&TIMER1_BIT)) {}
        IF=TIMER1_BIT;
        uint32_t word=0;
#ifdef GBA_DUPLEX
        uint32_t word_b=0;
#endif
        for(unsigned k=0;k<4;k++) {
            int8_t x=0,y=0;
            if(tones.stage!=DONE) {
                demo_next(&tones,&x,&y);
                DEBUG.crc=(DEBUG.crc^(uint8_t)x)*UINT32_C(16777619);
#ifdef GBA_DUPLEX
                DEBUG.crc=(DEBUG.crc^(uint8_t)y)*UINT32_C(16777619);
#endif
                DEBUG.produced++;
                unsigned peak=(unsigned)(x<0?-(int)x:x);
                if(peak>DEBUG.peak) DEBUG.peak=peak;
#ifdef GBA_DUPLEX
                peak=(unsigned)(y<0?-(int)y:y);
                if(peak>DEBUG.peak)DEBUG.peak=peak;
#endif
            }
            word|=(uint32_t)(uint8_t)x<<(8*k);
#ifdef GBA_DUPLEX
            word_b|=(uint32_t)(uint8_t)y<<(8*k);
#endif
        }
        FIFO_A=word;
#ifdef GBA_DUPLEX
        FIFO_B=word_b;DEBUG.overlap=tones.overlap_samples;
#endif
        DEBUG.source_symbols=tones.source_symbols; DEBUG.source_crc=tones.source_crc;
        DEBUG.up_symbols=tones.up_symbols;DEBUG.up_crc=tones.up_crc;DEBUG.dil_crc=tones.dil_crc;
        if(tones.stage!=DEBUG.stage) status(tones.stage);
        unsigned keys=(~KEYINPUT)&3;
        if((keys&1) && !(previous_keys&1)) reset();
        if((keys&2) && !(previous_keys&2)) { tones.stage=DONE; status(DONE); }
        previous_keys=keys;
        if(IF&TIMER1_BIT) DEBUG.deadline_misses++;
    }
}
