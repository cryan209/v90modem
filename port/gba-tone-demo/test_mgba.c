/* Headless mGBA regression: emulated ARM instructions, timer/FIFO audio
 * and RAM counters, independently compare with the native DSP function. */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <mgba/flags.h>
#include <mgba/core/core.h>
#include <mgba/core/blip_buf.h>
#include "demo.h"
#include "protocol_fixture.h"
#define BASE 0x02000000u
#define AUDIO_RATE 32768
#ifdef GBA_DUPLEX
#define CHANNELS 2
#else
#define CHANNELS 1
#endif
static void put16(FILE *f,unsigned v) {
    fputc(v&255,f); fputc((v>>8)&255,f);
}
static void put32(FILE *f,unsigned v) {
    put16(f,v&65535); put16(f,v>>16);
}
static void header(FILE *f,unsigned n) {
    fwrite("RIFF",1,4,f); put32(f,36+n*2*CHANNELS); fwrite("WAVEfmt ",1,8,f);
    put32(f,16); put16(f,1); put16(f,CHANNELS); put32(f,AUDIO_RATE);
    put32(f,AUDIO_RATE*2*CHANNELS); put16(f,2*CHANNELS); put16(f,16); fwrite("data",1,4,f); put32(f,n*2*CHANNELS);
}
static unsigned read32(struct mCore *c,unsigned n) {return c->busRead32(c,BASE+4*n);}
int main(int argc,char **argv) {
    if(argc!=3) return 2;
    demo_t host; demo_reset(&host);
    uint32_t expected=2166136261u, count=0, peak=0;
    while(host.stage!=DONE) {
        int8_t x,y;demo_next(&host,&x,&y);
        expected=(expected^(uint8_t)x)*16777619u; count++;
        unsigned a=x<0?-x:x; if(a>peak)peak=a;
#ifdef GBA_DUPLEX
        expected=(expected^(uint8_t)y)*16777619u;
        a=y<0?-y:y;if(a>peak)peak=a;
#endif
    }
#ifdef GBA_DUPLEX
    char path[4096];
    if(snprintf(path,sizeof path,"%s.timeline.csv",argv[2])>=(int)sizeof path)return 8;
    FILE *timeline=fopen(path,"w");if(!timeline)return 8;
    fprintf(timeline,"lane,stage,start,end\n");
    call_lane_t *lanes[]={&host.caller,&host.answer};
    for(unsigned i=0;i<2;i++)
        for(unsigned j=0;j<lanes[i]->count;j++){
            call_event_t *e=&lanes[i]->e[j];
            fprintf(timeline,"%u,%u,%u,%u\n",i,e->stage,e->start,e->end);
        }
    fclose(timeline);
#endif
    struct mCore *core=mCoreFind(argv[1]);
    if(!core || !core->init(core)) return 3;
    mCoreInitConfig(core,"baud-test");
    core->opts.useBios=false; core->opts.skipBios=true;
    core->opts.sampleRate=AUDIO_RATE;
    color_t *video=calloc(240*160,sizeof(color_t)); if(!video)return 4;
    core->setVideoBuffer(core,video,240);
    if(!mCoreLoadFile(core,argv[1]))return 5;
    core->setAudioBufferSize(core,4096);
    core->reset(core);
    blip_t *left=core->getAudioChannel(core,0),*right=core->getAudioChannel(core,1);
    blip_set_rates(left,core->frequency(core),AUDIO_RATE);
    blip_set_rates(right,core->frequency(core),AUDIO_RATE);
    FILE *wav=fopen(argv[2],"wb+");if(!wav)return 6;
    header(wav,0);
    unsigned nb=0,audio_peak=0, stage=~0u;
    for(unsigned frame=0;frame<2400;frame++) {
        core->runFrame(core);
        short l[4096],r[4096];
        int n=blip_read_samples(left,l,4096,0);
        int m=blip_read_samples(right,r,4096,0);
        (void)m;
        for(int i=0;i<n;i++){
            int q=l[i]; unsigned a=q<0?-q:q; if(a>audio_peak)audio_peak=a;
            put16(wav,(uint16_t)q);
#ifdef GBA_DUPLEX
            if(n!=m)return 7;
            put16(wav,(uint16_t)r[i]);
            unsigned b=r[i]<0?-r[i]:r[i];if(b>audio_peak)audio_peak=b;
#endif
            nb++;
        }
        uint32_t current=read32(core,3);
        if(read32(core,0)==0x42415544 && current!=stage) {
            stage=current;
            printf("frame %u stage %u samples %u crc %08x deadline %u\n",
                   frame,stage,read32(core,1),read32(core,2),read32(core,4));
        }
        if(stage==DONE) break;
    }
    fseek(wav,0,SEEK_SET);header(wav,nb);fclose(wav);
    printf("host %u samples %08x peak %u; ARM %u samples %08x peak %u, deadline misses %u; audio %u samples peak %u\n",
           count,expected,peak,read32(core,1),read32(core,2),read32(core,6),read32(core,4),nb,audio_peak);
#ifndef GBA_BIS_ONLY
    printf("V.90 source %u DS0 codewords CRC %08x (expected %08x)\n",read32(core,7),read32(core,8),EXPECT_DS0_CRC);
    printf("Upstream RRC source %u symbols %08x (expected %u %08x)\n",read32(core,9),read32(core,10),EXPECT_UP_COUNT,EXPECT_UP_CRC);
#endif
#ifdef GBA_BIS_ONLY
    printf("V.8bis only: no V.90 symbols expected\n");
    int oracle_ok=read32(core,7)==0 && read32(core,9)==0;
#else
    int oracle_ok=read32(core,7)==EXPECT_DS0_COUNT && read32(core,8)==EXPECT_DS0_CRC && read32(core,9)==EXPECT_UP_COUNT && read32(core,10)==EXPECT_UP_CRC && read32(core,11)==EXPECT_DIL_CRC;
    printf("DIL codewords %u CRC %08x (expected %08x)\n",DIL_SAMPLES,read32(core,11),EXPECT_DIL_CRC);
#endif
#ifdef GBA_DUPLEX
    printf("Concurrent call samples %u (expected %u)\n",read32(core,12),host.overlap_samples);
    oracle_ok &= read32(core,12)==host.overlap_samples && host.overlap_samples>10000;
#endif
    int ok=oracle_ok && read32(core,0)==0x42415544 && read32(core,1)==count && read32(core,2)==expected &&
           read32(core,3)==DONE && read32(core,4)==0 && read32(core,6)==peak && audio_peak>100;
    /* Exercise the actual keypad controls, then repeat a complete call. */
    core->setKeys(core,1); core->runFrame(core); core->setKeys(core,0); core->runFrame(core);
    ok &= read32(core,5)==2 && read32(core,3)!=DONE;
    core->setKeys(core,2); core->runFrame(core); core->setKeys(core,0); core->runFrame(core);
    ok &= read32(core,3)==DONE && read32(core,1)<count;
    core->setKeys(core,1); core->runFrame(core); core->setKeys(core,0);
    for(unsigned i=0;i<2400 && read32(core,3)!=DONE;i++) {
        core->runFrame(core);
        short l[4096],r[4096];
        blip_read_samples(left,l,4096,0); blip_read_samples(right,r,4096,0);
    }
    ok &= read32(core,5)==3 && read32(core,1)==count && read32(core,2)==expected
       && read32(core,4)==0 && read32(core,3)==DONE
       && read32(core,7)==host.source_symbols && read32(core,8)==host.source_crc
       && read32(core,9)==host.up_symbols && read32(core,10)==host.up_crc
       && read32(core,11)==host.dil_crc;
    printf("A restart / B stop / full repeat: %s\n",ok?"PASS":"FAIL");
    core->deinit(core);free(video);
    return ok?0:1;
}
