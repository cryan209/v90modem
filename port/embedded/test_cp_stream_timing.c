/* V.90 9.4.1.1 and 9.6: recorded Courier CP/E and perturbed windows.
 * Compare the real direct decoder's exact CRC result and timing metadata
 * before/after removing its waveform and per-bit timestamp arrays. */
#define EMBEDDED_COMPACT_CP_FILTER 1
#define EMBEDDED_STREAM_CP_TIMING 1
#include "../../v90_cp_live.c"
#include <spandsp.h>
#include <assert.h>
static int16_t source[2350], work[2600];
int main(int argc,char **argv)
{
    const char *path=argc>1?argv[1]:"reference-data/courier-v90-reneg/cp-e.g711";
    FILE *f=fopen(path,"rb");assert(f);
    for(int i=0;i<2350;i++){int c=fgetc(f);assert(c!=EOF);source[i]=ulaw_to_linear((uint8_t)c);}
    assert(fgetc(f)==EOF);fclose(f);
    unsigned trials=0,hits=0,e_hits=0;
    const float carrier[2]={1828.571428571f,1920.0f};
    for(int shift=0;shift<=7;shift++)for(int origin=0;origin<=2;origin++)
        for(int noise=0;noise<=1;noise++){
            memset(work,0,sizeof work);
            for(int i=0;i<2350;i++)
                work[shift+i]=(int16_t)(source[i]+(noise?((i*17)%11-5):0));
            for(int pick=0;pick<2;pick++){
                vpcm_cp_diag_t a={0},b={0};
                v90_cp_live_meta_t ap={0},bp={0};
                bool x=v90_cp_live_direct_recover(work,0,2350+shift,carrier[pick],
                    2.5f,1,false,&a,&ap,pick,origin*8000);
                bool y=v90_cp_live_stream_recover(work,0,2350+shift,carrier[pick],
                    2.5f,1,false,&b,&bp,pick,origin*8000);
                assert(x==y);trials++;
                if(x){
                    assert(a.valid && b.valid && a.nbits==b.nbits
                           && a.crc_remainder==b.crc_remainder);
                    assert(!memcmp(&a.frame,&b.frame,sizeof a.frame));
                    assert(!memcmp(a.bits,b.bits,(size_t)a.nbits));
                    assert(ap.frame_sample==bp.frame_sample && ap.last_sample==bp.last_sample
                           && ap.e_sample==bp.e_sample && ap.timing_index==bp.timing_index
                           && ap.map_index==bp.map_index && ap.bit_order==bp.bit_order
                           && ap.voted_frames==bp.voted_frames && ap.agreement_pct==bp.agreement_pct);
                    hits++;e_hits+=ap.e_sample>=0;
                }
            }
        }
    assert(hits>0 && e_hits>0);
    memset(work,0,sizeof work);
    vpcm_cp_diag_t a={0},b={0};
    v90_cp_live_meta_t ap={0},bp={0};
    assert(!v90_cp_live_direct_recover(work,0,2350,1920.0f,2.5f,1,false,&a,&ap,1,0));
    assert(!v90_cp_live_stream_recover(work,0,2350,1920.0f,2.5f,1,false,&b,&bp,1,0));
    printf("PASS %u direct trials; %u identical valid hits, %u adjacent E detections\n",trials,hits,e_hits);
}
