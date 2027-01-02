/* V.92 8.3.1: compare every candidate and actual table-decode hit between
 * the dense and compact indices. Build twice and diff complete stdout. */
#include <assert.h>
#include <stdio.h>
#include "../../v92_anspcm_decode.c"

int main(void)
{
    anspcm_build_ref();
    unsigned refs=0;
    for(int cw=0;cw<256;cw++){
        printf("bucket %d %d:",cw,byte_ref_count[cw]);
        for(int i=0;i<byte_ref_count[cw];i++){
            anspcm_ref_entry_t e=anspcm_ref_get(cw,i);
            printf(" %u/%u/%u/%d",e.law,e.level,e.phase,e.lsb_toggled);
            refs++;
        }
        puts("");
    }
    printf("entries %u\n",refs);
    uint8_t buf[4700];
    for(int law=0;law<2;law++)
        for(int level=0;level<4;level++)
            for(int robbed=0;robbed<2;robbed++){
                for(int i=0;i<4700;i++){
                    if(i<23)buf[i]=0x55;
                    else {
                        buf[i]=v92_anspcm_codeword((v91_law_t)law,level,i-23+137);
                        if(robbed && i%6==3)buf[i]^=1;
                    }
                }
                v92_anspcm_table_hit_t hit={0};
                assert(v92_anspcm_table_decode(buf,sizeof buf,(v91_law_t)law,0,0,&hit));
                assert(hit.law==law && hit.level==level && hit.duration_symbols>4000);
                printf("hit %d/%d/%d: %d %d %d %d %d %d %d %d %d %d\n",
                    law,level,robbed,hit.start_sample,hit.duration_symbols,
                    hit.period_phase,hit.exact_matches,hit.robbed_bit_count,
                    hit.mismatches,hit.bit_matches,hit.total_bits,
                    hit.phase_reversals,hit.score);
            }
    memset(buf,0x55,sizeof buf);
    v92_anspcm_table_hit_t hit={0};
    assert(!v92_anspcm_table_decode(buf,sizeof buf,V91_LAW_ULAW,0,0,&hit));
    puts("PASS");
}
