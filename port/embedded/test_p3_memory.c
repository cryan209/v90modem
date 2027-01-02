/* V.34 11.3.1 / V.90 Phase 3: compare actual symbol decisions and segment
 * fields with the old generous result allocations. Build twice and diff. */
#include "../../p3_demod.c"
#include <assert.h>
static int16_t audio[6400];
static uint32_t rng=0x12345678;
static uint32_t next(void){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;return rng;}
static void output(const p3_result_t *r)
{
    assert(r);
    printf("%d %d\n",r->symbol_count,r->segment_count);
    for(int i=0;i<r->symbol_count;i++){
        const p3_symbol_t *s=&r->symbols[i];
        printf("%d %a %a %a %a %d %d %d %d\n",s->sample_index,s->re,s->im,
               s->magnitude,s->phase,s->quadrant,s->dibit,s->bit0,s->bit1);
    }
    for(int i=0;i<r->segment_count;i++){
        const unsigned char *bytes=(const unsigned char *)&r->segments[i];
        for(size_t j=0;j<sizeof(p3_segment_t);j++)printf("%02x",bytes[j]);
        puts("");
    }
}
int main(void)
{
    for(int which=0;which<3;which++){
        for(int i=0;i<6400;i++)
            audio[i]=which==0?(int16_t)next():which==1?(i%143<23?0:(int16_t)next()):
                         (int16_t)(12000*cos(2.0*M_PI*1920.0*i/8000.0));
        for(int b=3;b<=4;b++)for(int carrier=0;carrier<2;carrier++){
            p3_result_t *r=p3_demod_run_pp_trained(audio,6400,0,b,carrier,8000);
            output(r);p3_result_free(r);
        }
    }
    /* Force more than 32 segments, including one-sample silence gaps.
       Ensure growth preserves ordered segment contents. */
    p3_result_t *r=p3_alloc_trial(800,false);assert(r);
    r->symbol_count=400;
    for(int i=0;i<400;i++){
        p3_symbol_t *s=&r->symbols[i];
        s->sample_index=i*3;s->magnitude=(i%7==0)?0.0f:1.0f;
        s->re=s->magnitude;s->dibit=next()&3;s->quadrant=next()&3;
        s->bit0=next()&1;s->bit1=next()&1;
    }
    assert(p3_segment_symbols(r)>32);
    output(r);p3_result_free(r);
    puts("PASS");
}
