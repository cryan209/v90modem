/* V.92 8.7.1 / 9.6.1 compact B1u capture equivalence. Exercise the actual
 * equalizer's capture/read/refit entry points with the full row buffer as
 * oracle. Includes invalid samples that subsequently arrive or expire,
 * a ring wrap, repeated seed rows, multiple tap counts and a lost span. */
#include "v92_p3_eq.h"
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { M=1400, REF=576, T=V92_P3_EQ_MAX_TAPS };
static double full[M*(T+1)], samples[M+T-1], outputs[M];
static uint64_t valid[M];
static int offsets[M];
static v92_p3_eq_t a,b;
static double oa[M],ob[M],ref[REF];
static uint32_t rng=0x171aef20;
static uint32_t next(void){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;return rng;}
static void push(void)
{
    double x=((int)(next()%200001)-100000)/20000.0;
    v92_p3_eq_push(&a,x);
    v92_p3_eq_push(&b,x);
}
static void run(int taps,int scenario,int *solved)
{
    v92_p3_eq_config_t cfg;
    v92_p3_eq_default_config(&cfg);
    cfg.ntaps=taps;cfg.nfb=0;cfg.seed_symbols=128;cfg.timing=false;
    assert(v92_p3_eq_init(&a,&cfg));
    a.started=a.seeded=a.hold=true;
    a.start=128;
    a.k=cfg.seed_symbols-(scenario==1?5:0);
    a.zcount=cfg.seed_symbols+taps-1;
    a.taps[taps-1]=1.0;
    for(int k=0;k<cfg.seed_symbols+taps;k++)
        a.zseed[k]=(double)(k%17)/17.0;
    b=a;
    int total=(int)(a.start-taps/2+a.zcount)+V92_P3_EQ_INTERP_HALF+2;
    if(scenario==3)total+=V92_P3_EQ_HISTORY-100;
    for(int i=0;i<total;i++)push();
    v92_p3_eq_set_capture(&a,full,M);
    v92_p3_eq_set_compact_capture(&b,samples,outputs,valid,offsets,M);
    if(scenario==2)a.cap_delay=b.cap_delay=24;
    for(int k=0;k<M;k++)
    {
        while(!v92_p3_eq_step(&a))push();
        assert(v92_p3_eq_step(&b));
        assert(a.y_prev==b.y_prev);
        /* Captures the invalid future sample first, then allows it to arrive. */
        push();
    }
    assert(a.cap_count==M && b.cap_count==M && !b.cap_discontinuous);
    assert(v92_p3_eq_captured_outputs(&a,oa,M)==M);
    assert(v92_p3_eq_captured_outputs(&b,ob,M)==M);
    assert(!memcmp(oa,ob,sizeof oa));
    memcpy(ref,oa+(M-REF),sizeof ref);
    /* Verify every stored raw value with one-hot replay. */
    for(int j=0;j<taps;j++){
        memset(a.taps,0,sizeof a.taps);
        a.taps[j]=1.0;
        memcpy(b.taps,a.taps,sizeof a.taps);
        assert(v92_p3_eq_replay_capture(&a,0,oa,M)==M);
        assert(v92_p3_eq_replay_capture(&b,0,ob,M)==M);
        assert(!memcmp(oa,ob,sizeof oa));
    }
    int ia=-1,ib=-1;double ca=0,cb=0;
    double ra=v92_p3_eq_train_on_reference(&a,ref,REF,24,0.5,&ia,&ca);
    double rb=v92_p3_eq_train_on_reference(&b,ref,REF,24,0.5,&ib,&cb);
    assert(ra==rb && ia==ib && ca==cb && a.ref_outliers==b.ref_outliers);
    assert(!memcmp(a.taps,b.taps,sizeof a.taps));
    assert(!memcmp(a.taps_ff,b.taps_ff,sizeof a.taps_ff));
    if(ra>=0)(*solved)++;
    v92_p3_eq_set_capture(&b,NULL,0);
    assert(v92_p3_eq_captured_outputs(&b,ob,M)==0);
    assert(b.cap_count==0 && !b.cap_samples && !b.cap_outputs);
}
int main(void)
{
    int solved=0;
    for(int scenario=0;scenario<4;scenario++)
        for(int taps=7;taps<=T;taps+=14)
            run(taps,scenario,&solved);
    assert(solved>0);
    /* A reset/jump beyond the compact span must decline the solve while
     * preserving the original output stream for the ordinary B1u fallback. */
    v92_p3_eq_set_compact_capture(&b,samples,outputs,valid,offsets,M);
    b.started=b.seeded=true;b.hold=true;
    b.k=0;b.zcount=0;
    assert(v92_p3_eq_step(&b));
    b.start+=M+1; /* still in seed, so no receive-history lookup by step itself */
    assert(v92_p3_eq_step(&b));
    assert(b.cap_discontinuous);
    assert(v92_p3_eq_captured_outputs(&b,ob,M)==2);
    assert(v92_p3_eq_replay_capture(&b,0,ob,M)==0);
    printf("PASS: 20 captures / 28000 rows, every tap exact; %d reference solves\n",solved);
    return 0;
}
