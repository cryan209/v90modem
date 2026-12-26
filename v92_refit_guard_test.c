/* V.92 9.6/9.8: a noisy/rejected data-mode equaliser fit must not
 * re-time the last good solution. Independent synthetic PCM symbols;
 * this deliberately exercises the linear equaliser, not G.711 interop. */
#include "v92_p3_eq.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { LEAD=64, TRAIN=2040, WIN=4000, N=LEAD+TRAIN+4*WIN+128 };
static double input[N], desired[N];
static uint32_t rng, gpa;
static uint32_t rand32(void) { rng ^= rng<<13; rng ^= rng>>17; rng ^= rng<<5; return rng; }

static void waveform(unsigned seed)
{
    rng=seed; gpa=0;
    memset(input,0,sizeof(input));
    for (int i=0;i<N-LEAD;i++) {
        double x;
        if (i<TRAIN) {
            int b=1^((gpa>>4)&1)^((gpa>>22)&1);
            gpa=(gpa<<1)|(uint32_t)b;
            x=b?-1.0:1.0;
        } else {
            x=((int)(rand32()%64)*2-63)/37.0;
        }
        desired[i]=x;
        /* Clean linear channel with independent low level noise. */
        input[LEAD+i]=x+0.001*((int)(rand32()%2001)-1000)/1000.0;
    }
    /* A 20 ms burst, fairly late in the second refit, ruins its rows. */
    for (int i=LEAD+TRAIN+WIN+3400;i<LEAD+TRAIN+WIN+3560;i++)
        input[i]+=2.0*((int)(rand32()%2001)-1000)/1000.0;
}

static int advance(v92_p3_eq_t *eq, int end, int score_from)
{
    int wrong=0;
    while(eq->k<end) {
        if(!v92_p3_eq_step(eq)) {
            if(eq->written>=N) abort();
            v92_p3_eq_push(eq,input[eq->written]);
            continue;
        }
        int i=(int)eq->k-1;
        if(i>=score_from && fabs(eq->y-desired[i])>1.0/37.0) wrong++;
    }
    return wrong;
}

static int run(unsigned seed, int ff)
{
    static v92_p3_eq_t eq, control;
    v92_p3_eq_config_t cfg;
    double levels[32];
    waveform(seed);
    v92_p3_eq_default_config(&cfg);
    cfg.ntaps=7; cfg.nfb=ff?0:2;
    cfg.timing=false; cfg.mu=0.0; cfg.mu_dd=0.0;
    if(!v92_p3_eq_init(&eq,&cfg)) abort();
    for(int i=0;i<128;i++) v92_p3_eq_push(&eq,input[i]);
    if(!v92_p3_eq_start(&eq,LEAD)) abort();
    advance(&eq,TRAIN,TRAIN);
    for(int i=0;i<32;i++) levels[i]=(2*i+1)/37.0;
    v92_p3_eq_set_levels(&eq,levels,32);
    v92_p3_eq_hold(&eq,true);
    if(ff && !v92_p3_eq_drop_feedback(&eq)) abort();
    v92_p3_eq_refit(&eq,WIN);
    advance(&eq,TRAIN+WIN,TRAIN);
    if(eq.refits!=1 || eq.refit_base<=0) abort();
    /* The first independent accepted fit establishes a noise floor. */
    v92_p3_eq_t *clean=malloc(sizeof(*clean));
    if(!clean) abort();
    *clean=eq;
    /* Its clean counterpart must still update the clock when a fit
     * lands, rather than disabling adaptation everywhere. Replace only
     * the burst samples with their known clean levels. */
    for(int i=LEAD+TRAIN+WIN+3400;i<LEAD+TRAIN+WIN+3560;i++)
        input[i]=desired[i-LEAD];
    v92_p3_eq_track_frequency(clean,true);
    v92_p3_eq_refit(clean,WIN);
    advance(clean,TRAIN+2*WIN,TRAIN+WIN);
    printf("clean accepted=%d updates=%d clock=%+.6f ppm residual=%g base=%g\n",clean->refits,clean->tf_updates,clean->freq*1e6,clean->refit_resid,clean->refit_base);
    int clean_fail=clean->refits!=2 || clean->tf_updates!=1 || !isfinite(clean->freq);
    free(clean);
    waveform(seed);
    v92_p3_eq_track_frequency(&eq,true);
    control=eq;
    v92_p3_eq_track_frequency(&control,false);
    v92_p3_eq_refit(&eq,WIN);v92_p3_eq_refit(&control,WIN);
    advance(&eq,TRAIN+2*WIN,TRAIN+WIN);
    advance(&control,TRAIN+2*WIN,TRAIN+WIN);
    int rejects=eq.refits_rejected;
    double df=(eq.freq-control.freq)*1e6, dt=eq.tau-control.tau;
    int wrong=advance(&eq,TRAIN+3*WIN,TRAIN+2*WIN);
    int reference_wrong=advance(&control,TRAIN+3*WIN,TRAIN+2*WIN);
    printf("seed=%u ff=%d rejected=%d delta_ppm=%+.6f delta_tau=%+.6f subsequent_errors=%d control=%d\n",
           seed,ff,rejects,df,dt,wrong,reference_wrong);
    return clean_fail || rejects!=1 || fabs(df)>1e-9 || fabs(dt)>1e-9 || wrong!=0 || reference_wrong!=0 || eq.tf_updates!=0;
}
int main(void)
{
    int fail=0;
    for(unsigned s=1;s<=4;s++) for(int ff=0;ff<2;ff++) fail+=run(s,ff);
    printf("%d failing cases\n",fail);return !!fail;
}
