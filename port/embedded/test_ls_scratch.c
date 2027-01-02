/* V.92 6.4.2: ensure reusable scratch cannot change the prefilter design.
 * Compile once with EMBEDDED_SHARED_LS_SCRATCH and once without; compare
 * all resulting coefficients and metrics (not just the nominal gain). */
#include "v92_prefilter.h"
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>

enum { N=1024 };
static double t[N+V92_PF_CH-1],r[N];
static uint32_t rng=0x5febb821;
static uint32_t next(void){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;return rng;}
int main(void)
{
    for(int trial=0;trial<8;trial++)
    {
        v92_pf_channel_t ch;
        v92_pf_design_t d;
        for(unsigned i=0;i<sizeof(t)/sizeof(*t);i++)
            t[i]=(int)(next()%4)*2-3;
        for(int i=0;i<N;i++)
            r[i]=t[i+V92_PF_CH_POST]+0.12*t[i+V92_PF_CH_POST-1]+
                 0.07*t[i+V92_PF_CH_POST+2]+((int)(next()%2001)-1000)*0.00001;
        if(!v92_pf_fit_channel(&ch,r,t,N,NULL)||
           !v92_pf_design(&d,&ch,16+trial,4+trial%3))return 1;
        printf("%d %d %d %.17g %.17g %.17g %.17g %.17g\n",
               trial,d.lw,d.delay,ch.fit_err2,ch.noise2,d.gain,d.snr_db,d.interference);
        for(int i=0;i<V92_PF_CH;i++)printf("%.17g ",ch.h[i]);
        for(int i=0;i<d.lw;i++)printf("%.17g ",d.w[i]);
        for(int i=0;i<d.lb;i++)printf("%.17g ",d.b[i]);
        puts("");
    }
    return 0;
}
