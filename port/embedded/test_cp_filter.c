/* V.90 9.4.1.1: verify the streaming CP direct mixer/FIR produces the same
 * float values as the old two-pass implementation, including NCO correction
 * boundaries, all taps, multiple phases/rates and short captures. */
#include "v90_cp_filter.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
enum{MAX=40000,H=27};
static int16_t input[MAX];
static float mixed_re[MAX],mixed_im[MAX],a_re[MAX],a_im[MAX],b_re[MAX],b_im[MAX];
static uint32_t rng=0xdeadbeef;
static uint32_t next(void){rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;return rng;}
static void batch(int n,const float *taps,float osc_re,float osc_im,float step_re,float step_im)
{
    for(int i=0;i<n;i++){
        float sample=input[i];
        float next_re;
        mixed_re[i]=sample*osc_re;
        mixed_im[i]=sample*osc_im;
        next_re=osc_re*step_re-osc_im*step_im;
        osc_im=osc_re*step_im+osc_im*step_re;
        osc_re=next_re;
        if((i&1023)==1023){
            float magnitude=hypotf(osc_re,osc_im);
            if(magnitude>0.0f){osc_re/=magnitude;osc_im/=magnitude;}
        }
    }
    for(int i=H;i<n-H;i++){
        float re=0.0f,im=0.0f;
        for(int tap=-H;tap<=H;tap++){
            re+=taps[tap+H]*mixed_re[i+tap];
            im+=taps[tap+H]*mixed_im[i+tap];
        }
        a_re[i]=re;a_im[i]=im;
    }
}
int main(void)
{
    static const int sizes[]={55,56,107,1023,1024,1025,2059,40000};
    float taps[2*H+1];unsigned long total=0;
    for(int k=0;k<MAX;k++)input[k]=(int16_t)next();
    for(int q=0;q<12;q++){
        float step=(q&1)?(float)(2.0*M_PI*1800/8000):(float)(2.0*M_PI*1600/8000);
        float phase=(float)(q*0.314159);
        for(int k=0;k<2*H+1;k++)taps[k]=(float)((int)(next()%2001)-1000)*0.0001f;
        for(unsigned k=0;k<sizeof(sizes)/sizeof(sizes[0]);k++){
            int n=sizes[k];
            memset(a_re,0,sizeof a_re);memset(a_im,0,sizeof a_im);
            memset(b_re,0,sizeof b_re);memset(b_im,0,sizeof b_im);
            batch(n,taps,cosf(phase),-sinf(phase),cosf(step),-sinf(step));
            v90_cp_filter_stream(input,n,taps,H,cosf(phase),-sinf(phase),
                                 cosf(step),-sinf(step),b_re,b_im);
            assert(!memcmp(a_re,b_re,n*sizeof(float)));
            assert(!memcmp(a_im,b_im,n*sizeof(float)));
            total+=n;
        }
    }
    printf("PASS: 96 CP filter cases, %lu complex samples bit-exact\n",total);
    return 0;
}
