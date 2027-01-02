#ifndef PORT_V90_CP_FILTER_H
#define PORT_V90_CP_FILTER_H
#include <math.h>
#include <stdint.h>
/* V.90 9.4.1.1 direct CP receive front end. The NCO advances in precisely
 * the same order as the batch mixer, with amplitude correction every 1024
 * input samples. Delay FIR output by half a window while streaming the
 * mixer through a mirrored ring; no change to the accumulation order.
 * The caller zeroes the untouched first/last half samples, as with calloc.
 * The batch timing search may still access all filtered samples. */
static __inline__ void v90_cp_filter_stream(const int16_t *input,int n,
    const float *taps,int half,float osc_re,float osc_im,
    float step_re,float step_im,float *filtered_re,float *filtered_im)
{
    const int length=2*half+1;
    float mixed_re[2*length],mixed_im[2*length];
    int pos=0;
    for(int i=0;i<n;i++) {
        float sample=input[i];
        float re=sample*osc_re,im=sample*osc_im;
        mixed_re[pos]=mixed_re[pos+length]=re;
        mixed_im[pos]=mixed_im[pos+length]=im;
        if(++pos==length)pos=0;
        float next_re=osc_re*step_re-osc_im*step_im;
        osc_im=osc_re*step_im+osc_im*step_re;
        osc_re=next_re;
        if((i&1023)==1023) {
            float magnitude=hypotf(osc_re,osc_im);
            if(magnitude>0.0f) {
                osc_re/=magnitude;
                osc_im/=magnitude;
            }
        }
        if(i>=2*half) {
            float sum_re=0.0f,sum_im=0.0f;
            for(int tap=0;tap<length;tap++) {
                sum_re+=taps[tap]*mixed_re[pos+tap];
                sum_im+=taps[tap]*mixed_im[pos+tap];
            }
            filtered_re[i-half]=sum_re;
            filtered_im[i-half]=sum_im;
        }
    }
}
#endif
