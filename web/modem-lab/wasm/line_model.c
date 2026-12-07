#include <math.h>
#include <string.h>
#include "line_model.h"

/* Synthetic analogue receive channel, never a decode/re-encode of the DS0.
 * The fractional clock experiment keeps the caller's sample accounting: a
 * bounded, causal 65-tap sinc reads waveform history at an offset clock.
 * Its window, noise reference and 128-sample lookback are lab model choices,
 * not ITU modem constants. The caller decides where it runs (line_model.h). */
static double line_gain=1, line_noise, line_ratio=1, line_position=-128;
static uint32_t line_random=1234;
static int16_t line_history[4096], line_last[320];
static int64_t line_written;
static unsigned line_clipped;
static float line_taps[1024][65];
static int line_taps_ready;
int line_model_config(double noise_db, double loss_db, double ppm, unsigned seed, int lookback) {
    if(!isfinite(noise_db)||!isfinite(loss_db)||!isfinite(ppm)
       ||(noise_db!=0 && (noise_db<10 || noise_db>80))
       ||loss_db<0 || loss_db>30 || fabs(ppm)>100) return -1;
    line_gain=pow(10,-loss_db/20);line_noise=noise_db?2500*pow(10,-noise_db/20):0;
    line_ratio=1+ppm*1e-6;line_position=-lookback;line_written=0;line_random=seed;
    line_clipped=0;memset(line_history,0,sizeof line_history);memset(line_last,0,sizeof line_last);
    if(ppm && !line_taps_ready){
        for(int p=0;p<1024;p++){
            double sum=0;
            for(int k=-32;k<=32;k++){
                double x=k-p/1024.0;
                double sinc=fabs(x)<1e-12?1:sin(3.141592653589793*x)/(3.141592653589793*x);
                double window=.42+.5*cos(3.141592653589793*x/32)+.08*cos(2*3.141592653589793*x/32);
                line_taps[p][k+32]=(float)(fabs(x)<=32?sinc*window:0);sum+=line_taps[p][k+32];
            }
            for(int k=0;k<65;k++)line_taps[p][k]/=(float)sum;
        }
        line_taps_ready=1;
    }
    return 0;
}
static double line_gaussian(void){
    double sum=0;
    for(int i=0;i<12;i++){
        line_random=1664525u*line_random+1013904223u;
        sum+=(double)(line_random>>8)/16777216.0-.5;
    }
    return sum;
}
void line_model_apply(int16_t *samples, int count, int active){
    for(int i=0;i<count;i++){
        double value=samples[i];
        if(active){
            if(line_ratio!=1){
                line_history[line_written++ & 4095]=samples[i];
                int64_t centre=(int64_t)floor(line_position);
                int phase=(int)((line_position-centre)*1024);value=0;
                for(int k=-32;k<=32;k++){
                    int64_t at=centre+k;
                    if(at>=0 && at<line_written && line_written-at<=4096)
                        value+=line_history[at & 4095]*line_taps[phase][k+32];
                }
                line_position+=line_ratio;
            }
            value*=line_gain;
            if(line_noise)value+=line_noise*line_gaussian();
            if(value>32767){value=32767;line_clipped++;}
            if(value<-32768){value=-32768;line_clipped++;}
            samples[i]=(int16_t)lrint(value);
        }
        if(i<320)line_last[i]=samples[i];
    }
}
int16_t *line_model_last(void){return line_last;}
unsigned line_model_clipped(void){return line_clipped;}
