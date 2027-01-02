/* Randomized bit-exact V.90 fixed-point cache test (V.90 9.4.2.5).
 * Unlike a clean loopback, exercises stale windows, full-history expiry,
 * negative fractions, wraparound, BFP shifts and cache-boundary crossing. */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "v34_fixed.h"
enum { RAW=131072, CACHE=1024 };
typedef struct { float re, im; } pair_t;
static pair_t raw[RAW];
static v34_fx_complex_t full[RAW], cache[CACHE];
static uint32_t rng=0x99ef7821;
static uint32_t next(void) {rng^=rng<<13; rng^=rng>>17; rng^=rng<<5; return rng;}
typedef struct { int64_t count; int shift; } history_t;
static v34_fx_complex_t history_read(const void *ctx,int64_t i)
{
    const history_t *h=ctx;
    v34_fx_complex_t q={0,0};
    if (i>=0 && i<h->count && i>=h->count-RAW)
    {
        pair_t v=raw[i&(RAW-1)];
        q.re=v34_fx_from_float(v.re,h->shift);
        q.im=v34_fx_from_float(v.im,h->shift);
    }
    return q;
}
int main(void)
{
    history_t h;
    int tested=0;
    for(int k=0;k<RAW;k++)
    {
        raw[k].re=((int)(next()%200001)-100000)/128.0f;
        raw[k].im=((int)(next()%200001)-100000)/128.0f;
    }
    for(int epoch=0;epoch<24;epoch++)
    {
        h.count=epoch<4?epoch*344+1:((int64_t)epoch+40000)*RAW+13;
        h.shift=8+epoch%11;
        for(int k=0;k<RAW;k++)
        {
            int64_t idx=h.count-1-k;
            full[idx&(RAW-1)]=history_read(&h,idx);
            if(k<CACHE)cache[idx&(CACHE-1)]=full[idx&(RAW-1)];
        }
        for(int t=0;t<4096;t++)
        {
            int64_t index;
            switch(t%5)
            {
                case 0:index=h.count-(int64_t)(next()%RAW);break;
                case 1:index=h.count-CACHE+(int)(next()%160)-80;break;
                case 2:index=h.count-RAW+(int)(next()%160)-80;break;
                case 3:index=h.count+(int)(next()%160)-80;break;
                default:index=(int)(next()%160)-80;break;
            }
            int n=1+(int)(next()%41),conj=next()&1;
            int32_t f=(int32_t)(next()%393217)-196608;
            v34_fx_complex_t a[41],b[41];
            v34_fx_ring_window(a,full,index,f,h.count,RAW,RAW-1,n,conj);
            v34_fx_cached_window(b,cache,index,f,h.count,CACHE,n,conj,history_read,&h);
            if(memcmp(a,b,n*sizeof(*a)))
            {fprintf(stderr,"Mismatch epoch=%d index=%lld frac=%ld n=%d\n",epoch,(long long)index,(long)f,n);return 1;}
            tested++;
        }
    }
    printf("PASS: %d exact cache windows\n",tested);
    return 0;
}
