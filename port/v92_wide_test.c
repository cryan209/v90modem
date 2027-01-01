/* Portable V.92 modulus coding regression. Exercise the production encoder
 * and decoder, independently compare wide operations to compiler uint128
 * where available, and retain an architecture-independent stream checksum. */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "../v92_upstream_data.h"
#include "v90_wide.h"

static uint32_t rng=UINT32_C(0x8d243f19);
static uint32_t next(void)
{
    rng^=rng<<13; rng^=rng>>17; rng^=rng<<5;
    return rng;
}
static uint32_t checksum=UINT32_C(2166136261);
static void hash(uint32_t b) { checksum=(checksum^b)*UINT32_C(16777619); }

#if defined(__SIZEOF_INT128__)
static __uint128_t native_value(v90_wide_t a)
{
    __uint128_t result=0;
    for (int i=0;i<128;i++)
        if (wide_bit(a,i)) result|=(__uint128_t)1<<i;
    return result;
}
#endif
static int arithmetic(void)
{
    for (int trial=0;trial<10000;trial++) {
        v90_wide_t a=wide_u32(0),b=wide_u32(0);
        for (unsigned i=0;i<128;i++) {
            if (next()&1) a=wide_add(a,wide_pow2(i));
            if (next()&1) b=wide_add(b,wide_pow2(i));
        }
        unsigned d=2+next()%254;
        v90_wide_t q=a;
        unsigned r=wide_div(&q,d);
        v90_wide_t prod=wide_mul(a,d), sum=wide_add(a,b),
                   sub=wide_sub(a,b),half=wide_half(a);
        if (r>=d || !wide_zero(wide_sub(a,wide_add(wide_mul(q,d),wide_u32(r)))))
            return 1;
#if defined(__SIZEOF_INT128__)
        __uint128_t x=native_value(a), y=native_value(b);
        if (native_value(q)!=x/d || r!=x%d || native_value(prod)!=x*d
            || native_value(sum)!=x+y || native_value(sub)!=x-y
            || native_value(half)!=(x>>1) || wide_lt(a,b)!=(x<y))
            return 2;
#endif
        hash(r); hash(wide_lt(a,b));
        for (unsigned i=0;i<128;i++) {
            hash(wide_bit(q,i)); hash(wide_bit(prod,i)); hash(wide_bit(sum,i));
            hash(wide_bit(sub,i)); hash(wide_bit(half,i));
        }
    }
    return 0;
}
int main(void)
{
    int e=arithmetic(),frames=0,bits=0;
    if (e) return e;
    for (int drn=1;drn<=19;drn++) {
        int k=v92_upstream_bits_per_frame(drn);
        for (int kind=0;kind<3;kind++) {
            v92_upstream_profile_t p={0};
            p.drn=(uint8_t)drn;
            for (int i=0;i<12;i++) {
                unsigned n=(unsigned)(k/12+(i<k%12));
                p.moduli[i]=(uint8_t)(kind==0 ? 1u<<n :
                                     kind==1 ? 64+next()%192 : 255);
            }
            if (!v92_upstream_profile_validate(&p)) return 3;
            if (kind==0) {
                v92_upstream_profile_t bad=p;
                --bad.moduli[0];
                if (v92_upstream_profile_validate(&bad)) return 4;
            }
            v92_upstream_tx_state_t tx={0};
            v92_upstream_rx_state_t rx={0};
            for (int n=0;n<512;n++) {
                uint8_t input[72],out[72],ki[12];
                for (int i=0;i<k;i++) input[i]=(uint8_t)(n==0 ? 0 : n==1 ? 1 : next()&1);
                if (!v92_upstream_encode_frame(&tx,&p,input,k,ki)
                    || !v92_upstream_decode_frame(&rx,&p,ki,out,k)
                    || memcmp(input,out,(size_t)k)
                    || tx.previous_differential_sign!=rx.previous_differential_sign)
                    return 5;
                for (int i=0;i<12;i++) hash(ki[i]);
                hash((uint32_t)tx.previous_differential_sign);
                frames++; bits+=k;
                /* Invalid digit: no state mutation. */
                v92_upstream_rx_state_t before=rx;
                ki[0]=p.moduli[0];
                if (v92_upstream_decode_frame(&rx,&p,ki,out,k)
                    || memcmp(&rx,&before,sizeof rx)) return 6;
            }
        }
    }
    printf("10000 wide arithmetic cases, %d V.92 frames, %d bits, checksum %08x\n",frames,bits,checksum);
    return checksum != UINT32_C(0x1cb68ded);
}
