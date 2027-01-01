/* Exact unsigned arithmetic for V.92 §6.4.1. Twelve uint8_t moduli
 * need at most 96 bits; use 128 bits to preserve the native arithmetic
 * (including wrap in the damaged-frame recovery path). ARMv5 has no
 * compiler __int128 type. Keep the native fast path where available. */
#ifndef V90_WIDE_H
#define V90_WIDE_H
#include <stdbool.h>
#include <stdint.h>

#if defined(__SIZEOF_INT128__) && !defined(V90_WIDE_FORCE_PORTABLE)
typedef __uint128_t v90_wide_t;
static inline v90_wide_t wide_u32(uint32_t n) { return n; }
static inline v90_wide_t wide_add(v90_wide_t a,v90_wide_t b) { return a+b; }
static inline v90_wide_t wide_sub(v90_wide_t a,v90_wide_t b) { return a-b; }
static inline v90_wide_t wide_mul(v90_wide_t a,uint32_t b) { return a*b; }
static inline v90_wide_t wide_half(v90_wide_t a) { return a >> 1; }
static inline bool wide_lt(v90_wide_t a,v90_wide_t b) { return a<b; }
static inline unsigned wide_bit(v90_wide_t a,unsigned i) { return (unsigned)((a>>i)&1); }
static inline v90_wide_t wide_pow2(unsigned i) { return (v90_wide_t)1<<i; }
static inline unsigned wide_div(v90_wide_t *a,unsigned d)
{
    unsigned r=(unsigned)(*a%d);
    *a/=d;
    return r;
}
#else
typedef struct { uint32_t w[4]; } v90_wide_t;
static inline v90_wide_t wide_u32(uint32_t n) { return (v90_wide_t){{n,0,0,0}}; }
static inline v90_wide_t wide_add(v90_wide_t a,v90_wide_t b)
{
    uint64_t carry=0;
    for (unsigned i=0;i<4;i++) {
        carry+=(uint64_t)a.w[i]+b.w[i];
        a.w[i]=(uint32_t)carry;
        carry>>=32;
    }
    return a;
}
static inline v90_wide_t wide_sub(v90_wide_t a,v90_wide_t b)
{
    uint64_t borrow=0;
    for (unsigned i=0;i<4;i++) {
        uint64_t sub=(uint64_t)b.w[i]+borrow;
        borrow=(uint64_t)a.w[i]<sub;
        a.w[i]-=(uint32_t)sub;
    }
    return a;
}
static inline v90_wide_t wide_mul(v90_wide_t a,uint32_t b)
{
    uint64_t carry=0;
    for (unsigned i=0;i<4;i++) {
        carry+=(uint64_t)a.w[i]*b;
        a.w[i]=(uint32_t)carry;
        carry>>=32;
    }
    return a;
}
static inline v90_wide_t wide_half(v90_wide_t a)
{
    for (unsigned i=0;i<3;i++) a.w[i]=(a.w[i]>>1)|(a.w[i+1]<<31);
    a.w[3]>>=1;
    return a;
}
static inline bool wide_lt(v90_wide_t a,v90_wide_t b)
{
    for (int i=3;i>=0;i--) if (a.w[i]!=b.w[i]) return a.w[i]<b.w[i];
    return false;
}
static inline unsigned wide_bit(v90_wide_t a,unsigned i) { return (a.w[i/32]>>(i%32))&1u; }
static inline v90_wide_t wide_pow2(unsigned i)
{
    v90_wide_t a=wide_u32(0);
    a.w[i/32]=UINT32_C(1)<<(i%32);
    return a;
}
/* Moduli are uint8_t. Division of 16-bit digits needs only a 24-bit
 * numerator, avoiding a software 64-bit divide on ARM9. */
static inline unsigned wide_div(v90_wide_t *a,unsigned d)
{
    uint32_t r=0;
    for (int i=3;i>=0;i--) {
        uint32_t hi=(r<<16)|(a->w[i]>>16);
        uint32_t q=hi/d;
        r=hi%d;
        uint32_t lo=(r<<16)|(a->w[i]&UINT32_C(0xffff));
        a->w[i]=(q<<16)|(lo/d);
        r=lo%d;
    }
    return r;
}
#endif
static inline bool wide_zero(v90_wide_t a) { return wide_lt(a,wide_u32(1)); }
static inline v90_wide_t wide_complement(v90_wide_t product,v90_wide_t r)
{
    return wide_sub(wide_sub(product,wide_u32(1)),r);
}
static inline bool wide_sign(v90_wide_t product,v90_wide_t r)
{
    return wide_lt(wide_half(wide_sub(product,wide_u32(1))),r);
}
#endif
