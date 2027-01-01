/* V.34 expanded 4D mapper and soft-decision 16/32/64-state receiver. */
#include <stddef.h>
#include "v34_payload.h"
#include "../../spandsp-master/src/v34_convolutional_coders.h"
#include "../../spandsp-master/src/v34_shell_map.h"
#include "../../spandsp-master/src/v34_superconstellation_map.h"

#define INF 0x40000000u

/* Table 10, expanded shaping. Keep the actual generated table length:
 * damaged frames can select sums beyond the trimmed z8/g4 tables. */
typedef struct {
    const uint32_t *g2, *g4, *z8;
    unsigned size;
} shell_t;
#define SHELL(m) [m] = {g2_##m##_rings, g4_##m##_rings, z8_##m##_rings, \
                        sizeof(z8_##m##_rings)/sizeof(uint32_t)}
static const shell_t shells[] = {
    SHELL(2), SHELL(4), SHELL(6), SHELL(10), SHELL(12), SHELL(13), SHELL(14), SHELL(17)
};
#undef SHELL

static const uint8_t (*encoder(unsigned states))[16]
{
    return states == 16 ? v34_conv16_encode_table :
           states == 32 ? v34_conv32_encode_table : v34_conv64_encode_table;
}

int v34_arm_mapper_setup(v34_arm_mapper_t *s, int bits, int tap, int states)
{
    static const uint8_t expanded[] = {1,2,4,6,10,17,14,12,10,17,14,12};
    if ((states != 16 && states != 32 && states != 64) ||
        (tap != V34_ARM_GPC && tap != V34_ARM_GPA)) return 0;
    if (bits == V34_ARM_33600) s->m = 13;
    else if (bits >= 12 && bits <= 78 && bits%6 == 0) s->m = expanded[(bits-12)/6];
    else return 0;
    s->bits = bits;
    s->tap = tap;
    s->states = states;
    s->reg = s->z = s->state = s->frame = s->offset = 0;
    /* §9.2: move groups of eight uncoded bits out of K until K < 32. */
    s->q = bits < 44 ? 0 : 1 + (bits-44)/8;
    /* §10.1.3.1 B1 occupies the final data frame of a superframe. */
    s->half = bits == V34_ARM_33600 ? 14 : 12;
    return 1;
}

int v34_arm_decoder_setup(v34_arm_decoder_t *s, int bits, int tap, int states)
{
    if (!v34_arm_mapper_setup(&s->stream, bits, tap, states)) return 0;
    s->pos = s->fill = s->count = s->ibits = 0;
    for (int i = 0; i < states; ++i) s->metric[i] = i ? INF : 0;
    return 1;
}

unsigned v34_arm_frame_bits(const v34_arm_mapper_t *s)
{
    /* §8.2: 33600 has six high frames per P=15, accumulator +6 before
     * testing for carry. The 3200-baud profiles are all high frames. */
    return s->bits == V34_ARM_33600 ? 78 + (s->frame >= 9) : s->bits;
}

/* §7 feedback always takes the line bit. Advance the switching pattern
 * with the emitted frame, not with the carrier or Viterbi input clock. */
static void scramble(v34_arm_mapper_t *s, uint32_t w[3], int receive)
{
    unsigned n = v34_arm_frame_bits(s);
    uint32_t reg = s->reg;
    for (unsigned j = 0; j < 3; ++j) {
        uint32_t out = 0;
        unsigned count = n < 32 ? n : 32;
        for (unsigned i = 0; i < count; ++i) {
            unsigned bit = (w[j] >> i) & 1;
            unsigned code = (bit ^ (reg >> s->tap) ^ (reg >> 22)) & 1;
            reg = (reg << 1) | (receive ? bit : code);
            out |= code << i;
        }
        w[j] = out;
        n -= count;
    }
    s->reg = reg;
    if (s->bits == V34_ARM_33600) {
        s->frame += 6;
        if (s->frame >= 15) s->frame -= 15;
    }
}

/* Table 12: one inversion opportunity every 2P pairs. For P=15 this
 * alternates between the first and third pair within a mapping frame. */
static unsigned inversion(v34_arm_mapper_t *s)
{
    unsigned v = s->offset ? 0 : (0x5feeu >> s->half) & 1;
    int fast = s->bits == V34_ARM_33600;
    if (++s->offset == (fast ? 30 : 32)) {
        s->offset = 0;
        if (++s->half == (fast ? 16 : 14)) s->half = 0;
    }
    return v;
}

/* §9.4: within a split the left rank varies fastest. Binary long division
 * avoids runtime helpers and thousands of subtractions on the outer rings. */
static void split(unsigned total, unsigned rank, const uint32_t *g,
                  unsigned *left, unsigned *lo, unsigned *hi)
{
    unsigned a = 0;
    while (rank >= g[a]*g[total-a]) {
        rank -= g[a]*g[total-a];
        ++a;
    }
    unsigned b = 0, d = g[a], bit = 1;
    while (d <= rank/2) { d <<= 1; bit <<= 1; }
    while (bit) {
        if (rank >= d) { rank -= d; b |= bit; }
        d >>= 1;
        bit >>= 1;
    }
    *left = a;
    *lo = rank;
    *hi = b;
}

static void unrank(unsigned m, unsigned rank, uint8_t ring[8])
{
    if (m == 1) {
        for (int i = 0; i < 8; ++i) ring[i] = 0;
        return;
    }
    const shell_t *g = &shells[m];
    unsigned total = 0, sums[2], ranks[2];
    while (total+1 < g->size && rank >= g->z8[total+1]) ++total;
    split(total, rank-g->z8[total], g->g4, &sums[0], &ranks[0], &ranks[1]);
    sums[1] = total-sums[0];
    for (int i = 0; i < 2; ++i) {
        unsigned sum[2], index[2];
        split(sums[i], ranks[i], g->g2, &sum[0], &index[0], &index[1]);
        sum[1] = sums[i]-sum[0];
        for (int j = 0; j < 2; ++j) {
            unsigned a = index[j] + (sum[j] >= m ? sum[j]+1-m : 0);
            ring[4*i+2*j] = a;
            ring[4*i+2*j+1] = sum[j]-a;
        }
    }
}

static unsigned join(unsigned a, unsigned b, unsigned lo, unsigned hi, const uint32_t *g)
{
    unsigned rank = lo + hi*g[a];
    for (unsigned i = 0; i < a; ++i) rank += g[i]*g[a+b-i];
    return rank;
}

static unsigned shell_rank(unsigned m, const uint8_t ring[8], unsigned limit)
{
    if (m == 1) return 0;
    const shell_t *g = &shells[m];
    unsigned sums[2], ranks[2];
    for (int i = 0; i < 2; ++i) {
        unsigned sum[2], index[2];
        for (int j = 0; j < 2; ++j) {
            unsigned a = ring[4*i+2*j], b = ring[4*i+2*j+1];
            sum[j] = a+b;
            index[j] = a - (a+b >= m ? a+b+1-m : 0);
        }
        sums[i] = sum[0]+sum[1];
        ranks[i] = join(sum[0], sum[1], index[0], index[1], g->g2);
    }
    unsigned total = sums[0]+sums[1];
    if (total >= g->size || g->z8[total] >= limit) return limit;
    return g->z8[total] + join(sums[0], sums[1], ranks[0], ranks[1], g->g4);
}

/* §9.3: K, then four fields of I1/I2/I3 followed by two q-bit indices. */
static unsigned field(const uint32_t w[3], unsigned pos, unsigned width)
{
    unsigned i = pos >> 5, shift = pos & 31;
    unsigned v = w[i] >> shift;
    if (shift + width > 32) v |= w[i+1] << (32-shift);
    return v & ((1u << width)-1);
}

static void put(uint32_t w[3], unsigned pos, unsigned width, unsigned v)
{
    unsigned i = pos >> 5, shift = pos & 31;
    w[i] |= v << shift;
    if (shift + width > 32) w[i+1] |= v >> (32-shift);
}

static v34_arm_symbol_t point(unsigned index, unsigned turns)
{
    int a = v34_superconstellation[index][0], b = v34_superconstellation[index][1];
    if (turns & 1) { int tmp = a; a = b; b = -tmp; }
    if (turns & 2) { a = -a; b = -b; }
    return (v34_arm_symbol_t){a, b};
}

void v34_arm_precoder_init(v34_arm_precoder_t *p, const int16_t h[6])
{
    for (int i = 0; i < 6; ++i) p->h[i] = h[i];
    for (int i = 0; i < 3; ++i) p->x[i].re = p->x[i].im = 0;
    p->pr = p->pi = 0;
}

/* §9.6.2: round magnitude, with exact half steps towards zero. */
static int quantize(int32_t x, int shift)
{
    unsigned mag = x < 0 ? 0u-(uint32_t)x : (uint32_t)x;
    int q = (mag + (1u<<(shift-1))-1) >> shift;
    return x < 0 ? -q : q;
}

/* Figure 7 always uses unprojected x history, even across frames. */
static void predict(v34_arm_precoder_t *p, v34_arm_q7_t x)
{
    p->x[2] = p->x[1];
    p->x[1] = p->x[0];
    p->x[0] = x;
    /* |u| per axis <=45 and quantization residual <=2. Even six
     * full-scale Q14 products fit signed 32 bits: 6*47*128*32768. */
    int32_t re = 0, im = 0;
    for (int i = 0; i < 3; ++i) {
        int a = p->x[i].re, b = p->x[i].im;
        re += a*p->h[2*i] - b*p->h[2*i+1];
        im += a*p->h[2*i+1] + b*p->h[2*i];
    }
    p->pr = quantize(re, 14);
    p->pi = quantize(im, 14);
}

static v34_arm_symbol_t correction(const v34_arm_precoder_t *p, unsigned w)
{
    return (v34_arm_symbol_t){quantize(p->pr, 7+w)*(1<<w), quantize(p->pi, 7+w)*(1<<w)};
}

static v34_arm_symbol_t precode(v34_arm_precoder_t *p, v34_arm_symbol_t c,
                                v34_arm_symbol_t u, v34_arm_q7_t *x)
{
    v34_arm_symbol_t y = {u.re+c.re, u.im+c.im};
    x->re = y.re*128-p->pr;
    x->im = y.im*128-p->pi;
    predict(p, *x);
    return y;
}

static unsigned subset(v34_arm_symbol_t y)
{
    unsigned v = y.re ^ y.im;
    return ((v ^ (v<<1))&4) | (y.re&2) | ((v>>1)&1);
}

static void map_frame(v34_arm_mapper_t *s, const uint32_t word[3], v34_arm_symbol_t out[8],
                      v34_arm_precoder_t *p, v34_arm_q7_t raw[8])
{
    uint8_t ring[8];
    unsigned q = s->q, pos = v34_arm_frame_bits(s)-12-8*q;
    uint32_t w[3] = {word[0], word[1], word[2]};
    scramble(s, w, 0);
    unrank(s->m, field(w, 0, pos), ring);
    for (int i = 0; i < 8; i += 2) {
        unsigned data = field(w, pos, 3), u = (s->state & 1) ^ inversion(s);
        unsigned a = (ring[i] << q) | field(w, pos+3, q);
        unsigned b = (ring[i+1] << q) | field(w, pos+3+q, q);
        pos += 3+2*q;
        s->z = (s->z + (data >> 1)) & 3;
        v34_arm_symbol_t first = point(a, s->z), second;
        if (p) {
            /* Table 11, steps 2-6: c(2m+1) follows the first prediction. */
            unsigned w = s->bits >= 56 ? 2 : 1;
            v34_arm_symbol_t c0 = correction(p, w);
            first = precode(p, c0, first, &raw[i]);
            v34_arm_symbol_t c1 = correction(p, w);
            u ^= ((c0.re+c0.im)/2 ^ (c1.re+c1.im)/2)&1;
            second = point(b, s->z + 2*(data&1) + u);
            second = precode(p, c1, second, &raw[i+1]);
        } else {
            second = point(b, s->z + 2*(data&1) + u);
            out[i] = first;
            out[i+1] = second;
        }
        /* Table 13: Y1 is bit 1 of the rotation difference mod 4,
         * Y3:Y2 the first subset mod 4, Y4 the checkerboard XOR. */
        unsigned l = subset(first), h = subset(second);
        unsigned input = (((h-l)&2)>>1) | ((l&3)<<1) | (((l^h)&4)<<1);
        s->state = encoder(s->states)[s->state][input];
    }
}

void v34_arm_map_frame(v34_arm_mapper_t *s, const uint32_t word[3], v34_arm_symbol_t out[8])
{
    map_frame(s, word, out, NULL, NULL);
}

void v34_arm_map_precoded(v34_arm_mapper_t *s, v34_arm_precoder_t *p,
                          const uint32_t word[3], v34_arm_q7_t out[8])
{
    map_frame(s, word, NULL, p, out);
}

uint32_t v34_arm_projection_gain(uint32_t mean_q14)
{
    /* §9.7: theta=5/16. Restoring division only at initialization. */
    if (mean_q14 < 16384) return 0;
    uint64_t rem = 5120;
    uint32_t gain = 0;
    for (int i = 0; i < 32; ++i) {
        rem *= 2;
        gain *= 2;
        if (rem >= mean_q14) { rem -= mean_q14; ++gain; }
    }
    return gain + (2*rem >= mean_q14);
}

static uint32_t projection(uint32_t z)
{
    uint32_t square = ((uint64_t)z*z) >> 20;
    return (1<<20) + (z+3)/6 + (square+60)/120;
}

int v34_arm_project(v34_arm_q7_t x, uint32_t gain, v34_arm_iq_t *out)
{
    /* §9.7: zeta and Phi in Q20; reject incompatible scaling before
     * squaring. Keep all projected coordinates within the Q12 TX contract. */
    uint32_t energy = (uint32_t)(x.re*x.re) + (uint32_t)(x.im*x.im);
    uint64_t z = ((uint64_t)energy*gain + (1<<25)) >> 26;
    if (z > (8<<20)) return 0;
    uint32_t phi = projection((uint32_t)z);
    int32_t re = (int32_t)(((int64_t)x.re*phi+16384) >> 15);
    int32_t im = (int32_t)(((int64_t)x.im*phi+16384) >> 15);
    if (re < -(256<<12) || re > (256<<12) || im < -(256<<12) || im > (256<<12)) return 0;
    out->re = re;
    out->im = im;
    return 1;
}

/* §9.7: solve z*Phi(z)^2 = theta*|x'|²/mean. The left side increases
 * strictly over the supported interval. Q20 bisection and one reciprocal
 * keep the radial inverse independent of floating point and division ABI. */
int v34_arm_unproject(v34_arm_iq_t input, uint32_t gain, v34_arm_iq_t *out)
{
    if (input.re < -(256<<12) || input.re > (256<<12) ||
        input.im < -(256<<12) || input.im > (256<<12)) return 0;
    if (!gain) { *out = input; return 1; }
    uint64_t power = (int64_t)input.re*input.re + (int64_t)input.im*input.im;
    uint64_t target = ((((power+512)>>10)*gain)+(1<<25)) >> 26;
    uint32_t lo = 0, hi = 8<<20;
    while (lo < hi) {
        uint32_t z = (lo+hi)>>1;
        uint64_t phi = projection(z);
        if (((z*((phi*phi)>>20))>>20) < target) lo = z+1;
        else hi = z;
    }
    uint32_t phi = projection(lo);
    if (lo == (8<<20) && target > 8*(((uint64_t)phi*phi)>>20)+32) return 0;
    uint32_t inv = 0, rem = 1<<20;
    for (int i = 0; i < 30; ++i) {
        rem *= 2;
        inv *= 2;
        if (rem >= phi) { rem -= phi; ++inv; }
    }
    out->re = (int32_t)(((int64_t)input.re*inv + (1<<29)) >> 30);
    out->im = (int32_t)(((int64_t)input.im*inv + (1<<29)) >> 30);
    return 1;
}

/* Integer Q5, clipped before squaring. Each 2D distance fits 25 bits. */
static int q5(int32_t x)
{
    return x > 262144 ? 2048 : x < -262144 ? -2048 : x >> 7;
}

static unsigned distance2(int x, int y, unsigned index)
{
    int dx = x - 32*v34_superconstellation[index][0];
    int dy = y - 32*v34_superconstellation[index][1];
    return dx*dx + dy*dy;
}

/* On the infinite quarter-lattice the nearest opposite parity is one of
 * the four axial neighbours. If either minimizer falls off the negotiated
 * constellation, search the finite edge exactly (index zero is also the
 * inverse table's out-of-circle sentinel, so check both coordinates). */
static void nearest(v34_arm_iq_t sample, const v34_arm_mapper_t *s,
                    uint32_t cost[8], uint16_t index[8])
{
    int x = q5(sample.re), y = q5(sample.im);
    unsigned n = s->m << s->q;
    for (unsigned z = 0; z < 4; ++z) {
        cost[z] = cost[z+4] = INF;
        int a = (x+32) >> 7, b = (y+32) >> 7;
        int dx = x-(128*a+32), dy = y-(128*b+32);
        int ax = dx < 0 ? -dx : dx, ay = dy < 0 ? -dy : dy;
        int found = 1;
        for (int k = 0; k < (s->states == 16 ? 1 : 2); ++k) {
            if (k) {
                if (ax >= ay) a += dx < 0 ? -1 : 1;
                else b += dy < 0 ? -1 : 1;
            }
            if (a < -11 || a > 11 || b < -11 || b > 11) { found = 0; break; }
            unsigned j = v34_inverse_superconstellation[b+11][a+11];
            if (j >= n || (!j && (a || b))) { found = 0; break; }
            unsigned h = s->states == 16 ? z : z + 4*((a^b)&1);
            cost[h] = distance2(x, y, j);
            index[h] = j;
        }
        if (!found) {
            for (unsigned j = 0; j < n; ++j) {
                unsigned parity = (v34_superconstellation[j][0]^v34_superconstellation[j][1]) & 4;
                unsigned h = s->states == 16 ? z : z + parity;
                unsigned d = distance2(x, y, j);
                if (d < cost[h]) { cost[h] = d; index[h] = j; }
            }
        }
        int t = x; x = -y; y = t;
    }
}

/* §9.6.2: x+p-c gives the soft unrotated-lattice observation u. The
 * trellis consumes labels of y=u+c, not u. Translation by even c permutes
 * the subsets, so relabel the distances and keep u's rotation for traceback.
 * This absorbs C0 into the parity of the two labels (Table 11). */
static void observe(v34_arm_iq_t x, const v34_arm_mapper_t *s, v34_arm_precoder_t *p,
                    uint32_t cost[8], uint16_t index[8])
{
    v34_arm_symbol_t c = {0, 0};
    if (p) {
        const int bound = 47<<12;
        if (x.re > bound) x.re = bound;
        if (x.re < -bound) x.re = -bound;
        if (x.im > bound) x.im = bound;
        if (x.im < -bound) x.im = -bound;
        v34_arm_q7_t raw = {quantize(x.re, 5), quantize(x.im, 5)};
        c = correction(p, s->bits >= 56 ? 2 : 1);
        x.re += p->pr*32-c.re*4096;
        x.im += p->pi*32-c.im*4096;
        predict(p, raw);
    }
    unsigned count = s->states == 16 ? 4 : 8;
    if (!c.re && !c.im) {
        nearest(x, s, cost, index);
        for (unsigned j = 0; j < count; ++j)
            if (cost[j] != INF) index[j] |= (j&3)<<9;
        return;
    }
    uint32_t dist[8];
    uint16_t idx[8];
    nearest(x, s, dist, idx);
    for (unsigned j = 0; j < count; ++j) {
        v34_arm_symbol_t y = point(j>>2, j&3);
        y.re += c.re;
        y.im += c.im;
        unsigned h = subset(y) & (count-1);
        cost[h] = dist[j];
        if (dist[j] != INF) index[h] = idx[j] | ((j&3)<<9);
    }
}

/* Minimize branch costs before the state loop. Figure 10 ignores Y3,Y4;
 * Figure 11 ignores Y3; Figure 12 uses all four bits. */
static unsigned viterbi(v34_arm_decoder_t *s, const v34_arm_iq_t pair[2], v34_arm_precoder_t *p)
{
    uint32_t a[8], b[8], next[64], branch[2][16];
    uint8_t choice[2][16];
    unsigned v0 = inversion(&s->stream), pos = s->pos, states = s->stream.states;
    const uint8_t (*table)[16] = encoder(states);
    unsigned width = states == 16 ? 4 : 16;
    observe(pair[0], &s->stream, p, a, s->points[pos][0]);
    observe(pair[1], &s->stream, p, b, s->points[pos][1]);
    for (unsigned u = 0; u < 2; ++u) {
        for (unsigned j = 0; j < width; ++j) {
            unsigned z = (j>>1)&3, t = (z+2*(j&1)+u)&3;
            unsigned h = t + ((j>>1)&4);
            unsigned alt = states == 16 ? 2 : 4;
            uint32_t m = a[z]+b[h], n = a[z^alt]+b[h^alt];
            branch[u][j] = m < n ? m : n;
            if (n < m) { z ^= alt; h ^= alt; }
            choice[u][j] = (z<<3) | h;
        }
    }
    /* Figure 11: both choices of Y3 land in exactly the same state.
     * Fold them once per pair, not separately at all 32 predecessor states. */
    if (states == 32) {
        width = 8;
        for (unsigned u = 0; u < 2; ++u) {
            for (unsigned j = 0; j < width; ++j) {
                unsigned input = j + (j&4);
                if (branch[u][input+4] < branch[u][input]) input += 4;
                branch[u][j] = branch[u][input];
                choice[u][j] = choice[u][input];
            }
        }
    }
    for (unsigned i = 0; i < states; ++i) next[i] = INF;
    for (unsigned i = 0; i < states; ++i) {
        unsigned u = (i&1)^v0;
        for (unsigned j = 0; j < width; ++j) {
            unsigned to = table[i][states == 32 ? j+(j&4) : j];
            uint32_t m = s->metric[i]+branch[u][j];
            if (m < next[to]) {
                next[to] = m;
                s->path[pos][to] = (i<<6) | choice[u][j];
            }
        }
    }
    unsigned best = 0;
    for (unsigned i = 1; i < states; ++i) if (next[i] < next[best]) best = i;
    for (unsigned i = 0; i < states; ++i)
        s->metric[i] = next[i] == INF ? INF : next[i]-next[best];
    s->pos = (pos+1) & (V34_ARM_TRACE-1);
    return best;
}

int v34_arm_decode_precoded(v34_arm_decoder_t *s, v34_arm_precoder_t *p,
                             const v34_arm_iq_t pair[2], uint32_t word[3])
{
    unsigned pos = s->pos, best = viterbi(s, pair, p);
    if (s->fill < V34_ARM_TRACE-1) { ++s->fill; return 0; }
    for (int i = 1; i < V34_ARM_TRACE; ++i) {
        best = s->path[pos][best] >> 6;
        pos = (pos-1) & (V34_ARM_TRACE-1);
    }
    unsigned action = s->path[pos][best];
    unsigned a = s->points[pos][0][(action>>3)&7], b = s->points[pos][1][action&7];
    unsigned z = a>>9, t = b>>9;
    s->index[2*s->count] = a&511;
    s->index[2*s->count+1] = b&511;
    unsigned data = (((t-z)&2)>>1) | (((z-s->stream.z)&3)<<1);
    s->stream.z = z&3;
    s->ibits |= data << (3*s->count);
    if (++s->count < 4) return 0;
    unsigned bits = v34_arm_frame_bits(&s->stream), q = s->stream.q;
    unsigned k = bits-12-8*q, limit = 1u << k;
    uint8_t ring[8];
    for (int i = 0; i < 8; ++i) ring[i] = s->index[i] >> q;
    unsigned rank = shell_rank(s->stream.m, ring, limit);
    word[0] = rank & (limit-1);
    word[1] = word[2] = 0;
    unsigned mask = (1u<<q)-1;
    for (int i = 0; i < 8; i += 2) {
        put(word, k, 3, s->ibits & 7);
        s->ibits >>= 3;
        put(word, k+3, q, s->index[i]&mask);
        put(word, k+3+q, q, s->index[i+1]&mask);
        k += 3+2*q;
    }
    s->count = 0;
    scramble(&s->stream, word, 1);
    return rank >= limit ? -1 : (int)bits;
}

int v34_arm_decode_frame(v34_arm_decoder_t *s, const v34_arm_iq_t pair[2], uint32_t word[3])
{
    return v34_arm_decode_precoded(s, NULL, pair, word);
}

int v34_arm_mapper_init(v34_arm_mapper_t *s, int bits, int tap)
{
    return bits <= 32 && v34_arm_mapper_setup(s, bits, tap, 16);
}

int v34_arm_decoder_init(v34_arm_decoder_t *s, int bits, int tap)
{
    return bits <= 32 && v34_arm_decoder_setup(s, bits, tap, 16);
}

void v34_arm_map(v34_arm_mapper_t *s, uint32_t word, v34_arm_symbol_t out[8])
{
    uint32_t w[3] = {word, 0, 0};
    v34_arm_map_frame(s, w, out);
}

int v34_arm_decode(v34_arm_decoder_t *s, const v34_arm_iq_t pair[2], uint32_t *word)
{
    uint32_t w[3];
    int status = v34_arm_decode_frame(s, pair, w);
    if (status) *word = w[0];
    return status;
}
