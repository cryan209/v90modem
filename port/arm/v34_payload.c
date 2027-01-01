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

void v34_arm_map_frame(v34_arm_mapper_t *s, const uint32_t word[3], v34_arm_symbol_t out[8])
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
        out[i] = point(a, s->z);
        out[i+1] = point(b, s->z + 2*(data&1) + u);
        /* Table 11: C0=0 with no precoder. For quarter points both axes
         * are 1 mod 4, so Table 13 reduces to Y1=I1, Y3:Y2=Z, and Y4
         * the XOR of the two checkerboard parities (rotation invariant). */
        unsigned parity = v34_superconstellation[a][0] ^ v34_superconstellation[a][1]
                        ^ v34_superconstellation[b][0] ^ v34_superconstellation[b][1];
        unsigned input = (data&1) | (s->z<<1) | ((parity&4)<<1);
        s->state = encoder(s->states)[s->state][input];
    }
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

/* Minimize branch costs before the state loop. Figure 10 ignores Y3,Y4;
 * Figure 11 ignores Y3; Figure 12 uses all four bits. */
static unsigned viterbi(v34_arm_decoder_t *s, const v34_arm_iq_t pair[2])
{
    uint32_t a[8], b[8], next[64], branch[2][16];
    uint8_t choice[2][16];
    unsigned v0 = inversion(&s->stream), pos = s->pos, states = s->stream.states;
    const uint8_t (*table)[16] = encoder(states);
    unsigned width = states == 16 ? 4 : 16;
    nearest(pair[0], &s->stream, a, s->points[pos][0]);
    nearest(pair[1], &s->stream, b, s->points[pos][1]);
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

int v34_arm_decode_frame(v34_arm_decoder_t *s, const v34_arm_iq_t pair[2], uint32_t word[3])
{
    unsigned pos = s->pos, best = viterbi(s, pair);
    if (s->fill < V34_ARM_TRACE-1) { ++s->fill; return 0; }
    for (int i = 1; i < V34_ARM_TRACE; ++i) {
        best = s->path[pos][best] >> 6;
        pos = (pos-1) & (V34_ARM_TRACE-1);
    }
    unsigned action = s->path[pos][best], z = (action>>3)&7, t = action&7;
    s->index[2*s->count] = s->points[pos][0][z];
    s->index[2*s->count+1] = s->points[pos][1][t];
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
