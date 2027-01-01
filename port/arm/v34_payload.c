/* V.34 3200-baud 4D mapper and soft-decision 16-state receiver. */
#include <stddef.h>
#include "v34_payload.h"
#include "../../spandsp-master/src/v34_convolutional_coders.h"
#include "../../spandsp-master/src/v34_shell_map.h"
#include "../../spandsp-master/src/v34_superconstellation_map.h"

int v34_arm_mapper_init(v34_arm_mapper_t *s, int bits, int tap)
{
    if ((bits != V34_ARM_4800 && bits != V34_ARM_9600) ||
        (tap != V34_ARM_GPC && tap != V34_ARM_GPA)) return 0;
    s->bits = bits;
    s->tap = tap;
    s->reg = s->z = s->state = 0;
    /* §10.1.3.1 B1 occupies the final data frame of a superframe. */
    s->pair = 6*64;
    return 1;
}

/* §7 self-synchronizing scrambler: feedback always takes the line bit. */
static uint32_t scramble(v34_arm_mapper_t *s, uint32_t in, int receive)
{
    uint32_t out = 0, reg = s->reg;
    for (unsigned i = 0; i < s->bits; ++i) {
        unsigned bit = (in >> i) & 1;
        unsigned code = (bit ^ (reg >> s->tap) ^ (reg >> 22)) & 1;
        reg = (reg << 1) | (receive ? bit : code);
        out |= code << i;
    }
    s->reg = reg;
    return out;
}

/* Table 12: J=7, P=16, one inversion opportunity every 32 pairs. */
static unsigned inversion(v34_arm_mapper_t *s)
{
    unsigned i = s->pair;
    if (++s->pair == 7*64) s->pair = 0;
    return (i & 31) ? 0 : (0x5feeu >> (i >> 5)) & 1;
}

/* §9.4. For M=4 and K=12 the largest selected total is 7. Within a
 * split the left rank varies fastest. Avoid a software divide: the right
 * rank is bounded by g4's maximum of 44. */
static void split(unsigned total, unsigned rank, const uint32_t *g,
                  unsigned *left, unsigned *lo, unsigned *hi)
{
    unsigned a = 0;
    while (rank >= g[a]*g[total-a]) {
        rank -= g[a]*g[total-a];
        ++a;
    }
    unsigned b = 0;
    while (rank >= g[a]) { rank -= g[a]; ++b; }
    *left = a;
    *lo = rank;
    *hi = b;
}

static void unrank(unsigned rank, uint8_t ring[8])
{
    unsigned total = 0, sums[2], ranks[2];
    while (rank >= z8_4_rings[total+1]) ++total;
    split(total, rank-z8_4_rings[total], g4_4_rings, &sums[0], &ranks[0], &ranks[1]);
    sums[1] = total-sums[0];
    for (int i = 0; i < 2; ++i) {
        unsigned sum[2], index[2];
        split(sums[i], ranks[i], g2_4_rings, &sum[0], &index[0], &index[1]);
        sum[1] = sums[i]-sum[0];
        for (int j = 0; j < 2; ++j) {
            unsigned a = index[j] + (sum[j] > 3 ? sum[j]-3 : 0);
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

static unsigned shell_rank(const uint8_t ring[8])
{
    unsigned sums[2], ranks[2];
    for (int i = 0; i < 2; ++i) {
        unsigned sum[2], index[2];
        for (int j = 0; j < 2; ++j) {
            unsigned a = ring[4*i+2*j], b = ring[4*i+2*j+1];
            sum[j] = a+b;
            index[j] = a - (a+b > 3 ? a+b-3 : 0);
        }
        sums[i] = sum[0]+sum[1];
        ranks[i] = join(sum[0], sum[1], index[0], index[1], g2_4_rings);
    }
    return z8_4_rings[sums[0]+sums[1]] + join(sums[0], sums[1], ranks[0], ranks[1], g4_4_rings);
}

static v34_arm_symbol_t point(unsigned index, unsigned turns)
{
    int a = v34_superconstellation[index][0], b = v34_superconstellation[index][1];
    if (turns & 1) { int tmp = a; a = b; b = -tmp; }
    if (turns & 2) { a = -a; b = -b; }
    return (v34_arm_symbol_t){a, b};
}

void v34_arm_map(v34_arm_mapper_t *s, uint32_t word, v34_arm_symbol_t out[8])
{
    uint8_t ring[8];
    uint32_t bits = scramble(s, word, 0);
    if (s->bits == V34_ARM_9600) {
        unrank(bits & 4095, ring);
        bits >>= 12;
    } else {
        for (int i = 0; i < 8; ++i) ring[i] = 0;
    }
    for (int i = 0; i < 8; i += 2, bits >>= 3) {
        /* §§9.5-9.6 Table 11. C0=0 with zero precoder. All quarter points
         * are (1,1) mod 4, so subset labels mod 4 equal clockwise rotation.
         * Table 13 then reduces to Y1=I1 and Y2=Z mod 2; Figure 10 ignores
         * Y3,Y4. Read Y0 before stepping the convolutional encoder. */
        unsigned i1 = bits & 1, u0 = (s->state & 1) ^ inversion(s);
        s->z = (s->z + (bits >> 1)) & 3;
        out[i] = point(ring[i], s->z);
        out[i+1] = point(ring[i+1], s->z + 2*i1 + u0);
        s->state = v34_conv16_encode_table[s->state][2*(s->z & 1)+i1];
    }
}

#define UNREACHABLE 0x40000000u
int v34_arm_decoder_init(v34_arm_decoder_t *s, int bits, int tap)
{
    if (!v34_arm_mapper_init(&s->stream, bits, tap)) return 0;
    s->pos = s->fill = s->count = s->ibits = 0;
    for (int i = 0; i < 16; ++i) s->metric[i] = i ? UNREACHABLE : 0;
    return 1;
}

/* Squared Euclidean metrics in Q12. Clip outliers to ±8 before squaring;
 * a branch costs at most 4*(11*64)^2, with metrics rebased every pair. */
static int q6(int32_t x)
{
    return x > 32768 ? 512 : x < -32768 ? -512 : x >> 6;
}

static unsigned nearest(v34_arm_iq_t sample, int expanded, uint32_t cost[4])
{
    int x = q6(sample.re), y = q6(sample.im);
    unsigned rings = 0;
    for (int z = 0; z < 4; ++z) {
        /* The four quarter points are the Cartesian product {1,-3}². */
        int a = expanded && x < -64, b = expanded && y < -64;
        int dx = x - 64 + 256*a, dy = y - 64 + 256*b;
        cost[z] = dx*dx + dy*dy;
        rings |= (unsigned)(a+2*b) << (2*z);
        int t = x; x = -y; y = t;
    }
    return rings;
}

int v34_arm_decode(v34_arm_decoder_t *s, const v34_arm_iq_t pair[2], uint32_t *word)
{
    uint32_t a[4], b[4], next[16], branch[2][4];
    uint8_t choice[2][4];
    unsigned v0 = inversion(&s->stream), pos = s->pos;
    int expanded = s->stream.bits == V34_ARM_9600;
    s->rings[pos] = nearest(pair[0], expanded, a) | (nearest(pair[1], expanded, b) << 8);
    /* For each parity and trellis input, minimize over the two possible
     * rotations separated by 180 degrees. Save Z and I1 for traceback. */
    for (unsigned u = 0; u < 2; ++u) {
        for (unsigned j = 0; j < 4; ++j) {
            unsigned z = j >> 1, t = (z + 2*(j&1) + u) & 3;
            uint32_t m = a[z]+b[t], n = a[z+2]+b[t^2];
            branch[u][j] = m < n ? m : n;
            choice[u][j] = (z + 2*(n<m)) | ((j&1)<<2) | (u<<3);
        }
    }
    for (int i = 0; i < 16; ++i) next[i] = UNREACHABLE;
    for (unsigned i = 0; i < 16; ++i) {
        unsigned u = (i&1)^v0;
        for (int j = 0; j < 4; ++j) {
            unsigned to = v34_conv16_encode_table[i][j];
            uint32_t m = s->metric[i]+branch[u][j];
            if (m < next[to]) {
                next[to] = m;
                s->path[pos][to] = (i<<4) | choice[u][j];
            }
        }
    }
    unsigned best = 0;
    for (unsigned i = 1; i < 16; ++i) if (next[i] < next[best]) best = i;
    for (int i = 0; i < 16; ++i)
        s->metric[i] = next[i] == UNREACHABLE ? UNREACHABLE : next[i]-next[best];
    s->pos = (pos+1) & (V34_ARM_TRACE-1);
    if (s->fill < V34_ARM_TRACE-1) { ++s->fill; return 0; }
    for (int i = 1; i < V34_ARM_TRACE; ++i) {
        best = s->path[pos][best] >> 4;
        pos = (pos-1) & (V34_ARM_TRACE-1);
    }
    unsigned action = s->path[pos][best];
    unsigned z = action & 3, i1 = (action>>2)&1, u = (action>>3)&1;
    unsigned t = (z + 2*i1 + u) & 3;
    s->ring[2*s->count] = (s->rings[pos] >> (2*z)) & 3;
    s->ring[2*s->count+1] = (s->rings[pos] >> (8+2*t)) & 3;
    unsigned data = i1 | (((z-s->stream.z)&3)<<1);
    s->stream.z = z;
    s->ibits |= data << (3*s->count);
    if (++s->count < 4) return 0;
    unsigned rank = expanded ? shell_rank(s->ring) : 0;
    unsigned bits = expanded ? (rank & 4095) | ((unsigned)s->ibits << 12) : s->ibits;
    s->count = s->ibits = 0;
    *word = scramble(&s->stream, bits, 1);
    return rank > 4095 ? -1 : s->stream.bits;
}
