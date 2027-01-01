/* Live fixed-point DDS. V.8 6.3/7.4 framing and V.34 10.1.2
 * probe tones, informed by the corresponding SpanDSP modules.
 * A scripted local peer changes stages; no receiver or negotiated call. */
#include "modem_tones.h"
#include "sine256.h"
#define STEP(hz) ((uint32_t)(hz) << 19) /* 2^32 / 8192 */
#define HALF UINT32_C(0x80000000)
#define PCM_COUNT(n) (((n)*RATE+7999)/8000)
#define Q14(x) ((x) >> 14)
const uint32_t stage_samples[STAGES] = {
    MS(800), MS(640), MS(1800), MS(2700), MS(900), MS(900), MS(100),
    MS(240), MS(240), MS(160), MS(400), PCM_COUNT(384),
    PCM_COUNT(48), PCM_COUNT(8004), MS(800), 0
};
const char *const stage_name[STAGES] = {
    "DIAL TONE", "DTMF 2900", "WAIT ANSWER", "V.8 ANSAM",
    "V.21 CM", "V.21 JM", "V.21 CJ", "V.34 TONE A",
    "V.34 TONE B", "V.34 L1 PROBE", "V.34 L2 PROBE",
    "V.90 SD", "V.90 SD BAR", "V.90 TRN1D", "SIM CONNECT", "DONE"
};
/* V.8 CM/JM preamble + async 8N1 octets, low channel caller / high
 * channel answer. V.90, V.34, LAPM, PCM role, GSTN access. */
static const uint8_t cm[] = {0xe0,0xc1,0x65,0x13,0x10,0x2a,0x27,0x0d};
static const uint8_t jm[] = {0xe0,0xc1,0x65,0x10,0x10,0x2a,0x47,0x8d};
static const uint16_t dial_low[] = {697,852,941,941};
static const uint16_t dial_high[] = {1336,1477,1336,1336};
/* V.34 probe line frequencies and initial phases, §10.1.2.
 * Same 21 sinusoidal components as make_v34_probe_signals.c. */
static const uint16_t probe_freq[21] = {
    150,300,450,600,750,1050,1350,1500,1650,1950,2100,
    2250,2550,2700,2850,3000,3150,3300,3450,3600,3750
};
static const uint8_t probe_neg[21] = {
    0,1,0,0,0,0,0,0,1,0,0,1,0,1,0,1,1,1,1,0,0
};
static int wave(uint32_t *phase, uint32_t step)
{
    unsigned idx=*phase>>24;
    *phase+=step;
    return sine256[idx];
}
static void enter(modem_tones_t *s,unsigned stage)
{
    s->stage=stage; s->pos=0; s->phase=0; s->phase2=0; s->am=0;
    s->bit_clock=0; s->bit=0; s->hop=MS(450);
    s->pcm_phase=RATE; s->pcm_slot=0; s->scrambler=0; s->pcm_value=0;
    if(stage==L1)
        for(unsigned i=0;i<21;i++) s->probe_phase[i]=probe_neg[i]?HALF:0;
}
void tones_reset(modem_tones_t *s) {
    s->source_symbols=0; s->source_crc=UINT32_C(2166136261); enter(s,DIAL);
}
static unsigned fsk_bit(unsigned bit, const uint8_t *message)
{
    if(!message) {
        /* Three CJ zero octets, 8N1, no ten-mark preamble. */
        return (bit==9 || bit==19 || bit==29) ? 1u : 0u;
    }
    /* 90-bit V.8 repetition: ten mark bits + 8 ten-bit octets.
     * Track bit modulo 90 without expensive division. */
    if(bit<10) return 1;
    bit-=10;
    unsigned byte=0;
    while(bit>=10) { bit-=10; byte++; }
    if(bit==0) return 0;
    if(bit==9) return 1;
    return (message[byte]>>(bit-1))&1u;
}
/* V.90 §8.4.4 and §8.4.5: genuine digital-side Sd/Sd-bar and
 * scrambled-ones TRN1d. U_INFO=80; W=96. Convert positive u-law
 * Ucodes to linear, attenuate for the 8-bit speaker, preserve sign.
 * Source clock 8000 DS0/s, held/resampled to the 8192 Hz DAC for
 * listening only (the GBA is not a PCM modem line interface). */
static int pcm_next(modem_tones_t *s)
{
    if(s->pcm_phase>=RATE) {
        s->pcm_phase-=RATE;
        unsigned u, positive;
        if(s->stage==TRN1D) {
            positive=1u^(((s->scrambler>>22)^(s->scrambler>>17))&1u);
            s->scrambler=((s->scrambler<<1)|positive)&0x7fffff;
            u=80;
        } else {
            u=(s->pcm_slot==1 || s->pcm_slot==4)?0:96;
            positive=(s->pcm_slot<3)^(s->stage==SD_BAR);
            if(++s->pcm_slot==6) s->pcm_slot=0;
        }
        /* Generate the actual DS0 codeword before converting for listening. */
        uint8_t code=(uint8_t)((127-u)|(positive?128:0));
        s->source_crc=(s->source_crc^code)*UINT32_C(16777619);
        s->source_symbols++;
        unsigned magnitude=((((u&15)*8+132)<<(u>>4))-132+64)>>7;
        s->pcm_value=positive?(int)magnitude:-(int)magnitude;
    }
    s->pcm_phase+=8000;
    return s->pcm_value;
}

int8_t tones_next(modem_tones_t *s)
{
    if(s->stage==DONE) return 0;
    if(s->pos>=stage_samples[s->stage]) enter(s,s->stage+1);
    uint32_t p=s->pos++;
    int v=0;
    switch(s->stage) {
    case DIAL:
        /* NZ-style 400 Hz dial tone; locally generated, no line. */
        v=Q14(wave(&s->phase,STEP(400))*50);
        break;
    case DIGITS: {
        /* 80 ms dual tone then 80 ms silence per digit. */
        unsigned d=0, t=p;
        while(t>=MS(160) && d<3) { t-=MS(160); d++; }
        if(t<MS(80))
            v=Q14(38*wave(&s->phase,STEP(dial_low[d]))+
                  38*wave(&s->phase2,STEP(dial_high[d])));
        break;
    }
    case ANSAM:
        /* V.8 ANSam/: 2100 Hz, 15 Hz AM at 20%, reversals every 450 ms. */
        if(p==s->hop) { s->phase+=HALF; s->hop+=MS(450); }
        v=Q14(wave(&s->phase,STEP(2100))*(65+Q14(13*wave(&s->am,STEP(15)))));
        break;
    case CM: case JM: case CJ: {
        unsigned b=fsk_bit(s->bit,s->stage==CM?cm:s->stage==JM?jm:0);
        uint32_t freq=s->stage==JM?(b?1650u:1850u):(b?980u:1180u);
        v=Q14(65*wave(&s->phase,STEP(freq)));
        s->bit_clock+=300;
        if(s->bit_clock>=RATE) {
            s->bit_clock-=RATE;
            if(++s->bit==90 && s->stage!=CJ) s->bit=0;
        }
        break;
    }
    case TONE_A: case TONE_B:
        if(p==MS(120)) s->phase+=HALF;
        v=Q14(65*wave(&s->phase,STEP(s->stage==TONE_A?2400u:1200u)));
        break;
    case L1: case L2: {
        int sum=0;
        for(unsigned i=0;i<21;i++) sum+=wave(&s->probe_phase[i],STEP(probe_freq[i]));
        /* L1 is 6 dB above L2; preserve the phase across the transition. */
        v=Q14(sum*(s->stage==L1?8:4));
        break;
    }
    case SD: case SD_BAR: case TRN1D: v=pcm_next(s); break;
    default: break;
    }
    if(v>127) v=127;
    if(v< -128) v= -128;
    return (int8_t)v;
}
