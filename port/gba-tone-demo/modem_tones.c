/* Live fixed-point DDS. V.8 6.3/7.4 framing and V.34 10.1.2
 * probe tones, informed by the corresponding SpanDSP modules.
 * A scripted local peer changes stages; no receiver or negotiated call. */
#include "modem_tones.h"
#include "sine256.h"
#include "protocol_fixture.h"
#include "rrc_tables.h"
#define STEP(hz) ((uint32_t)(hz) << 19) /* 2^32 / 8192 */
#define HALF UINT32_C(0x80000000)
#define PCM_COUNT(n) (((n)*RATE+7999)/8000)
#define Q14(x) ((x) >> 14)
#define SYMBOLS(n,baud) (((n)*RATE+(baud)-1)/(baud))
#define INFO_COUNT(n) SYMBOLS((n)+9,600)
#define UP_COUNT(n) SYMBOLS(n,3200)
#define JA_SYMS (JA_REPS*JA_BITS_N/2)
#define CP_SYMS(n) (8*(n)/2)
#define MP_SAMPLES (MP_REPS*MP_BITS_N/12*6)
#define CPT_SPEAKER UP_COUNT(CP_SYMS(CPT_BITS_N))
#define CPT_DS0 (((CPT_SPEAKER-1)*8000)/RATE+1)
#define RI_LEAD (384u+(6u-CPT_DS0%6u)%6u)
#ifdef GBA_DUPLEX
#define RI_DURATION (RI_LEAD+CPT_DS0)
#define UP_DATA_DURATION UP_COUNT(UP_DATA_N)
#else
#define RI_DURATION RI_LEAD
#define UP_DATA_DURATION 0
#endif
const uint32_t stage_samples[STAGES] = {
    MS(800),MS(640),MS(1800),MS(2700),MS(900),MS(900),MS(100),
    INFO_COUNT(INFO0A_N),INFO_COUNT(INFO0D_N),MS(240),MS(240),
    MS(160),MS(400),PCM_COUNT(1280),PCM_COUNT(3200),INFO_COUNT(INFO1D_N),INFO_COUNT(INFO1A_N),
    UP_COUNT(128),UP_COUNT(16),UP_COUNT(288),UP_COUNT(2048),UP_COUNT(JA_SYMS),
    PCM_COUNT(384),PCM_COUNT(48),PCM_COUNT(TRN1_SAMPLES),PCM_COUNT(JD_REPS*72),
    UP_COUNT(128),PCM_COUNT(12),UP_COUNT(16),PCM_COUNT(DIL_SAMPLES),
    UP_COUNT(128),UP_COUNT(16),PCM_COUNT(RI_DURATION),CPT_SPEAKER,
    PCM_COUNT(24),PCM_COUNT(TRN2_SAMPLES),PCM_COUNT(MP_SAMPLES),UP_COUNT(CP_SYMS(CP_BITS_N)),
    PCM_COUNT(MP_SAMPLES),UP_COUNT(CP_SYMS(CPA_BITS_N)),UP_COUNT(10),UP_COUNT(UP_B1_N),
    PCM_COUNT(12),PCM_COUNT(288),PCM_COUNT(DATA_SAMPLES),MS(500),
    MS(400),MS(500),MS(75),MS(400),SYMBOLS(BIS_MS_N,300),MS(75),SYMBOLS(BIS_ACK_N,300),MS(500),UP_DATA_DURATION,MS(400),0
};
const char *const stage_name[STAGES] = {
    "DIAL TONE","DTMF 2900","WAIT ANSWER","V.8 ANSAM","V.21 CM","V.21 JM","V.21 CJ",
    "INFO0A","INFO0D","TONE A","TONE B","L1 PROBE","L2 PROBE","PCM L1","PCM L2","INFO1D","INFO1A",
    "UP S","UP S BAR","UP PP","UP TRN","UP JA","V.90 SD","SD BAR","TRN1D","JD",
    "UP S","JD PRIME","UP S BAR","DIL","UP S","UP S BAR","RI","CP TRAINING",
    "RI BAR","TRN2D","MP","CP","MP PRIME","CP PRIME","UP E","UP B1","ED","B1D","DATA 56K",
    "SIM CONNECT","V.8BIS WAIT","MRE","GAP","ESR","MS","GAP","ACK1","V.8BIS DONE","UP DATA 31K","V.21 CI","DONE"
};
/* V.8 CM/JM preamble + async 8N1 octets, low channel caller / high
 * channel answer. V.90, V.34, LAPM, PCM role, GSTN access. */
static const uint8_t ci[] = {0x00,0xc1};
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
static void reset_shaper(modem_tones_t *s)
{
    s->symbol_phase=RATE;s->history_pos=0;s->symbol_index=0;
    for(unsigned i=0;i<21;i++) s->hist_i[i]=s->hist_q[i]=0;
}
static unsigned is_info(unsigned stage)
{
    return stage==INFO_A0||stage==INFO_D0||stage==INFO_A1||stage==INFO_D1;
}
static unsigned is_up(unsigned stage)
{
    return (stage>=UP_S&&stage<=UP_JA)||stage==UP_S2||stage==UP_SBAR2
        ||stage==UP_S3||stage==UP_SBAR3||stage==UP_CPT||stage==UP_CP
        ||stage==UP_CPA||stage==UP_E||stage==UP_B1||stage==UP_DATA;
}
static unsigned is_digital(unsigned stage)
{
    return (stage>=SD&&stage<=JD)||stage==JD_PRIME||stage==DIL||
        stage==RI||stage==UP_CPT||stage==RI_BAR||stage==TRN2D||
        stage==MP||stage==MPA||stage==ED||stage==B1D||stage==DATA;
}
void tones_enter(modem_tones_t *s,unsigned stage)
{
    unsigned prev=s->stage, prev_slot=s->pcm_slot;
    s->stage=stage;s->pos=0;s->phase2=0;s->am=0;
    s->bit_clock=0;s->bit=0;s->hop=MS(450);
    s->pcm_phase=RATE;s->pcm_slot=0;s->pcm_value=0;s->msg_pos=0;s->dframe_pos=6;
    if(!(is_digital(prev)&&is_digital(stage)))s->pcm_prev1=s->pcm_prev2=0;
    if(stage==UP_CPT&&prev==RI)s->pcm_slot=prev_slot;
    s->dil_sp=s->dil_tp=0;
    if(!(is_up(prev)&&is_up(stage))) {
        s->phase=0;
        reset_shaper(s);
    } else {
        /* Preserve the modulator phase/delay across contiguous primary signals. */
        s->symbol_index=0;s->symbol_phase=RATE;
    }
    if(stage==CM) {
        /* ANSam remains audible briefly while the caller starts CM.
         * Repeat the answerer's phase and modulation clock, not a new tone. */
        s->phase2=MS(2700)*STEP(2100);
        s->am=MS(2700)*STEP(15);
    }
    if(stage==L1||stage==PCM_L1)
        for(unsigned i=0;i<21;i++)s->probe_phase[i]=probe_neg[i]?HALF:0;
    if(is_info(stage))s->up_diff=0;
    if(stage==TRN1D||stage==TRN2D||stage==B1D) {s->scrambler=0;s->sign=0;}
    if(stage==UP_TRN||stage==UP_CPT) {s->up_scrambler=0;s->up_diff=0;}
    if(stage==DATA)s->flag_pos=0;
}
void tones_reset(modem_tones_t *s) {
    s->source_symbols=0;s->source_crc=UINT32_C(2166136261);
    s->up_symbols=0;s->up_crc=UINT32_C(2166136261);s->stage=DONE;
    s->up_scrambler=0;s->up_diff=0;s->sign=0;s->scrambler=0;
    s->dil_crc=UINT32_C(2166136261);s->pcm_slot=0;
#ifdef GBA_BIS_ONLY
    tones_enter(s,BIS_WAIT);
#else
    tones_enter(s,DIAL);
#endif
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
/* Digital side (§8.4, §8.6): source DS0 generation and independent
 * 8000-to-8192 Hz hold for speaker output. The 6-bit-label data profile
 * and two-magnitude training profile use no spectral shaping (Sr=0). */
static unsigned gpc(modem_tones_t *s,unsigned bit)
{
    unsigned b=bit^(((s->scrambler>>22)^(s->scrambler>>17))&1u);
    s->scrambler=((s->scrambler<<1)|b)&0x7fffff;
    return b;
}
static uint8_t next_mp_bit(modem_tones_t *s)
{
    unsigned b=s->stage==MP?MP_BITS[s->msg_pos]:MPA_BITS[s->msg_pos];
    if(++s->msg_pos==MP_BITS_N)s->msg_pos=0;
    return b;
}
static unsigned mapper_bit(modem_tones_t *s)
{
    if(s->stage==MP||s->stage==MPA)return next_mp_bit(s);
    if(s->stage==ED)return 0;
    if(s->stage==DATA) {
        unsigned bit=(0x7e>>(s->flag_pos&7))&1u;s->flag_pos++;return bit;
    }
    return 1;
}
static void map_frame(modem_tones_t *s)
{
    unsigned k=s->stage==B1D||s->stage==DATA?6:1;
    for(unsigned i=0;i<6;i++) {
        s->sign^=gpc(s,mapper_bit(s));
        s->dframe[i]=(uint8_t)(s->sign?128:0);
    }
    for(unsigned i=0;i<6;i++) {
        unsigned label=0;
        for(unsigned j=0;j<k;j++)label|=gpc(s,mapper_bit(s))<<j;
        unsigned u=k==6?88-label:(label?72:88);
        s->dframe[i]|=(uint8_t)(127-u);
    }
    s->dframe_pos=0;
}
static uint8_t digital_code(modem_tones_t *s)
{
    unsigned u=80,positive=0;
    switch(s->stage) {
    case SD:case SD_BAR:
        u=(s->pcm_slot==1||s->pcm_slot==4)?0:96;
        positive=(s->pcm_slot<3)^(s->stage==SD_BAR);break;
    case TRN1D:positive=gpc(s,1);s->sign=positive;break;
    case JD:case JD_PRIME: {
        unsigned bit=s->stage==JD?JD_BITS[s->msg_pos]:0;
        if(++s->msg_pos==JD_BITS_N)s->msg_pos=0;
        s->sign^=gpc(s,bit);positive=s->sign;break;
    }
    case DIL: {
        unsigned segment=s->msg_pos, train=DIL_TRAIN[segment];
        unsigned chord=train>>4;
        u=DIL_TP[s->dil_tp]?train:DIL_REF[chord];
        positive=DIL_SP[s->dil_sp];
        if(++s->dil_sp==DIL_SP_N)s->dil_sp=0;
        if(++s->dil_tp==DIL_TP_N)s->dil_tp=0;
        if(++s->symbol_index==(DIL_H[chord]+1u)*6u){
            s->symbol_index=0;s->dil_sp=s->dil_tp=0;
            if(++s->msg_pos==DIL_TRAIN_N)s->msg_pos=0;
        }
        break;
    }
    case RI:case UP_CPT:case RI_BAR:positive=(s->pcm_slot<3)^(s->stage==RI_BAR);break;
    default:
        if(s->dframe_pos>=6)map_frame(s);
        return s->dframe[s->dframe_pos++];
    }
    if(++s->pcm_slot==6)s->pcm_slot=0;
    return (uint8_t)((127-u)|(positive?128:0));
}
/* Digital L1/L2: generate the same probe at the actual DS0 clock,
 * compand to G.711 mu-law and convert back for the local speaker.
 * The later digital-stage codeword CRC deliberately starts at Sd. */
static int pcm_probe(modem_tones_t *s)
{
    static const uint32_t step[21] = {80530637u,161061274u,241591910u,322122547u,402653184u,563714458u,724775731u,805306368u,885837005u,1046898278u,1127428915u,1207959552u,1369020826u,1449551462u,1530082099u,1610612736u,1691143373u,1771674010u,1852204646u,1932735283u,2013265920u};
    if(s->pcm_phase>=RATE){
        s->pcm_phase-=RATE;
        int sum=0;
        for(unsigned i=0;i<21;i++)sum+=wave(&s->probe_phase[i],step[i]);
        int linear=Q14(sum*(s->stage==PCM_L1?768:384));
        unsigned a=(unsigned)(linear<0?-linear:linear)+132;
        if(a>32635)a=32635;
        unsigned segment=0,limit=256;
        while(a>=limit&&segment<7){limit<<=1;segment++;}
        unsigned u=(segment<<4)|((a>>(segment+3))&15);
        unsigned magnitude=((((u&15)*8+132)<<(u>>4))-132+64)>>7;
        s->pcm_value=linear<0?-(int)magnitude:(int)magnitude;
    }
    s->pcm_phase+=8000;
    return s->pcm_value;
}
static int pcm_next(modem_tones_t *s)
{
    if(s->pcm_phase>=RATE){
        s->pcm_phase-=RATE;
        uint8_t code=digital_code(s);
        s->source_crc=(s->source_crc^code)*UINT32_C(16777619);s->source_symbols++;
        if(s->stage==DIL)s->dil_crc=(s->dil_crc^code)*UINT32_C(16777619);
        unsigned u=127-(code&127);
        int magnitude=(((u&15)*8+132)<<(u>>4))-132;
        int linear=(code&128)?magnitude:-magnitude;
        /* Conservative speaker-monitor smoothing (3-tap unity-gain FIR).
         * Keep the source DS0 stream untouched and preserve DIL's dynamic
         * range by allowing all 128 magnitudes before 8-bit quantisation. */
        int filtered=(linear+6*s->pcm_prev1+s->pcm_prev2)>>3;
        s->pcm_prev2=s->pcm_prev1;s->pcm_prev1=linear;
        unsigned shift=s->stage==DIL?8:7;
        int absval=filtered<0?-filtered:filtered;
        int sample=(absval+(1<<(shift-1)))>>shift;
        s->pcm_value=filtered<0?-sample:sample;
    }
    s->pcm_phase+=8000;
    return s->pcm_value;
}
/* 600-baud INFO and the 3200-baud upstream primary channel use a live
 * fixed-point RRC interpolator, with 64 fractional phases. */
static unsigned gpa(modem_tones_t *s,unsigned bit)
{
    unsigned b=(bit^(s->up_scrambler>>22)^(s->up_scrambler>>4))&1;
    s->up_scrambler=((s->up_scrambler<<1)|b)&0x7fffff;
    return b;
}
static void info_symbol(modem_tones_t *s,int16_t *re,int16_t *im)
{
    const uint8_t *bits;unsigned len;
    switch(s->stage){
    case INFO_A0:bits=INFO0A;len=INFO0A_N;break;
    case INFO_D0:bits=INFO0D;len=INFO0D_N;break;
    case INFO_A1:bits=INFO1A;len=INFO1A_N;break;
    default:bits=INFO1D;len=INFO1D_N;break;
    }
    *im=0;
    if(s->symbol_index>=len){*re=0;return;}
    if(bits[s->symbol_index])s->up_diff^=1;
    *re=s->up_diff?-16383:16383;
}
static void upstream_symbol(modem_tones_t *s,int16_t *re,int16_t *im)
{
    static const int16_t constellation[4][2]={{-11585,-11585},{-11585,11585},{11585,11585},{11585,-11585}};
    unsigned idx=0;
#ifdef GBA_DUPLEX
    if(s->stage==UP_DATA) {
        *re=UP_DATA_IQ[s->symbol_index][0];*im=UP_DATA_IQ[s->symbol_index][1];
    } else
#endif
    if(s->stage==UP_B1) {
        *re=UP_B1_IQ[s->symbol_index][0];*im=UP_B1_IQ[s->symbol_index][1];
    } else if(s->stage==UP_PP) {
        *re=PP_IQ[s->msg_pos][0];*im=PP_IQ[s->msg_pos][1];
        if(++s->msg_pos==48)s->msg_pos=0;
    } else if(s->stage==UP_S||s->stage==UP_SBAR||s->stage==UP_S2||
              s->stage==UP_SBAR2||s->stage==UP_S3||s->stage==UP_SBAR3) {
        idx=(s->symbol_index&1)?3:0;
        if(s->stage==UP_SBAR||s->stage==UP_SBAR2||s->stage==UP_SBAR3)idx^=2;
        *re=constellation[idx][0];*im=constellation[idx][1];
    } else {
        const uint8_t *message=0; unsigned len=0;
        switch(s->stage){
        case UP_JA:message=JA_BITS;len=JA_BITS_N;break;
        case UP_CPT:message=CPT_BITS;len=CPT_BITS_N;break;
        case UP_CP:message=CP_BITS;len=CP_BITS_N;break;
        case UP_CPA:message=CPA_BITS;len=CPA_BITS_N;break;
        default:break;
        }
        for(unsigned i=0;i<2;i++) {
            unsigned bit=message?message[s->msg_pos]:1;
            if(message&&++s->msg_pos==len)s->msg_pos=0;
            idx|=gpa(s,bit)<<i;
        }
        if(s->stage!=UP_TRN)idx=(s->up_diff+idx)&3;
        s->up_diff=idx;*re=constellation[idx][0];*im=constellation[idx][1];
    }
    s->up_crc=(s->up_crc^(uint16_t)*re)*UINT32_C(16777619);
    s->up_crc=(s->up_crc^(uint16_t)*im)*UINT32_C(16777619);
    s->up_symbols++;
}
static int shaped_next(modem_tones_t *s)
{
    unsigned info=is_info(s->stage),n=info?9:21;
    if(s->symbol_phase>=RATE) {
        s->symbol_phase-=RATE;
        int16_t re,im;
        if(info)info_symbol(s,&re,&im);else upstream_symbol(s,&re,&im);
        s->hist_i[s->history_pos]=re;s->hist_q[s->history_pos]=im;
        if(++s->history_pos==n)s->history_pos=0;
        s->symbol_index++;
    }
    unsigned phase=s->symbol_phase>>7;
    const int16_t *coeff=info?rrc_cc[phase]:rrc_primary[phase];
    int32_t re=0,im=0;unsigned j=s->history_pos;
    for(unsigned i=0;i<n;i++){
        if(j==0)j=n;--j;
        re+=s->hist_i[j]*coeff[i];im+=s->hist_q[j]*coeff[i];
    }
    s->symbol_phase+=info?600:3200;
    uint32_t p=s->phase;
    uint32_t step=info?STEP(s->stage==INFO_A0||s->stage==INFO_A1?2400:1200)
                      :UINT32_C(958698057); /* round(1828.571428 * 2^32/8192) */
    s->phase+=step;
    /* I*cos - Q*sin at the carrier. Reduce first to avoid overflow. */
    int32_t y=Q14(Q14(re)*sine256[(p+UINT32_C(0x40000000))>>24]
                 -Q14(im)*sine256[p>>24]);
    int out=Q14(y*(info?56:46));
    if(info&&(s->stage==INFO_A0||s->stage==INFO_A1))out+=Q14(28*wave(&s->phase2,STEP(1800)));
    return out;
}
int8_t tones_render(modem_tones_t *s)
{
    if(s->stage==DONE)return 0;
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
    case BIS_MRE:
        /* V.8bis Table 1/2, initiating MRe at -13.5 dB relative level. */
        if(p<MS(400))v=Q14(10*wave(&s->phase,STEP(1375))+10*wave(&s->phase2,STEP(2002)));
        else v=Q14(14*wave(&s->phase,STEP(650)));
        break;
    case BIS_ESR:
        /* ESr segment 1, segment 2 is the V.21(H) mark in BIS_MS. */
        v=Q14(46*wave(&s->phase,STEP(1529))+46*wave(&s->phase2,STEP(2225)));
        break;
    case BIS_MS_FSK:case BIS_ACK_FSK: {
        unsigned high=s->stage==BIS_MS_FSK;
        const uint8_t *bits=high?BIS_MS:BIS_ACK;
        unsigned n=high?BIS_MS_N:BIS_ACK_N;
        unsigned b=s->bit<n?bits[s->bit]:1;
        v=Q14(65*wave(&s->phase,STEP(high?(b?1650u:1850u):(b?980u:1180u))));
        s->bit_clock+=300;
        if(s->bit_clock>=RATE){s->bit_clock-=RATE;s->bit++;}
        break;
    }
    case ANSAM:
        /* V.8 ANSam/: 2100 Hz, 15 Hz AM at 20%, reversals every 450 ms. */
        if(p==s->hop) { s->phase+=HALF; s->hop+=MS(450); }
        v=Q14(wave(&s->phase,STEP(2100))*(65+Q14(13*wave(&s->am,STEP(15)))));
        break;
    case CI: case CM: case JM: case CJ: {
        unsigned b=fsk_bit(s->bit,s->stage==CI?ci:s->stage==CM?cm:s->stage==JM?jm:0);
        uint32_t freq=s->stage==JM?(b?1650u:1850u):(b?980u:1180u);
        v=Q14(65*wave(&s->phase,STEP(freq)));
#ifndef GBA_DUPLEX
        if(s->stage==CM && p<MS(300)) {
            /* Monitor both ends during the initial CM. Fade answerer out
             * over 20ms rather than add a hard audible cut. */
            int level=24;
            if(p>=MS(280))level=(int)((MS(300)-p)*24u>>7);
            v+=Q14(wave(&s->phase2,STEP(2100))*(level+Q14((level>>2)*wave(&s->am,STEP(15)))));
        }
        #endif
        s->bit_clock+=300;
        if(s->bit_clock>=RATE) {
            s->bit_clock-=RATE;
            if(++s->bit==(s->stage==CI?30:90) && s->stage!=CJ) s->bit=0;
        }
        break;
    }
    case TONE_A: case TONE_B:
        if(p==MS(120)) s->phase+=HALF;
        if(s->stage==TONE_A)
            v=Q14(40*wave(&s->phase,STEP(2400))+45*wave(&s->phase2,STEP(1800)));
        else v=Q14(65*wave(&s->phase,STEP(1200)));
        break;
    case L1: case L2: {
        int sum=0;
        for(unsigned i=0;i<21;i++) sum+=wave(&s->probe_phase[i],STEP(probe_freq[i]));
        /* L1 is 6 dB above L2; preserve the phase across the transition. */
        v=Q14(sum*(s->stage==L1?8:4));
        break;
    }
    case PCM_L1:case PCM_L2:v=pcm_probe(s);break;
    case SD:case SD_BAR:case TRN1D:case JD:case JD_PRIME:case DIL:
    case RI:case RI_BAR:case TRN2D:case MP:case MPA:case ED:case B1D:case DATA:
        v=pcm_next(s);break;
    case INFO_A0:case INFO_D0:case INFO_A1:case INFO_D1:
    case UP_S:case UP_SBAR:case UP_PP:case UP_TRN:case UP_JA:case UP_S2:
    case UP_SBAR2:case UP_S3:case UP_SBAR3:case UP_CPT:case UP_CP:case UP_CPA:case UP_E:case UP_B1:case UP_DATA:
        v=shaped_next(s);
        /* Ri continues from the digital side while the analogue side
         * transmits CPt. End on a six-symbol frame boundary. */
#ifndef GBA_DUPLEX
        if(s->stage==UP_CPT)v+=pcm_next(s)/2;
#endif
        break;
    default: break;
    }
    if(v>127) v=127;
    if(v< -128) v= -128;
    return (int8_t)v;
}

int8_t tones_next(modem_tones_t *s) {
    if(s->stage==DONE)return 0;
    if(s->pos>=stage_samples[s->stage])
        tones_enter(s,s->stage==CONNECTED||s->stage==BIS_END?DONE:s->stage+1);
    return tones_render(s);
}
