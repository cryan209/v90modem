/* Two independent scripted sound sources. Both are evaluated against one
 * speaker clock, as a line monitor, not a receiver/negotiating modem. */
#include "duplex_call.h"
#include "protocol_fixture.h"
static uint32_t add(call_lane_t *lane,unsigned stage,uint32_t at,uint32_t duration)
{
    call_event_t *e=&lane->e[lane->count++];
    e->start=at;e->end=at+duration;e->stage=stage;
    return e->end;
}
#define A(stage,time) add(a,stage,time,stage_samples[stage])
#define D(stage,time) add(d,stage,time,stage_samples[stage])
void duplex_reset(duplex_call_t *s)
{
    call_lane_t *a=&s->caller,*d=&s->answer;
    a->count=a->index=d->count=d->index=0;
    tones_reset(&a->m);tones_reset(&d->m);
    tones_enter(&a->m,DONE);tones_enter(&d->m,DONE);
    uint32_t t=A(DIAL,0);
    t=A(DIGITS,t)+MS(900);
    /* V.8: four actual CI frames; answer tone begins during the burst. */
    A(CI,t);t+=MS(200);
    /* The answerer stays on ANSam over the first part of CM. */
    uint32_t a_end=A(CM,t+MS(2200));
    uint32_t d_end=D(ANSAM,t);
    d_end=D(JM,d_end+MS(30));
    t=A(CJ,d_end-MS(100));
    (void)a_end;
    /* Phase 2: each endpoint's control-channel messages overlap. The
     * two probing intervals are separated, as in a real exchange. */
    t+=MS(80);
    a_end=A(INFO_A0,t);
    d_end=D(INFO_D0,t);
    a_end=A(TONE_A,a_end);
    d_end=D(TONE_B,d_end);
    t=a_end>d_end?a_end:d_end;
    a_end=A(L1,t);a_end=A(L2,a_end);
    d_end=D(PCM_L1,a_end+MS(80));d_end=D(PCM_L2,d_end);
    d_end=D(INFO_D1,d_end);
    a_end=A(INFO_A1,d_end-MS(35));
    /* Phase 3: analogue sender starts its primary channel. Sd starts
     * during the tail of Ja, which stops as Sd-bar arrives. */
    t=a_end+MS(100);
    a_end=A(UP_S,t);a_end=A(UP_SBAR,a_end);a_end=A(UP_PP,a_end);
    a_end=A(UP_TRN,a_end);a_end=A(UP_JA,a_end);
    d_end=D(SD,a_end-stage_samples[SD]-stage_samples[SD_BAR]);
    d_end=D(SD_BAR,d_end);d_end=D(TRN1D,d_end);d_end=D(JD,d_end);
    a_end=A(UP_S2,d_end-stage_samples[UP_S2]);
    d_end=D(JD_PRIME,d_end);
    a_end=A(UP_SBAR2,d_end);
    d_end=D(DIL,d_end);
    a_end=A(UP_S3,d_end-stage_samples[UP_S3]);
    a_end=A(UP_SBAR3,a_end);
    /* Phase 4: Ri runs throughout CPt. The digital start of MP permits
     * the analogue CP; CP and MP' are likewise concurrent. */
    d_end=D(RI,d_end);
    a_end=A(UP_CPT,d_end-stage_samples[UP_CPT]);
    d_end=D(RI_BAR,d_end);d_end=D(TRN2D,d_end);
    uint32_t mpstart=d_end;
    d_end=D(MP,mpstart);
    a_end=A(UP_CP,mpstart+MS(12));
    mpstart=d_end>a_end?d_end:a_end;
    d_end=D(MPA,mpstart);
    a_end=A(UP_CPA,mpstart+MS(12));
    t=d_end>a_end?d_end:a_end;
    d_end=D(ED,t);d_end=D(B1D,d_end);d_end=D(DATA,d_end);
    a_end=A(UP_E,t);a_end=A(UP_B1,a_end);a_end=A(UP_DATA,a_end);
    s->end=(a_end>d_end?a_end:d_end)+MS(500);
    s->t=0;s->stage=DIAL;s->overlap_samples=0;
    s->source_symbols=0;s->up_symbols=0;
    s->source_crc=d->m.source_crc;s->dil_crc=d->m.dil_crc;s->up_crc=a->m.up_crc;
}
static int8_t lane_sample(call_lane_t *lane,uint32_t t,unsigned *active)
{
    while(lane->index<lane->count&&t>=lane->e[lane->index].end){
        lane->index++;
        if(lane->index>=lane->count||t<lane->e[lane->index].start)tones_enter(&lane->m,DONE);
    }
    if(lane->index>=lane->count||t<lane->e[lane->index].start){*active=0;return 0;}
    call_event_t *e=&lane->e[lane->index];
    if(t==e->start)tones_enter(&lane->m,e->stage);
    *active=1;
    return tones_render(&lane->m);
}
void duplex_next(duplex_call_t *s,int8_t *left,int8_t *right)
{
    *left=*right=0;
    if(s->t>=s->end){s->stage=DONE;return;}
    unsigned a,d;
    *left=lane_sample(&s->caller,s->t,&a);
    *right=lane_sample(&s->answer,s->t,&d);
    if(a&&d)s->overlap_samples++;
    s->t++;
    if(a&&d)s->stage=s->caller.m.stage>s->answer.m.stage?s->caller.m.stage:s->answer.m.stage;
    else if(a)s->stage=s->caller.m.stage;
    else if(d)s->stage=s->answer.m.stage;
    else if(s->t>s->end-MS(500))s->stage=CONNECTED;
    s->source_symbols=s->answer.m.source_symbols;s->source_crc=s->answer.m.source_crc;
    s->up_symbols=s->caller.m.up_symbols;s->up_crc=s->caller.m.up_crc;
    s->dil_crc=s->answer.m.dil_crc;
}
