#ifndef GBA_MODEM_TONES_H
#define GBA_MODEM_TONES_H
#include <stdint.h>
#define RATE 8192u
#define MS(n) (((n)*RATE+500u)/1000u)
/* Scripted mono presentation of both sides; individual waveform
 * sequences are real, but we do not implement full duplex negotiation. */
enum demo_stage {
    DIAL,DIGITS,WAIT_ANSWER,ANSAM,CM,JM,CJ,
    INFO_A0,INFO_D0,TONE_A,TONE_B,L1,L2,PCM_L1,PCM_L2,INFO_D1,INFO_A1,
    UP_S,UP_SBAR,UP_PP,UP_TRN,UP_JA,SD,SD_BAR,TRN1D,JD,UP_S2,
    JD_PRIME,UP_SBAR2,DIL,UP_S3,UP_SBAR3,RI,UP_CPT,RI_BAR,
    TRN2D,MP,UP_CP,MPA,UP_CPA,UP_E,UP_B1,ED,B1D,DATA,CONNECTED,BIS_WAIT,BIS_MRE,BIS_GAP,BIS_ESR,BIS_MS_FSK,BIS_ACK_GAP,BIS_ACK_FSK,BIS_END,UP_DATA,CI,DONE,STAGES
};
typedef struct {
    uint32_t pos, phase, phase2, am, bit_clock, bit, probe_phase[21], hop;
    uint32_t pcm_phase, pcm_slot, scrambler, source_symbols, source_crc;
    uint32_t up_scrambler, symbol_phase, up_symbols, up_crc, flag_pos, dil_crc;
    unsigned stage, sign, dframe_pos, up_diff, history_pos, msg_pos, symbol_index;
    int pcm_value, pcm_prev1, pcm_prev2;
    unsigned dil_sp,dil_tp;
    uint8_t dframe[6];
    int16_t hist_i[21],hist_q[21];
} modem_tones_t;
void tones_reset(modem_tones_t *s);
int8_t tones_next(modem_tones_t *s);
void tones_enter(modem_tones_t *s,unsigned stage);
int8_t tones_render(modem_tones_t *s);
extern const uint32_t stage_samples[STAGES];
extern const char *const stage_name[STAGES];
#endif
