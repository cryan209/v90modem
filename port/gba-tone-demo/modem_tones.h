#ifndef GBA_MODEM_TONES_H
#define GBA_MODEM_TONES_H
#include <stdint.h>
#define RATE 8192u
#define MS(n) (((n)*RATE+500u)/1000u)
enum demo_stage { DIAL, DIGITS, WAIT_ANSWER, ANSAM, CM, JM, CJ,
                  TONE_A, TONE_B, L1, L2, SD, SD_BAR, TRN1D, CONNECTED, DONE, STAGES };
typedef struct {
    uint32_t pos, phase, phase2, am, bit_clock, bit, probe_phase[21], hop;
    uint32_t pcm_phase, pcm_slot, scrambler, source_symbols, source_crc;
    int pcm_value;
    unsigned stage;
} modem_tones_t;
void tones_reset(modem_tones_t *s);
int8_t tones_next(modem_tones_t *s);
extern const uint32_t stage_samples[STAGES];
extern const char *const stage_name[STAGES];
#endif
