#ifndef GBA_DUPLEX_CALL_H
#define GBA_DUPLEX_CALL_H
#include "modem_tones.h"
typedef struct {
    uint32_t start,end;
    unsigned stage;
} call_event_t;
typedef struct {
    modem_tones_t m;
    call_event_t e[30];
    unsigned count,index;
} call_lane_t;
typedef struct {
    call_lane_t caller,answer;
    uint32_t t,end,overlap_samples;
    unsigned stage;
    uint32_t source_symbols,source_crc,up_symbols,up_crc,dil_crc;
} duplex_call_t;
void duplex_reset(duplex_call_t *s);
void duplex_next(duplex_call_t *s,int8_t *left,int8_t *right);
#endif
