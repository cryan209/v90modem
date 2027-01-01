#ifndef GBA_DEMO_H
#define GBA_DEMO_H
#include "modem_tones.h"
#ifdef GBA_DUPLEX
#include "duplex_call.h"
typedef duplex_call_t demo_t;
#define demo_reset duplex_reset
#define demo_next duplex_next
#else
typedef modem_tones_t demo_t;
#define demo_reset tones_reset
static inline void demo_next(demo_t *s,int8_t *a,int8_t *b){*a=*b=tones_next(s);}
#endif
#endif
