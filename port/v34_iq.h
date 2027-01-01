/* Complex fixed-point sample; the caller specifies the binary point. */
#ifndef PORT_V34_IQ_H
#define PORT_V34_IQ_H
#include <stdint.h>
typedef struct { int32_t re, im; } v34_fx_complex_t;
#endif
