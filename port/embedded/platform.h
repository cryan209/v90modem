#ifndef MODEM_EMBEDDED_PLATFORM_H
#define MODEM_EMBEDDED_PLATFORM_H
#include <stddef.h>
size_t embedded_heap_high(void);
void embedded_clock_advance(unsigned samples);
int embedded_platform_write(const void *p,size_t n);
void embedded_platform_exit(int status);
#endif
