#ifndef MODEM_EMBEDDED_TIME_H
#define MODEM_EMBEDDED_TIME_H
#include_next <time.h>
#ifndef CLOCK_MONOTONIC
#define CLOCK_MONOTONIC 1
#endif
int clock_gettime(clockid_t,struct timespec *);
#endif
