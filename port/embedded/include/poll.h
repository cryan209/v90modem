#ifndef MODEM_EMBEDDED_POLL_H
#define MODEM_EMBEDDED_POLL_H
#include <errno.h>
struct pollfd {int fd; short events,revents;};
typedef unsigned nfds_t;
#define POLLIN 1
#define POLLOUT 4
static inline int poll(struct pollfd *p,nfds_t n,int ms){(void)p;(void)n;(void)ms;errno=ENOSYS;return -1;}
#endif
