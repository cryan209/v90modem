#ifndef MODEM_EMBEDDED_SOCKET_H
#define MODEM_EMBEDDED_SOCKET_H
#include <errno.h>
#define AF_UNIX 1
#define SOCK_STREAM 1
typedef unsigned socklen_t;
struct sockaddr {unsigned short sa_family; char sa_data[14];};
static inline int socket(int a,int b,int c){(void)a;(void)b;(void)c;errno=ENOSYS;return -1;}
static inline int connect(int d,const struct sockaddr *a,socklen_t n){(void)d;(void)a;(void)n;errno=ENOSYS;return -1;}
#endif
