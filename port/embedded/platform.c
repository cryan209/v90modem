/* Shared newlib hooks. The host pipe and firmware provide only the platform
 * write/exit callbacks; every file/socket diagnostic is explicitly unavailable.
 * Sample time is a media clock, NOT a physical CPU benchmark. */
#include <stdint.h>
#include <stddef.h>
#include <errno.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>
#include <dirent.h>
#include "platform.h"
#ifndef EMBEDDED_HEAP_BYTES
#define EMBEDDED_HEAP_BYTES (8*1024*1024)
#endif
static unsigned char heap[EMBEDDED_HEAP_BYTES] __attribute__((aligned(8)));
static size_t top,high;
static uint64_t sample_clock;
size_t embedded_heap_high(void){return high;}
void embedded_clock_advance(unsigned n){sample_clock+=n;}
void *_sbrk(ptrdiff_t n){
    if(n<0&&(size_t)-n>top){errno=ENOMEM;return (void *)-1;}
    if(n>0&&(size_t)n>sizeof heap-top){errno=ENOMEM;return (void *)-1;}
    void *p=heap+top;top+=n;if(top>high)high=top;return p;
}
int _write(int fd,const void *p,size_t n){
    (void)fd;return embedded_platform_write(p,n);
}
int _read(int fd,void *p,size_t n){(void)fd;(void)p;(void)n;errno=ENOSYS;return -1;}
int _close(int f){(void)f;return 0;}
int _fstat(int f,struct stat *st){(void)f;st->st_mode=S_IFCHR;return 0;}
int _isatty(int f){(void)f;return 1;}
off_t _lseek(int f,off_t n,int w){(void)f;(void)n;(void)w;errno=ENOSYS;return -1;}
int _open(const char *p,int f,int m){(void)p;(void)f;(void)m;errno=ENOENT;return -1;}
int _unlink(const char *p){(void)p;errno=ENOSYS;return -1;}
int _stat(const char *p,struct stat *st){(void)p;(void)st;errno=ENOENT;return -1;}
int _getpid(void){return 1;}
int _kill(int p,int s){(void)p;(void)s;errno=ENOSYS;return -1;}
void _exit(int status){embedded_platform_exit(status);for(;;){}}
int _gettimeofday(struct timeval *tv,void *z){(void)z;tv->tv_sec=sample_clock/8000;tv->tv_usec=(sample_clock%8000)*125;return 0;}
int clock_gettime(clockid_t c,struct timespec *ts){(void)c;ts->tv_sec=sample_clock/8000;ts->tv_nsec=(sample_clock%8000)*125000;return 0;}
int usleep(useconds_t us){(void)us;return 0;}
int mkdir(const char *p,mode_t mode){(void)p;(void)mode;errno=ENOSYS;return -1;}
DIR *opendir(const char *p){(void)p;errno=ENOENT;return 0;}
struct dirent *readdir(DIR *d){(void)d;return 0;}
int closedir(DIR *d){(void)d;return 0;}
