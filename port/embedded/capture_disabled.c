/* The no-filesystem target does not offer diagnostic capture. Fail closed. */
#include "async_capture.h"
#include <errno.h>
async_capture_t *async_capture_open(const char *p,size_t n){(void)p;(void)n;errno=ENOSYS;return 0;}
int async_capture_push(async_capture_t *s,const void *p,size_t n){(void)s;(void)p;(void)n;return 0;}
int async_capture_flush(async_capture_t *s){if(!s)return 0;errno=ENOSYS;return -1;}
int async_capture_close(async_capture_t *s,async_capture_stats_t *r){(void)r;if(!s)return 0;errno=ENOSYS;return -1;}
