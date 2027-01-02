#ifndef MODEM_SINGLE_THREAD_PTHREAD_H
#define MODEM_SINGLE_THREAD_PTHREAD_H
/* Single-threaded port. Existing inline replay worker handles CP
 * when creation is unavailable. Never run concurrent modem callbacks. */
#include <errno.h>
#include <sys/types.h>
#define PTHREAD_MUTEX_INITIALIZER 0
#define PTHREAD_COND_INITIALIZER 0
static inline int pthread_mutex_init(pthread_mutex_t *p,const void *a){(void)a;*p=0;return 0;}
static inline int pthread_mutex_destroy(pthread_mutex_t *p){(void)p;return 0;}
static inline int pthread_mutex_lock(pthread_mutex_t *p){(void)p;return 0;}
static inline int pthread_mutex_unlock(pthread_mutex_t *p){(void)p;return 0;}
static inline int pthread_cond_init(pthread_cond_t *p,const void *a){(void)a;*p=0;return 0;}
static inline int pthread_cond_destroy(pthread_cond_t *p){(void)p;return 0;}
static inline int pthread_cond_signal(pthread_cond_t *p){(void)p;return 0;}
static inline int pthread_cond_broadcast(pthread_cond_t *p){(void)p;return 0;}
static inline int pthread_cond_wait(pthread_cond_t *p,pthread_mutex_t *m){(void)p;(void)m;return ENOSYS;}
static inline int pthread_create(pthread_t *p,const void *a,void *(*f)(void*),void *v){(void)p;(void)a;(void)f;(void)v;return ENOSYS;}
static inline int pthread_join(pthread_t p,void **r){(void)p;(void)r;return ENOSYS;}
#endif
