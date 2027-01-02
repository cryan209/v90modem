#ifndef EMBEDDED_LS_SCRATCH_H
#define EMBEDDED_LS_SCRATCH_H
/* V.92 6.4.2 / 9.6.1 least-squares workspace. Valid ONLY in a
 * single-threaded non-reentrant receiver. The channel fit, prefilter
 * design and equalizer solves run sequentially; the refit feed-forward
 * solve's matrix is dead before solve_fb_limited can run. None of
 * the routines call out to a callback or continue using the temporary
 * matrix after return. Persistent trained taps and normal equations
 * remain in the owning receiver structure. */
#define EMBEDDED_LS_DOUBLES (2*128*128)
extern double embedded_ls_scratch[EMBEDDED_LS_DOUBLES];
#endif
