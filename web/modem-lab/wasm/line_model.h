/* The Modem Lab's synthetic analogue receive channel (line_model.c): what a
 * modem on an analogue loop hears after the network D/A.  Shared by the lab's
 * own engine (browser_peer.c) and the Terminals panel's peers (suite_peer.c).
 * One line per WebAssembly instance. */
#ifndef LINE_MODEL_H
#define LINE_MODEL_H
#include <stdint.h>

/* noise_db: signal-to-noise figure as the lab offers it (0 = off, else 10-80);
 * loss_db 0-30; ppm: the receiver's clock offset, |ppm| <= 100; lookback:
 * samples of history the resampler starts behind (128, or 256 for long runs).
 * Returns -1 on a value out of range.  Resets the line. */
int line_model_config(double noise_db, double loss_db, double ppm, unsigned seed, int lookback);
/* Impair `samples` in place when `active`; always records the first 320 of
 * them for line_model_last(). */
void line_model_apply(int16_t *samples, int count, int active);
int16_t *line_model_last(void);
unsigned line_model_clipped(void);
#endif
