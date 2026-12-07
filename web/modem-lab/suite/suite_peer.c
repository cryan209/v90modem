/* Browser test suite: the peer half (v90_engine_peer.c without main()).
 *
 * data_interface.c opens its DTE port with openpty().  Emscripten has no ptys,
 * so this openpty() returns two descriptors on devices the runner backs with
 * byte queues (suite-runner.mjs): the master is the engine's end, read and
 * written by data_interface.c exactly as natively; the driver holds the other
 * end through a device of its own.  The reader thread is replaced by
 * di_reader_step() (DI_EXTERNAL_READER), which the runner calls before every
 * frame and whenever the driver touches the PTY. */
#include <emscripten.h>
#include <termios.h>
#include <sys/ioctl.h>
#include <string.h>

EM_JS(int, suite_openpty_js, (int which), {
    return Module.suiteHost.openpty(FS, which);
});

int openpty(int *amaster, int *aslave, char *name,
            const struct termios *termp, const struct winsize *winp)
{
    (void) termp;
    (void) winp;
    *amaster = suite_openpty_js(0);
    *aslave = suite_openpty_js(1);
    if (name)
        strcpy(name, "/dev/suite_pts");
    return (*amaster < 0 || *aslave < 0) ? -1 : 0;
}

/* modem_engine.c calls the lab's analogue-line hook in every __EMSCRIPTEN__
 * build, on the waveform after the network D/A (the DS0 codewords are
 * already consumed byte-exact).  The suite's bearer is the native one, so the
 * line stays off unless the Terminals panel configures it for a side on an
 * analogue loop (terminal-pair.mjs); then it is the lab's line_model.c. */
#include <stdint.h>
#include "../wasm/line_model.h"

static int suite_line_on;

EMSCRIPTEN_KEEPALIVE int suite_line_config(double noise_db, double loss_db, double ppm, unsigned seed)
{
    int r = line_model_config(noise_db, loss_db, ppm, seed, 128);

    if (r == 0)
        suite_line_on = noise_db != 0 || loss_db != 0 || ppm != 0;
    return r;
}

void browser_receive_line(int16_t *samples, int count)
{
    if (suite_line_on)
        line_model_apply(samples, count, 1);
}
