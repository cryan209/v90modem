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
 * build.  The suite's bearer is the native one, so this one leaves the
 * samples alone. */
#include <stdint.h>
void browser_receive_line(int16_t *samples, int count)
{
    (void) samples;
    (void) count;
}
