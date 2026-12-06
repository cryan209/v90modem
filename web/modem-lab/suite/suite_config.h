/* Forced include for the browser test-suite build (tools/build_suite_wasm.py).
 * The lab's portable wasm32 configuration, plus what the native build gets
 * from autoconf or from macOS headers indirectly. */
#include "../wasm/config.h"
#include <sys/select.h>
#ifndef PACKAGE
#define PACKAGE "spandsp"
#endif
#ifndef VERSION
#define VERSION "3.0.0"
#endif
/* Emscripten has no ptys; suite_peer.c provides openpty() on a virtual
 * device the JavaScript runner connects to the driver (docs/labs.md). */
#include <termios.h>
#include <sys/ioctl.h>
int openpty(int *amaster, int *aslave, char *name,
            const struct termios *termp, const struct winsize *winp);
