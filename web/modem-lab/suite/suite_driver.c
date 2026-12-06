/* Browser test suite: the driver half (engine_pair_test.c's spawn()).
 *
 * Natively engine_pair_test forks two v90_engine_peer processes, feeds them
 * frames over pipes and talks to each one's DTE over its PTY.  Here each peer
 * is a separate WebAssembly instance: the runner (suite-runner.mjs) prepares
 * one per side before main() runs, since the generated loader is
 * asynchronous, and binds it in Module.suiteHost.spawn(), checking that the
 * environment asked for here is the one it prepared.  This file gives the
 * driver file descriptors on emulated devices instead:
 *
 *   to_fd    frames in: 2-byte length + codewords, exactly as on the pipe
 *   from_fd  the peer's transmitted frame, read back
 *   pty_path the DTE side of the peer's PTY (non-blocking, ~1 KB deep)
 *
 * The peer's stderr is appended to log_path, so --X-log and the final
 * "closed loop:" line are graded from a file just as they are natively.
 * Nothing in the engine or the grading changes. */
#include <emscripten.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

EM_JS(int, suite_spawn_js, (const char *name, const char *pty_path, const char *log_path,
                            int call, int alaw, int linear, const char *env_block), {
    return Module.suiteHost.spawn(FS, {
        name: UTF8ToString(name),
        ptyPath: UTF8ToString(pty_path),
        logPath: UTF8ToString(log_path),
        call: !!call, alaw: !!alaw, linear: !!linear,
        env: UTF8ToString(env_block).split('\n').filter(Boolean),
    });
});

int suite_spawn(const char *name, const char *pty_path, const char *log_path,
                int call, int alaw, int linear, const char *const *env, int n_env,
                int *to_fd, int *from_fd)
{
    char block[8192];
    size_t used = 0;
    char in_path[96], out_path[96];
    int id;

    block[0] = '\0';
    /* spawn() sets this before the side's own --X-env entries. */
    used += (size_t) snprintf(block, sizeof(block), "ME_MEDIA_CLOCK=1\n");
    for (int i = 0; i < n_env && used < sizeof(block); i++)
        used += (size_t) snprintf(block + used, sizeof(block) - used, "%s\n", env[i]);
    if (used >= sizeof(block))
        return -1;
    id = suite_spawn_js(name, pty_path, log_path, call, alaw, linear, block);
    if (id < 0)
        return -1;
    snprintf(in_path, sizeof(in_path), "/dev/suite_in_%d", id);
    snprintf(out_path, sizeof(out_path), "/dev/suite_out_%d", id);
    *to_fd = open(in_path, O_WRONLY);
    *from_fd = open(out_path, O_RDONLY);
    return (*to_fd < 0 || *from_fd < 0) ? -1 : 0;
}
