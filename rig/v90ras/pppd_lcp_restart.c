/* pppd plugin: let a "multilink" pppd survive LCP restarting on a link whose
 * peer declined multilink.
 *
 * pppd 2.5.2's mp_join_bundle() makes a new PPP unit every time LCP opens
 * without MRRU, without asking whether this link already has one.  When LCP
 * restarts (RFC 1661 4.3: a ConfReq in Opened, which a peer's late repeat is)
 * the second unit cannot take the channel and pppd exits:
 *     in make_ppp_unit, already had /dev/ppp open?
 *     Couldn't attach to PPP unit 0: Invalid argument
 * Such a link is an ordinary PPP link, and with "multilink" off pppd restarts
 * it correctly, so turn it off for the rest of this process at that point.
 * A link that did join a bundle (mp_on()) is left alone.
 *
 * Declared by hand from pppd.h 2.5.2 (Debian's ppp-dev is not installed).
 * pppd refuses a plugin whose pppd_version differs from its own, and then does
 * not start: rebuild, or drop the "plugin" option, when ppp is upgraded.
 *
 *   gcc -O2 -Wall -Wextra -shared -fPIC -o v90ras-lcp-restart.so pppd_lcp_restart.c
 */
#include <stdbool.h>

enum { NF_PHASE_CHANGE = 1 };
enum { PHASE_ESTABLISH = 4 };

extern bool multilink;
extern bool mp_on(void);
extern int ppp_ifunit(void);
extern void notice(const char *fmt, ...);
extern void ppp_add_notify(int type, void (*func)(void *ctx, int arg), void *ctx);

char pppd_version[] = "2.5.2";

static void phase_changed(void *ctx, int phase)
{
    (void) ctx;
    if (phase == PHASE_ESTABLISH && multilink && !mp_on() && ppp_ifunit() >= 0) {
        notice("LCP down on a link without multilink: it keeps its interface if LCP reopens");
        multilink = false;
    }
}

void plugin_init(void)
{
    ppp_add_notify(NF_PHASE_CHANGE, phase_changed, 0);
}
