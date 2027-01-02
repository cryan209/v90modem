/* Single-thread bare-metal adapter for the real engine. Derived from the browser adapter.
 * ITU-T V.90 §5: preserve DS0 bytes.
 * Each firmware or test process owns one engine. No SIP, PTY, fax, or OS audio.
 * V.250 §6.5 framing settings are supplied through the existing engine API.
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "modem_engine.h"
#include "data_interface.h"
#include "line_monitor.h"


static uint8_t received[16384];
static int received_n, connected_rate;

static di_connect_info_cb_t connect_info;
static v250_connect_report_t report;
static v250_ctl_t settings;

int embedded_init(int mode,int calling) {
    received_n=connected_rate=0;memset(&report,0,sizeof report);
    v250_ctl_reset(&settings);
    const char *name=mode==92?"v92":mode==91?"v91":mode==90?"v90":mode==34?"v34":"v32bis";
    setenv("ME_MODE",name,1);
    setenv("ME_DATA_FRAMING","lapm",1);
    setenv("ME_V90_DATA_LEAN","1",1);
    setenv("ME_V90_JA_HEURISTIC_FALLBACK_MS","0",1);
    setenv("ME_V90_P3_JA_SCAN_SYNC","1",1);
    setenv("ME_V90_UPSTREAM_3429","0",1);
    if(mode==92)settings.pig=0;
    if((mode==90||mode==92)&&calling)setenv("ME_V90_ROLE","analogue",1);
    else unsetenv("ME_V90_ROLE");
    me_set_verbose(0);me_init();me_set_law(ME_LAW_ULAW);
    if(calling)me_dial("embedded-peer");
    me_on_sip_connected();return 0;
}
int embedded_step(const uint8_t *in,uint8_t *out,int n) {
    me_pump_dte();me_rx_g711(in,n);me_replay_wait_workers();
    me_tx_g711(out,n);me_replay_wait_workers();return me_get_state();
}
int embedded_send(const uint8_t *p,int n){return me_put_data(p,n);}
int embedded_rate(void){return connected_rate;}
int embedded_rx_rate(void){return report.rx_rate;}
int embedded_lapm(void){return report.ec&&!strcmp(report.ec,"LAPM");}
int embedded_pcm_mode(void){return report.carrier&&(!strcmp(report.carrier,"V90")||!strcmp(report.carrier,"V92")||!strcmp(report.carrier,"V91"));}
int embedded_tx_rate(void){return report.tx_rate;}
int embedded_received(uint8_t *p,int max){
    int n=received_n<max?received_n:max;
    memcpy(p,received,n);memmove(received,received+n,received_n-n);received_n-=n;return n;
}
void embedded_destroy(void){me_destroy();}
void di_get_v250_settings(v250_ctl_t *out) { *out=settings; }
void di_on_connected(int rate) {
    connected_rate=rate; memset(&report,0,sizeof report);
    if(connect_info) connect_info(rate,&report);
    /* V.250 6.4.3: a scalar CONNECT is not two directional PCM rates. */
    if(!report.tx_rate && (!report.carrier || (strcmp(report.carrier,"V90") && strcmp(report.carrier,"V92"))))report.tx_rate=rate;
}
void di_set_connect_info_cb(di_connect_info_cb_t cb) { connect_info=cb; }
void di_on_disconnected_cause(const char *s,int o) {(void)s;(void)o;connected_rate=0;}
void di_on_call_failed(int s) {(void)s;connected_rate=0;}
int di_read_data(uint8_t *p,int n) {(void)p;(void)n;return 0;}
int di_write_data(const uint8_t *p,int n) {
    /* Match the native DTE data-port gate: startup bytes are not host data. */
    if(!connected_rate)return n;
    int copy=n; if(copy>(int)sizeof received-received_n)copy=(int)sizeof received-received_n;
    memcpy(received+received_n,p,copy); received_n+=copy; return copy;
}
void di_set_modulation_ops(di_ms_set_cb_t a,di_ms_get_cb_t b,di_ms_reset_cb_t c){(void)a;(void)b;(void)c;}
void di_set_modulation_limits_op(di_ms_limits_cb_t a){(void)a;}
void di_set_link_detail_cb(di_link_detail_cb_t a){(void)a;}
void di_set_break_cb(di_break_cb_t a){(void)a;}
void di_set_loop3_cb(di_loop3_cb_t cb){(void)cb;}
void di_set_pmhr_cb(di_pmhr_cb_t a){(void)a;}
void di_report_pmhr(int a){(void)a;}
void di_update_link(const v250_connect_report_t *a,const char *b,const char *c){(void)a;(void)b;(void)c;}
int di_fax_active(void){return 0;}
/* No AT interpreter here: S10 at its factory default, 14 (tenths of a second), as data_interface.c returns before one exists. */
int di_carrier_loss_delay(void){return 14;}
int di_fax_rx(const int16_t *a,int n){(void)a;return n;}
int di_fax_tx(int16_t *a,int n){memset(a,0,n*sizeof(*a));return n;}
int di_fax_v34hdx_profile(int a,int *b,int *c){(void)a;(void)b;(void)c;return 0;}
void di_fax_v34hdx_set_channel(int a){(void)a;}
int di_fax_v34hdx_get_request(int *a){(void)a;return 0;}
int di_fax_v34hdx_start_control(int a){(void)a;return -1;}
void di_fax_v34hdx_advance(int a){(void)a;}
int di_fax_v34hdx_get_bit(void){return 1;}
void di_fax_v34hdx_put_bit(int a){(void)a;}
int di_fax_v34hdx_get_mode(void){return 0;}

/* DTE writes directly to the engine queue, no separate PTY buffer. */
int di_queued_data(void){return 0;}
bool di_local_hangup_requested(void){return false;}
