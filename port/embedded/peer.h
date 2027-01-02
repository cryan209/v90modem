#ifndef MODEM_EMBEDDED_PEER_H
#define MODEM_EMBEDDED_PEER_H
#include <stdint.h>
int embedded_init(int mode,int calling);
int embedded_step(const uint8_t *in,uint8_t *out,int n);
int embedded_send(const uint8_t *p,int n);
int embedded_rate(void);
int embedded_rx_rate(void);
int embedded_tx_rate(void);
int embedded_lapm(void);
int embedded_pcm_mode(void);
int embedded_received(uint8_t *p,int max);
void embedded_destroy(void);
#endif
