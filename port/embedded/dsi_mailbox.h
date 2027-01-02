#ifndef MODEM_DSI_MAILBOX_H
#define MODEM_DSI_MAILBOX_H
#include <stdint.h>
/* DSi enhanced-mode/16 MiB memory only. Not compatible with DS NTR 4 MiB.
 * Host owns command/request and ingress bytes until request==done.
 * Firmware owns responses. DSI_INIT mode: 32 (V.32bis), 34, 90 or 92.
 * No dual-core concurrent modem execution. */
#define DSI_MAILBOX_ADDRESS 0x02fe0000u
#define DSI_MODEM_MAGIC 0x4d4f444du
enum {DSI_INIT=1,DSI_PCM=2,DSI_SEND=3,DSI_RECEIVE=4,DSI_CLOSE=5,DSI_QUERY=6};
typedef struct {
    uint32_t magic,request,done,command,mode,calling,length;
    int32_t result;
    uint32_t rate,rx_rate,tx_rate,lapm,pcm,heap_high,rx_bytes,exit_status;
    uint8_t ingress[16384],egress[16384];
} dsi_mailbox_t;
#endif
