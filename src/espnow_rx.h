/*
 * ESP-NOW receiver core.
 *
 * Protocol (mirrors the EdgeTX openx1 TX):
 *   - Bind:  TX broadcasts a BIND packet on BIND_CH (1); its idx field
 *            carries the working channel. We reply BIND so the TX learns
 *            our MAC, remember the pairing in NVS (up to MAX_BIND_SLOTS)
 *            and switch channel.
 *   - Data:  TX sends a DATA packet (idx, crc16, ch[32]) on the working
 *            channel ~every 20 ms. We validate CRC, output the channels
 *            as servo pulses and reply ACK echoing idx + crc.
 *   - Link:  if no valid DATA for LINK_LOSS_MS we go to RX_LINK_LOST and
 *            apply the failsafe.
 */
#ifndef ESPNOW_RX_H
#define ESPNOW_RX_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "storage.h"

typedef enum {
    RX_IDLE = 0,
    RX_BINDING,    /* listening on BIND_CH for the TX bind broadcast */
    RX_BOUND,      /* link active */
    RX_LINK_LOST   /* no DATA for LINK_LOSS_MS, failsafe applied */
} rx_state_t;

esp_err_t espnow_rx_init(void);
void espnow_rx_start_bind(void);   /* re-enter bind mode (button / CLI) */
void espnow_rx_reset_bind(void);   /* erase saved bind and wait for a new one */

rx_state_t espnow_rx_state(void);
const char *espnow_rx_state_str(rx_state_t s);
bool espnow_rx_link_ok(void);

uint8_t espnow_rx_get_bind_count(void);
const rx_bind_t *espnow_rx_get_binds(void);

const uint16_t *espnow_rx_get_channels(void); /* servo us per channel */
int8_t espnow_rx_get_rssi(void);
uint32_t espnow_rx_get_packets(void);
uint32_t espnow_rx_get_crc_errors(void);
uint32_t espnow_rx_get_acks(void);

#endif /* ESPNOW_RX_H */
