/*
 * NVS persistence for the ESP-NOW receiver: bind info + failsafe.
 */
#ifndef STORAGE_H
#define STORAGE_H

#include <stdint.h>
#include "esp_err.h"
#include "esprc_protocol.h"

/* Number of remembered TX pairings (bind memory slots) */
#define MAX_BIND_SLOTS 4

/* Bound TX identity */
typedef struct {
    uint8_t mac[ESPNOW_ETH_ALEN];
    uint8_t channel;            /* 1..13 */
} rx_bind_t;

#define FAILSAFE_HOLD 0         /* keep last received values */
#define FAILSAFE_SET 1          /* output preset failsafe values */

/* Failsafe configuration */
typedef struct {
    uint8_t mode;               /* FAILSAFE_HOLD / FAILSAFE_SET */
    uint16_t ch[MAX_OUTPUT_CHANNELS]; /* servo us values when mode == FAILSAFE_SET */
} rx_failsafe_t;

esp_err_t storage_init(void);

esp_err_t storage_load_binds(rx_bind_t *binds, uint8_t *count);
esp_err_t storage_save_binds(const rx_bind_t *binds, uint8_t count);
esp_err_t storage_erase_binds(void);

esp_err_t storage_load_failsafe(rx_failsafe_t *fs);
esp_err_t storage_save_failsafe(const rx_failsafe_t *fs);

#endif /* STORAGE_H */
