/*
 * NVS persistence for the ESP-NOW receiver: bind info + failsafe.
 */
#ifndef STORAGE_H
#define STORAGE_H

#include <stdint.h>
#include "esp_err.h"
#include "esprc_protocol.h"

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

esp_err_t storage_load_bind(rx_bind_t *bind);
esp_err_t storage_save_bind(const rx_bind_t *bind);
esp_err_t storage_erase_bind(void);

esp_err_t storage_load_failsafe(rx_failsafe_t *fs);
esp_err_t storage_save_failsafe(const rx_failsafe_t *fs);

#endif /* STORAGE_H */
