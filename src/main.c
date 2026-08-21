/*
 * ESP-NOW receiver application entry.
 *
 * Controls:
 *   - CLI over the default console (UART0 or native USB):
 *       b  start bind          r  erase bind + re-bind
 *       s  status              h  help
 *   - BOOT button (GPIO9 on Qt Py ESP32-C3, active low):
 *       short press  -> start bind
 *       long  press  -> erase bind
 */
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "espnow_rx.h"
#include "esprc_protocol.h"
#include "pwm_out.h"
#include "storage.h"

static const char *TAG = "main";

#ifndef BIND_BUTTON_GPIO
#define BIND_BUTTON_GPIO GPIO_NUM_9   /* BOOT button on Qt Py ESP32-C3 */
#endif

static void print_status(void)
{
    const uint16_t *ch = espnow_rx_get_channels();
    printf("\n--- ESP-NOW RX status ---\n");
    printf("  state     : %s\n", espnow_rx_state_str(espnow_rx_state()));
    printf("  binds     : %u\n", espnow_rx_get_bind_count());
    const rx_bind_t *binds = espnow_rx_get_binds();
    for (uint8_t i = 0; i < espnow_rx_get_bind_count(); i++) {
        printf("    [%u] " MACSTR " ch %u\n", i + 1, MAC2STR(binds[i].mac),
               binds[i].channel);
    }
    printf("  packets   : %lu (crc err %lu)\n",
           (unsigned long)espnow_rx_get_packets(),
           (unsigned long)espnow_rx_get_crc_errors());
    printf("  acks sent : %lu\n", (unsigned long)espnow_rx_get_acks());
    printf("  rssi      : %d dBm\n", espnow_rx_get_rssi());
    printf("  ch1..%d us :", PWM_CHANNEL_COUNT);
    for (int i = 0; i < PWM_CHANNEL_COUNT; i++) {
        printf(" %u", ch[i]);
    }
    printf("\n");
}

static void cli_task(void *arg)
{
    printf("\nESP-NOW RX CLI\n");
    printf("  'b' bind   'r' erase bind   's' status   'h' help\n");

    for (;;) {
        int c = getchar();
        if (c < 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        switch (c) {
            case 'b':
            case 'B':
                espnow_rx_start_bind();
                break;
            case 'r':
            case 'R':
                espnow_rx_reset_bind();
                break;
            case 's':
            case 'S':
                print_status();
                break;
            case 'h':
            case 'H':
                printf("  'b' bind   'r' erase bind   's' status   'h' help\n");
                break;
            default:
                break;
        }
    }
}

static void button_task(void *arg)
{
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << BIND_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    int64_t press_start_ms = 0;
    for (;;) {
        if (gpio_get_level(BIND_BUTTON_GPIO) == 0) {      /* pressed */
            if (press_start_ms == 0) {
                press_start_ms = esp_timer_get_time() / 1000;
            } else if ((esp_timer_get_time() / 1000) - press_start_ms > 2000) {
                ESP_LOGW(TAG, "Long press - erasing bind");
                espnow_rx_reset_bind();
                press_start_ms = 0;
                vTaskDelay(pdMS_TO_TICKS(500));
            }
        } else {
            if (press_start_ms != 0) {
                int64_t dur = (esp_timer_get_time() / 1000) - press_start_ms;
                if (dur >= 50 && dur <= 2000) {
                    ESP_LOGI(TAG, "Short press (%lld ms) - starting bind",
                             (long long)dur);
                    espnow_rx_start_bind();
                }
                press_start_ms = 0;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void app_main(void)
{
    ESP_ERROR_CHECK(storage_init());
    pwm_out_init();
    ESP_ERROR_CHECK(espnow_rx_init());

    xTaskCreatePinnedToCore(cli_task, "cli", 4096, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(button_task, "btn", 4096, NULL, 5, NULL, 0);

    ESP_LOGI(TAG, "ESP-NOW receiver ready - short press BOOT to bind, "
                  "long press to erase bind");
}