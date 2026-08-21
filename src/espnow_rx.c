#include "espnow_rx.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esprc_protocol.h"
#include "pwm_out.h"
#include "storage.h"

#define RX_EVT_QUEUE_LEN 8
#define RX_TASK_STACK 4096
#define RX_TASK_PRIO 5
#define RX_TASK_CORE 0   /* ESP32-C3 is single-core, only core 0 exists */
#define LINK_LOSS_MS 500
#define FS_CHECK_MS 50

static const char *TAG = "espnow_rx";

/* ---- frame queue (passed by value, no malloc in the WiFi callback) ---- */
typedef struct {
    uint8_t mac[ESPNOW_ETH_ALEN];
    uint8_t data[sizeof(TXPacket_t)];
    uint16_t len;
    int8_t rssi;
} rx_event_t;

/* ---- state ---- */
static volatile rx_state_t state = RX_IDLE;
static rx_bind_t binds[MAX_BIND_SLOTS]; /* remembered TX pairings */
static uint8_t bind_count = 0;          /* number of valid slots */
static uint8_t active_idx = 0xFF;       /* index of the active slot */

static uint16_t servo_us[MAX_OUTPUT_CHANNELS];
static rx_failsafe_t failsafe;

static volatile int8_t rssi = 0;
static volatile uint32_t packets_rx = 0;
static volatile uint32_t packets_crc_err = 0;
static volatile uint32_t acks_sent = 0;

static esp_now_peer_info_t tx_peer;
static QueueHandle_t evt_q;
static int64_t last_rx_us = 0;

/* Index of the slot matching mac, or -1 */
static int8_t find_bind_slot(const uint8_t *mac)
{
    for (uint8_t i = 0; i < bind_count; i++) {
        if (memcmp(binds[i].mac, mac, ESPNOW_ETH_ALEN) == 0) {
            return (int8_t)i;
        }
    }
    return -1;
}

/* Remember a TX pairing; reuses an existing slot or appends a new one.
 * When the memory is full the oldest slot is forgotten. */
static uint8_t add_bind_slot(const uint8_t *mac, uint8_t channel)
{
    int8_t i = find_bind_slot(mac);
    if (i >= 0) {
        binds[i].channel = channel;
        return (uint8_t)i;
    }
    if (bind_count < MAX_BIND_SLOTS) {
        i = bind_count++;
    } else {
        memmove(&binds[0], &binds[1],
                sizeof(rx_bind_t) * (MAX_BIND_SLOTS - 1));
        i = MAX_BIND_SLOTS - 1;
    }
    memcpy(binds[i].mac, mac, ESPNOW_ETH_ALEN);
    binds[i].channel = channel;
    return (uint8_t)i;
}

/* ------------------------------------------------------------------ */
/* WiFi (STA mode, no auto-connect so the channel stays under our      */
/* control - ESP-NOW works without being associated to an AP)          */
/* ------------------------------------------------------------------ */
static void wifi_init_sta(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(BIND_CH, WIFI_SECOND_CHAN_NONE));
}

/* ------------------------------------------------------------------ */
/* Reply helpers                                                       */
/* ------------------------------------------------------------------ */
static esp_err_t send_rx_packet(uint8_t type, uint8_t idx, uint16_t crc)
{
    RXPacket_t p;
    p.type = type;
    p.idx = idx;
    p.crc = crc;
    if (type != ACK) {
        /* BIND reply carries its own valid CRC */
        p.crc = rx_packet_crc(&p);
    }
    if (active_idx >= bind_count) {
        return ESP_ERR_INVALID_STATE;
    }
    const rx_bind_t *b = &binds[active_idx];
    return esp_now_send(b->mac, (const uint8_t *)&p, sizeof(p));
}

/* ------------------------------------------------------------------ */
/* Bind handling                                                       */
/* ------------------------------------------------------------------ */
static void handle_bind(const rx_event_t *evt)
{
    const TXPacket_t *p = (const TXPacket_t *)evt->data;

    if (evt->len < (int)sizeof(TXPacket_t) || !tx_packet_valid(p)) {
        ESP_LOGW(TAG, "Ignoring bad BIND frame");
        return;
    }

    uint8_t channel = p->idx;   /* TX puts the working channel in idx */
    if (channel < 1 || channel > 13) {
        ESP_LOGW(TAG, "BIND with invalid channel %d", channel);
        return;
    }

    uint8_t idx = add_bind_slot(evt->mac, channel);
    active_idx = idx;

    /* ensure the TX is registered as a peer so replies can be sent */
    memset(&tx_peer, 0, sizeof(tx_peer));
    memcpy(tx_peer.peer_addr, binds[idx].mac, ESPNOW_ETH_ALEN);
    tx_peer.channel = 0;            /* use current channel */
    tx_peer.ifidx = WIFI_IF_STA;
    tx_peer.encrypt = false;
    esp_now_add_peer(&tx_peer);

    esp_err_t ret = send_rx_packet(BIND, p->idx, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BIND reply send failed: %s", esp_err_to_name(ret));
        return;
    }

    storage_save_binds(binds, bind_count);
    esp_wifi_set_channel(binds[idx].channel, WIFI_SECOND_CHAN_NONE);
    last_rx_us = esp_timer_get_time();
    state = RX_BOUND;
    ESP_LOGI(TAG, "Bound to " MACSTR " channel %d (slot %u/%u)",
             MAC2STR(binds[idx].mac), binds[idx].channel, idx + 1,
             MAX_BIND_SLOTS);
}

/* ------------------------------------------------------------------ */
/* DATA handling                                                       */
/* ------------------------------------------------------------------ */
static void handle_data(const rx_event_t *evt)
{
    const TXPacket_t *p = (const TXPacket_t *)evt->data;

    if (evt->len < (int)sizeof(TXPacket_t)) return;

    /* only accept frames from a remembered TX */
    int8_t slot = find_bind_slot(evt->mac);
    if (slot < 0) return;

    if (!tx_packet_valid(p)) {
        packets_crc_err++;
        return;
    }

    active_idx = (uint8_t)slot;
    rssi = evt->rssi;
    packets_rx++;
    last_rx_us = esp_timer_get_time();

    /* map EdgeTX channel outputs (-1024..1024) to servo pulses and output */
    for (int i = 0; i < MAX_OUTPUT_CHANNELS; i++) {
        servo_us[i] = channel_to_us((int16_t)p->ch[i]);
    }
    pwm_out_set_channels(servo_us, PWM_CHANNEL_COUNT);

    /* throttled log so received channel data is visible (~1 s @ 20 ms/frame) */
    if ((packets_rx % 50) == 0) {
        char ch[6 * 8];             /* up to 6 channel pulse widths */
        int off = 0;
        for (int i = 0; i < PWM_CHANNEL_COUNT; i++) {
            if (off >= (int)sizeof(ch)) break;
            off += snprintf(ch + off, sizeof(ch) - (size_t)off, " %u",
                            servo_us[i]);
        }
        ESP_LOGI(TAG, "rx=%lu rssi=%d ch%s", (unsigned long)packets_rx, rssi,
                 ch);
    }

    /* ACK echoes the DATA packet idx + crc */
    if (send_rx_packet(ACK, p->idx, p->crc) == ESP_OK) {
        acks_sent++;
    }

    if (state == RX_LINK_LOST) {
        state = RX_BOUND;
        ESP_LOGI(TAG, "Link re-established");
    }
}

/* ------------------------------------------------------------------ */
/* Failsafe                                                            */
/* ------------------------------------------------------------------ */
static void apply_failsafe(void)
{
    if (failsafe.mode == FAILSAFE_SET) {
        for (int i = 0; i < PWM_CHANNEL_COUNT; i++) {
            servo_us[i] = failsafe.ch[i];
        }
    }
    /* FAILSAFE_HOLD: keep the last received values */
    pwm_out_set_channels(servo_us, PWM_CHANNEL_COUNT);
}

/* ------------------------------------------------------------------ */
/* Receive callback (WiFi task context - keep it short)                */
/* ------------------------------------------------------------------ */
static void recv_cb(const esp_now_recv_info_t *info, const uint8_t *data,
                    int len)
{
    if (info == NULL || data == NULL || len <= 0) return;

    rx_event_t evt;
    evt.rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;
    memcpy(evt.mac, info->src_addr, ESPNOW_ETH_ALEN);
    evt.len = (len > (int)sizeof(evt.data)) ? (int)sizeof(evt.data) : (uint16_t)len;
    memcpy(evt.data, data, evt.len);

    /* non-blocking: drop the frame if the queue is full */
    xQueueSend(evt_q, &evt, 0);
}

/* ------------------------------------------------------------------ */
/* Worker task                                                        */
/* ------------------------------------------------------------------ */
static void rx_task(void *arg)
{
    rx_event_t evt;
    uint8_t scan = 0;

    for (;;) {
        if (xQueueReceive(evt_q, &evt, pdMS_TO_TICKS(FS_CHECK_MS)) == pdTRUE) {
            if (evt.len >= (int)sizeof(TXPacket_t)) {
                const TXPacket_t *p = (const TXPacket_t *)evt.data;
                if (p->type == BIND) {
                    handle_bind(&evt);
                } else if (p->type == DATA) {
                    handle_data(&evt);
                }
            }
        }

        if (state != RX_BINDING &&
            (active_idx >= bind_count || state == RX_LINK_LOST)) {
            /* no active TX: sweep the remembered channels until data arrives */
            if (bind_count > 0) {
                scan = (scan + 1) % bind_count;
                esp_wifi_set_channel(binds[scan].channel,
                                     WIFI_SECOND_CHAN_NONE);
                last_rx_us = esp_timer_get_time();
            }
            continue;
        }

        /* link-loss detection + failsafe (while locked to a TX) */
        if (state != RX_BINDING) {
            int64_t now = esp_timer_get_time();
            if (now - last_rx_us > (int64_t)LINK_LOSS_MS * 1000) {
                state = RX_LINK_LOST;
                ESP_LOGW(TAG, "Link lost - applying failsafe");
                apply_failsafe();
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* Public API                                                          */
/* ------------------------------------------------------------------ */
esp_err_t espnow_rx_init(void)
{
    evt_q = xQueueCreate(RX_EVT_QUEUE_LEN, sizeof(rx_event_t));
    if (evt_q == NULL) {
        ESP_LOGE(TAG, "Failed to create event queue");
        return ESP_ERR_NO_MEM;
    }

    wifi_init_sta();

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(recv_cb));

    /* broadcast peer so the bind broadcast can be received */
    esp_now_peer_info_t bcast = {0};
    memset(bcast.peer_addr, 0xFF, ESPNOW_ETH_ALEN);
    bcast.channel = BIND_CH;
    bcast.ifidx = WIFI_IF_STA;
    bcast.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&bcast));

    /* restore the remembered TX pairings, if any */
    uint8_t count = 0;
    if (storage_load_binds(binds, &count) == ESP_OK && count > 0) {
        bind_count = count;
        active_idx = 0xFF;      /* no active TX yet - sweep channels */
        for (uint8_t i = 0; i < bind_count; i++) {
            memset(&tx_peer, 0, sizeof(tx_peer));
            memcpy(tx_peer.peer_addr, binds[i].mac, ESPNOW_ETH_ALEN);
            tx_peer.channel = 0;
            tx_peer.ifidx = WIFI_IF_STA;
            tx_peer.encrypt = false;
            esp_now_add_peer(&tx_peer);
        }
        esp_wifi_set_channel(binds[0].channel, WIFI_SECOND_CHAN_NONE);
        state = RX_BOUND;
        ESP_LOGI(TAG, "Restored %u bind(s)", bind_count);
        for (uint8_t i = 0; i < bind_count; i++) {
            ESP_LOGI(TAG, "  [%u] " MACSTR " channel %d", i + 1,
                     MAC2STR(binds[i].mac), binds[i].channel);
        }
    } else {
        bind_count = 0;
        active_idx = 0xFF;
        esp_wifi_set_channel(BIND_CH, WIFI_SECOND_CHAN_NONE);
        state = RX_BINDING;
        ESP_LOGI(TAG, "No bind stored - waiting for TX bind on channel %d",
                 BIND_CH);
    }

    /* failsafe: default HOLD unless a saved SET config exists */
    memset(&failsafe, 0, sizeof(failsafe));
    failsafe.mode = FAILSAFE_HOLD;
    if (storage_load_failsafe(&failsafe) != ESP_OK) {
        storage_save_failsafe(&failsafe);
    }

    if (xTaskCreatePinnedToCore(rx_task, "espnow_rx", RX_TASK_STACK, NULL,
                                RX_TASK_PRIO, NULL, RX_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create rx_task");
        return ESP_FAIL;
    }

    return ESP_OK;
}

void espnow_rx_start_bind(void)
{
    esp_wifi_set_channel(BIND_CH, WIFI_SECOND_CHAN_NONE);
    state = RX_BINDING;
    ESP_LOGI(TAG, "Re-bind: waiting for TX on channel %d ...", BIND_CH);
}

void espnow_rx_reset_bind(void)
{
    for (uint8_t i = 0; i < bind_count; i++) {
        esp_now_del_peer(binds[i].mac);
    }
    bind_count = 0;
    active_idx = 0xFF;
    memset(binds, 0, sizeof(binds));
    storage_erase_binds();
    esp_wifi_set_channel(BIND_CH, WIFI_SECOND_CHAN_NONE);
    state = RX_BINDING;
    ESP_LOGW(TAG, "Bind memory erased - waiting for TX bind on channel %d",
             BIND_CH);
}

rx_state_t espnow_rx_state(void) { return state; }

const char *espnow_rx_state_str(rx_state_t s)
{
    switch (s) {
        case RX_IDLE: return "IDLE";
        case RX_BINDING: return "BINDING";
        case RX_BOUND: return "BOUND";
        case RX_LINK_LOST: return "LINK_LOST";
        default: return "?";
    }
}

bool espnow_rx_link_ok(void) { return state == RX_BOUND; }

uint8_t espnow_rx_get_bind_count(void) { return bind_count; }

const rx_bind_t *espnow_rx_get_binds(void) { return binds; }

const uint16_t *espnow_rx_get_channels(void) { return servo_us; }

int8_t espnow_rx_get_rssi(void) { return rssi; }

uint32_t espnow_rx_get_packets(void) { return packets_rx; }

uint32_t espnow_rx_get_crc_errors(void) { return packets_crc_err; }

uint32_t espnow_rx_get_acks(void) { return acks_sent; }
