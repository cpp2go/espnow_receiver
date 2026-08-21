#include "storage.h"

#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"

#define STORAGE_NS "espnow_rx"
#define KEY_BIND "bind"
#define KEY_FS "failsafe"

static const char *TAG = "storage";

esp_err_t storage_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    return ret;
}

esp_err_t storage_load_bind(rx_bind_t *bind)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(STORAGE_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    size_t len = sizeof(rx_bind_t);
    err = nvs_get_blob(h, KEY_BIND, bind, &len);
    nvs_close(h);
    return err;
}

esp_err_t storage_save_bind(const rx_bind_t *bind)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(STORAGE_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(h, KEY_BIND, bind, sizeof(rx_bind_t));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t storage_erase_bind(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(STORAGE_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, KEY_BIND);
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t storage_load_failsafe(rx_failsafe_t *fs)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(STORAGE_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    size_t len = sizeof(rx_failsafe_t);
    err = nvs_get_blob(h, KEY_FS, fs, &len);
    nvs_close(h);
    return err;
}

esp_err_t storage_save_failsafe(const rx_failsafe_t *fs)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(STORAGE_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(h, KEY_FS, fs, sizeof(rx_failsafe_t));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}
