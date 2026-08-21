#include "storage.h"

#include <string.h>

#include "nvs.h"
#include "nvs_flash.h"

#define STORAGE_NS "espnow_rx"
#define KEY_BINDS "binds"
#define KEY_FS "failsafe"

/* On-disk layout: count followed by the bind slots (packed blob) */
typedef struct {
    uint8_t count;                       /* number of valid slots */
    rx_bind_t binds[MAX_BIND_SLOTS];
} __attribute__((packed)) binds_blob_t;

esp_err_t storage_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    return ret;
}

esp_err_t storage_load_binds(rx_bind_t *binds, uint8_t *count)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(STORAGE_NS, NVS_READONLY, &h);
    if (err != ESP_OK) return err;
    binds_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    size_t len = sizeof(blob);
    err = nvs_get_blob(h, KEY_BINDS, &blob, &len);
    nvs_close(h);
    if (err != ESP_OK) return err;
    if (blob.count > MAX_BIND_SLOTS) blob.count = MAX_BIND_SLOTS;
    memcpy(binds, blob.binds, sizeof(rx_bind_t) * blob.count);
    *count = blob.count;
    return ESP_OK;
}

esp_err_t storage_save_binds(const rx_bind_t *binds, uint8_t count)
{
    if (count > MAX_BIND_SLOTS) count = MAX_BIND_SLOTS;
    binds_blob_t blob;
    memset(&blob, 0, sizeof(blob));
    blob.count = count;
    memcpy(blob.binds, binds, sizeof(rx_bind_t) * count);

    nvs_handle_t h;
    esp_err_t err = nvs_open(STORAGE_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(h, KEY_BINDS, &blob, sizeof(blob));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    return err;
}

esp_err_t storage_erase_binds(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(STORAGE_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_erase_key(h, KEY_BINDS);
    if (err == ESP_ERR_NVS_NOT_FOUND) err = ESP_OK;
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
