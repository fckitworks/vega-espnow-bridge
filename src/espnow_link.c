#include "espnow_link.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_log_runtime.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs_flash.h"

static const char *TAG = "espnow";

static espnow_link_rx_cb_t s_rx_cb;
static SemaphoreHandle_t s_tx_done;
static volatile bool s_tx_success;
static uint8_t s_channel;
static bool s_inited;

static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    if (s_rx_cb && info && info->src_addr && data && len > 0) {
        s_rx_cb(info->src_addr, data, len);
    }
}

static void on_send(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    s_tx_success = (status == ESP_NOW_SEND_SUCCESS);
    if (s_tx_done) {
        xSemaphoreGive(s_tx_done);
    }
}

esp_err_t espnow_link_init(uint8_t channel, espnow_link_rx_cb_t rx_cb)
{
    if (s_inited) {
        return ESP_OK;
    }
    s_channel = channel;
    s_rx_cb = rx_cb;

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }
    err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&wcfg);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_wifi_start();
    if (err != ESP_OK) {
        return err;
    }
    esp_wifi_set_ps(WIFI_PS_NONE);
    err = esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set channel %u failed: %s", channel, esp_err_to_name(err));
        return err;
    }

    s_tx_done = xSemaphoreCreateBinary();
    if (!s_tx_done) {
        return ESP_ERR_NO_MEM;
    }
    err = esp_now_init();
    if (err != ESP_OK) {
        return err;
    }
    err = esp_now_register_recv_cb(on_recv);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_now_register_send_cb(on_send);
    if (err != ESP_OK) {
        return err;
    }
    s_inited = true;
    ESP_LOGI(TAG, "ESP-NOW ready, channel %u, no AP/BT", channel);
    return ESP_OK;
}

void espnow_link_get_mac(uint8_t mac[6])
{
    if (!mac) {
        return;
    }
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
}

esp_err_t espnow_link_add_peer(const uint8_t mac[6])
{
    if (!s_inited || !mac) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_now_peer_info_t peer;
    memset(&peer, 0, sizeof(peer));
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = s_channel;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    esp_err_t err = esp_now_add_peer(&peer);
    if (err == ESP_ERR_ESPNOW_EXIST) {
        return ESP_OK;
    }
    return err;
}

int espnow_link_send(const uint8_t *peer_mac, const uint8_t *data, size_t len,
                     uint32_t timeout_ms, bool *delivered)
{
    if (delivered) {
        *delivered = false;
    }
    if (!s_inited || !data || !peer_mac || len == 0 || len > 250) {
        return -1;
    }
    xSemaphoreTake(s_tx_done, 0);
    esp_err_t err = esp_now_send(peer_mac, data, len);
    if (err != ESP_OK) {
        return -1;
    }
    if (xSemaphoreTake(s_tx_done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return -1;
    }
    if (delivered) {
        *delivered = s_tx_success;
    }
    return 0;
}
