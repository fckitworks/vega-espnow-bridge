/*
 * Thin ESP-NOW link wrapper (ESP32/ESP32-S3, Arduino framework or ESP-IDF).
 * Fixed channel, no router/AP, no Wi-Fi connection, no Bluetooth.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*espnow_link_rx_cb_t)(const uint8_t src_mac[6], const uint8_t *data, int len);

/* Init NVS/Wi-Fi (STA, not connected), set channel, start ESP-NOW. */
esp_err_t espnow_link_init(uint8_t channel, espnow_link_rx_cb_t rx_cb);

void espnow_link_get_mac(uint8_t mac[6]);

/* Add unicast peer on the configured fixed channel (unencrypted). */
esp_err_t espnow_link_add_peer(const uint8_t mac[6]);

/*
 * Send one packet and wait for the TX callback.
 * *delivered = true when the link layer reported success (for unicast this
 * means an 802.11 ACK from the peer; for broadcast it only means "sent").
 * Returns 0 if the packet was handed to the driver and callback fired.
 */
int espnow_link_send(const uint8_t *peer_mac, const uint8_t *data, size_t len,
                     uint32_t timeout_ms, bool *delivered);

#ifdef __cplusplus
}
#endif
