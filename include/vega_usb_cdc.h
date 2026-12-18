/*
 * Minimal CDC-ACM USB host driver for the Vega MT X CAN LTE v5 tracker.
 * Uses the ESP-IDF USB Host Library directly (no external components),
 * filters by VID/PID, supports DTR/RTS, line coding and bulk IN/OUT.
 *
 * ESP32-S3 only: USB-OTG host uses GPIO19/20, so the console must be UART0.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Install USB host stack and start background tasks. */
esp_err_t vega_usb_cdc_start(void);

bool vega_usb_cdc_is_connected(void);

/* Wait for a new USB device event. Returns true and writes address on event. */
bool vega_usb_cdc_wait_device(uint32_t timeout_ms, uint8_t *dev_addr);

/*
 * Open enumerated device. Returns ESP_OK only for the configured Vega VID/PID
 * and a CDC-ACM interface pair; otherwise closes it and returns an error.
 */
esp_err_t vega_usb_cdc_open(uint8_t dev_addr);

/* Stop RX task (if any), release interfaces and close device handle. */
void vega_usb_cdc_close(void);

/* CDC class requests. */
esp_err_t vega_usb_cdc_set_line_coding(uint32_t baud);
esp_err_t vega_usb_cdc_set_dtr_rts(bool dtr, bool rts);

/* Synchronous bulk OUT. Returns 0 on success, -1 on error/timeout. */
int vega_usb_cdc_write(const uint8_t *data, size_t len, uint32_t timeout_ms);

/* Read received bytes from internal stream buffer. Returns bytes read (0 on timeout). */
size_t vega_usb_cdc_read(uint8_t *buf, size_t cap, uint32_t timeout_ms);

void vega_usb_cdc_flush_rx(void);

#ifdef __cplusplus
}
#endif
