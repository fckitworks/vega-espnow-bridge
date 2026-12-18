/*
 * Read-only Vega MT X CAN LTE v5 protocol client (AUTH + setting/sensor reads).
 * No write (0x02) or CAN-script (0x43) commands exist in this module.
 * Pure C with a transport callback interface (host-testable).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "vega_frame.h"

#ifdef __cplusplus
extern "C" {
#endif

#define VEGA_DECODER_SLOT_COUNT 128
#define VEGA_DECODER_RECORD_LEN 84

typedef struct {
    /* Write one complete frame. Return 0 on success, negative on error. */
    int (*write)(void *ctx, const uint8_t *data, size_t len, uint32_t timeout_ms);
    /* Read up to cap bytes, waiting up to timeout_ms. Return >0 bytes, 0 timeout, <0 error. */
    int (*read)(void *ctx, uint8_t *buf, size_t cap, uint32_t timeout_ms);
    void (*delay_ms)(void *ctx, uint32_t ms);
    uint32_t (*now_ms)(void *ctx);
} vega_io_t;

typedef struct {
    vega_io_t io;
    void *io_ctx;
    vega_parser_t parser;
    uint32_t next_req;
    bool authed;
    uint32_t auth_events;
    uint8_t last_auth_status;
} vega_client_t;

typedef enum {
    VEGA_RES_OK = 0,
    VEGA_RES_REFUSED,   /* tracker answered status != 1 (missing/busy) */
    VEGA_RES_TIMEOUT,   /* no matching answer before deadline */
    VEGA_RES_BAD,       /* malformed answer / buffer too small */
    VEGA_RES_IO,        /* transport write error or disconnect */
    VEGA_RES_AUTH,      /* not authorised */
} vega_result_t;

typedef struct {
    uint8_t slot;
    uint8_t bus;
    bool enabled;
    uint8_t type;
    uint16_t sensor_id;
    char name[72];      /* UTF-8, converted from CP1251 */
    uint32_t can_id;
    uint8_t len_bytes;
    float factor;
    float offset;
} vega_decoder_t;

void vega_client_init(vega_client_t *c, vega_io_t io, void *io_ctx);

/*
 * Send AUTH and wait for AUTH_ANS.
 * On success returns true and sets *authed=true.
 * On explicit reject returns false with *rejected=true (do NOT retry quickly:
 * tracker enters a cooldown after wrong PINs).
 * On timeout returns false with *timed_out=true.
 */
bool vega_auth(vega_client_t *c, const char *pin, uint32_t timeout_ms,
               bool *authed, bool *rejected, bool *timed_out);

/*
 * Single-attempt CMD_COMMAND read setting/sensor (subcmd 0x03).
 * On VEGA_RES_OK, copies value bytes to value[0..*value_len).
 * Retries, DTR wake and backoff are the caller's responsibility.
 */
vega_result_t vega_read_setting(vega_client_t *c, uint16_t setting_id, uint16_t sub_id,
                                uint8_t *value, size_t value_cap, size_t *value_len,
                                uint32_t timeout_ms);

/*
 * Parse one 84-byte 5500/<slot> CAN decoder record.
 * Returns true if the decoder is active (enabled, sensor_id != 0, can_id != 0).
 * Always fills out (name converted to UTF-8) when len == 84.
 */
bool vega_decode_5500(uint8_t slot, const uint8_t *record, size_t len, vega_decoder_t *out);

#ifdef __cplusplus
}
#endif
