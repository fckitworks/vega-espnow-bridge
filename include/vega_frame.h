/*
 * Vega binary protocol: frame builder, CRC32, stream parser.
 * Pure C, no ESP-IDF dependencies (host-testable).
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define VEGA_CMD_COMMAND        0x01
#define VEGA_CMD_COMMAND_ANS    0x02
#define VEGA_CMD_AUTH           0x05
#define VEGA_CMD_AUTH_ANS       0x06
#define VEGA_CMD_GET_FILE       0x08
#define VEGA_CMD_GET_FILE_ANS   0x09
#define VEGA_CMD_GET_DEV_INF    0x0A
#define VEGA_CMD_GET_DEV_INF_ANS 0x0B
#define VEGA_CMD_RECORDS        0x11
#define VEGA_CMD_RECORDS_ANS    0x12

#define VEGA_MAX_PAYLOAD        2048
#define VEGA_FRAME_OVERHEAD     7   /* u16 len + u8 cmd + u32 crc */
#define VEGA_RX_BUF_SIZE        (VEGA_MAX_PAYLOAD + VEGA_FRAME_OVERHEAD)
#define VEGA_AUTH_PAYLOAD_SHORT 5
#define VEGA_AUTH_PAYLOAD_LONG  17

/* Standard IEEE 802.3 CRC32 (zlib.crc32). */
uint32_t vega_crc32(const uint8_t *data, size_t len);

/*
 * Build AUTH payload: PIN ASCII + zero padding up to 5 bytes when len <= 4,
 * up to 17 bytes when len > 4. Returns payload length (5 or 17), or 0 if the
 * PIN is invalid (must be 1..16 printable ASCII characters).
 */
size_t vega_auth_payload(const char *pin, uint8_t out[VEGA_AUTH_PAYLOAD_LONG]);

/* Returns encoded frame length, or 0 if payload is too long / buffer too small. */
size_t vega_frame_encode(uint8_t cmd, const uint8_t *payload, size_t payload_len,
                         uint8_t *out, size_t out_cap);

typedef void (*vega_frame_cb_t)(void *ctx, uint8_t cmd,
                                const uint8_t *payload, size_t payload_len);

/* Incremental stream parser with CRC check and resynchronisation. */
typedef struct {
    uint8_t buf[VEGA_RX_BUF_SIZE];
    size_t len;
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t dropped_bytes;
} vega_parser_t;

void vega_parser_init(vega_parser_t *p);
void vega_parser_feed(vega_parser_t *p, const uint8_t *data, size_t len,
                      vega_frame_cb_t cb, void *ctx);

#ifdef __cplusplus
}
#endif
