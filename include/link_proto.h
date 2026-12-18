/*
 * Vega ESP-NOW / UART link packet format. Pure C, host-testable.
 *
 * Packet (little-endian):
 *   0..1   magic 'V' 'G'
 *   2      version (1)
 *   3      type: 1 = telemetry batch, 2 = receiver HELLO
 *   4..7   seq
 *   8..11  uptime_ms
 *   12     entry count
 *   13     flags
 *   14..15 reserved (0)
 *   16..   entries: sensor_id u16 | status u8 | len u8 | value[len]
 *   last 4 CRC32 over all preceding bytes
 *
 * Max packet is ESP_NOW_MAX_DATA_LEN (250) compatible: LINK_MAX_PACKET = 240.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_MAGIC0             0x56 /* 'V' */
#define LINK_MAGIC1             0x47 /* 'G' */
#define LINK_VERSION            1
#define LINK_TYPE_TELEMETRY     1
#define LINK_TYPE_HELLO         2
#define LINK_TYPE_HEARTBEAT     3  /* flags bit0: tracker session active */

#define LINK_HEADER_LEN         16
#define LINK_CRC_LEN            4
#define LINK_MAX_PACKET         240
#define LINK_MAX_VALUE_LEN      32
#define LINK_MAX_ENTRIES        32

#define LINK_ENTRY_OK           0
#define LINK_ENTRY_UNAVAILABLE  1

typedef struct {
    uint16_t sensor_id;
    uint8_t status;
    uint8_t len;
    uint8_t value[LINK_MAX_VALUE_LEN];
} link_entry_t;

typedef struct {
    uint8_t type;
    uint32_t seq;
    uint32_t uptime_ms;
    uint8_t flags;
    uint8_t count;
    link_entry_t entries[LINK_MAX_ENTRIES];
} link_packet_t;

/* Encoded size of a packet with `count` entries of given value lengths. */
size_t link_packet_size(const link_entry_t *entries, size_t count);

/*
 * Encode up to count entries, stopping before LINK_MAX_PACKET is exceeded
 * (or count == LINK_MAX_ENTRIES). out->entry count is returned inside the
 * header. Returns total packet length, or 0 on error.
 */
size_t link_packet_encode(uint8_t *out, size_t cap, uint8_t type, uint32_t seq,
                          uint32_t uptime_ms, uint8_t flags,
                          const link_entry_t *entries, size_t count);

/* Decode and validate a packet. Returns false on bad magic/version/CRC/length. */
bool link_packet_decode(const uint8_t *buf, size_t len, link_packet_t *out);

#ifdef __cplusplus
}
#endif
