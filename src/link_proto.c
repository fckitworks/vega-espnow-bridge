#include "link_proto.h"

#include <string.h>

#include "vega_frame.h"

static uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

static void wr_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

size_t link_packet_size(const link_entry_t *entries, size_t count)
{
    size_t total = LINK_HEADER_LEN + LINK_CRC_LEN;
    for (size_t i = 0; i < count; ++i) {
        size_t vlen = entries[i].len;
        if (vlen > LINK_MAX_VALUE_LEN) {
            vlen = LINK_MAX_VALUE_LEN;
        }
        total += 4 + vlen;
    }
    return total;
}

size_t link_packet_encode(uint8_t *out, size_t cap, uint8_t type, uint32_t seq,
                          uint32_t uptime_ms, uint8_t flags,
                          const link_entry_t *entries, size_t count)
{
    if (!out || cap < LINK_HEADER_LEN + LINK_CRC_LEN) {
        return 0;
    }
    if (count > LINK_MAX_ENTRIES) {
        count = LINK_MAX_ENTRIES;
    }
    if (count > 0 && !entries) {
        return 0;
    }

    size_t limit = cap < LINK_MAX_PACKET ? cap : LINK_MAX_PACKET;
    size_t at = LINK_HEADER_LEN;
    uint8_t n = 0;
    for (size_t i = 0; i < count; ++i) {
        size_t vlen = entries[i].len;
        if (vlen > LINK_MAX_VALUE_LEN) {
            vlen = LINK_MAX_VALUE_LEN;
        }
        if (at + 4 + vlen + LINK_CRC_LEN > limit) {
            break;
        }
        wr_u16(out + at, entries[i].sensor_id);
        out[at + 2] = entries[i].status;
        out[at + 3] = (uint8_t)vlen;
        if (vlen > 0) {
            memcpy(out + at + 4, entries[i].value, vlen);
        }
        at += 4 + vlen;
        n++;
    }
    if (n == 0 && count > 0) {
        return 0; /* not even one entry fits */
    }

    out[0] = LINK_MAGIC0;
    out[1] = LINK_MAGIC1;
    out[2] = LINK_VERSION;
    out[3] = type;
    wr_u32(out + 4, seq);
    wr_u32(out + 8, uptime_ms);
    out[12] = n;
    out[13] = flags;
    out[14] = 0;
    out[15] = 0;
    wr_u32(out + at, vega_crc32(out, at));
    return at + LINK_CRC_LEN;
}

bool link_packet_decode(const uint8_t *buf, size_t len, link_packet_t *out)
{
    if (!buf || !out || len < LINK_HEADER_LEN + LINK_CRC_LEN || len > LINK_MAX_PACKET) {
        return false;
    }
    if (buf[0] != LINK_MAGIC0 || buf[1] != LINK_MAGIC1 || buf[2] != LINK_VERSION) {
        return false;
    }
    size_t body = len - LINK_CRC_LEN;
    if (rd_u32(buf + body) != vega_crc32(buf, body)) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->type = buf[3];
    out->seq = rd_u32(buf + 4);
    out->uptime_ms = rd_u32(buf + 8);
    out->flags = buf[13];
    uint8_t count = buf[12];
    if (count > LINK_MAX_ENTRIES) {
        return false;
    }
    size_t at = LINK_HEADER_LEN;
    for (uint8_t i = 0; i < count; ++i) {
        if (at + 4 > body) {
            return false;
        }
        uint16_t sid = rd_u16(buf + at);
        uint8_t status = buf[at + 2];
        uint8_t vlen = buf[at + 3];
        if (vlen > LINK_MAX_VALUE_LEN || at + 4 + vlen > body) {
            return false;
        }
        out->entries[i].sensor_id = sid;
        out->entries[i].status = status;
        out->entries[i].len = vlen;
        if (vlen > 0) {
            memcpy(out->entries[i].value, buf + at + 4, vlen);
        }
        at += 4 + vlen;
    }
    if (at != body) {
        return false;
    }
    out->count = count;
    return true;
}
