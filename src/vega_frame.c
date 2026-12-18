#include "vega_frame.h"

#include <string.h>

uint32_t vega_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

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

size_t vega_auth_payload(const char *pin, uint8_t out[VEGA_AUTH_PAYLOAD_LONG])
{
    if (!pin || !out) {
        return 0;
    }
    size_t n = strlen(pin);
    if (n < 1 || n > 16) {
        return 0;
    }
    for (size_t i = 0; i < n; ++i) {
        uint8_t c = (uint8_t)pin[i];
        if (c < 0x20 || c > 0x7E) {
            return 0;
        }
    }
    size_t pad = (n <= 4) ? VEGA_AUTH_PAYLOAD_SHORT : VEGA_AUTH_PAYLOAD_LONG;
    memset(out, 0, VEGA_AUTH_PAYLOAD_LONG);
    memcpy(out, pin, n);
    return pad;
}

size_t vega_frame_encode(uint8_t cmd, const uint8_t *payload, size_t payload_len,
                         uint8_t *out, size_t out_cap)
{
    if (!out || payload_len > VEGA_MAX_PAYLOAD) {
        return 0;
    }
    size_t total = 3 + payload_len + 4;
    if (out_cap < total) {
        return 0;
    }
    wr_u16(out, (uint16_t)payload_len);
    out[2] = cmd;
    if (payload_len && payload) {
        memcpy(out + 3, payload, payload_len);
    }
    uint32_t crc = vega_crc32(out, 3 + payload_len);
    wr_u32(out + 3 + payload_len, crc);
    return total;
}

/* Only these commands are expected from the tracker (answers + events). */
static bool vega_cmd_known(uint8_t cmd)
{
    switch (cmd) {
    case VEGA_CMD_COMMAND_ANS:
    case VEGA_CMD_AUTH_ANS:
    case VEGA_CMD_GET_FILE_ANS:
    case VEGA_CMD_GET_DEV_INF_ANS:
    case VEGA_CMD_RECORDS_ANS:
        return true;
    default:
        return false;
    }
}

void vega_parser_init(vega_parser_t *p)
{
    if (p) {
        memset(p, 0, sizeof(*p));
    }
}

void vega_parser_feed(vega_parser_t *p, const uint8_t *data, size_t len,
                      vega_frame_cb_t cb, void *ctx)
{
    if (!p || !data || len == 0) {
        return;
    }

    size_t pos = 0;
    while (pos < len) {
        size_t space = sizeof(p->buf) - p->len;
        size_t chunk = len - pos;
        if (chunk > space) {
            chunk = space;
        }
        if (chunk == 0) {
            /* A valid frame never fills the buffer without completing; drop a byte. */
            memmove(p->buf, p->buf + 1, --p->len);
            p->dropped_bytes++;
            continue;
        }
        memcpy(p->buf + p->len, data + pos, chunk);
        p->len += chunk;
        pos += chunk;

        for (;;) {
            if (p->len < 3) {
                break;
            }
            uint16_t plen = rd_u16(p->buf);
            if (plen > VEGA_MAX_PAYLOAD || !vega_cmd_known(p->buf[2])) {
                memmove(p->buf, p->buf + 1, --p->len);
                p->dropped_bytes++;
                continue;
            }
            size_t total = 3 + (size_t)plen + 4;
            if (p->len < total) {
                break;
            }
            uint32_t got = rd_u32(p->buf + 3 + plen);
            uint32_t want = vega_crc32(p->buf, 3 + plen);
            if (got != want) {
                p->crc_errors++;
                p->dropped_bytes++;
                memmove(p->buf, p->buf + 1, --p->len);
                continue;
            }
            uint8_t cmd = p->buf[2];
            /* Payload pointer is valid only during the callback. */
            if (cb) {
                cb(ctx, cmd, p->buf + 3, plen);
            }
            p->frames_ok++;
            size_t left = p->len - total;
            if (left) {
                memmove(p->buf, p->buf + total, left);
            }
            p->len = left;
        }
    }
}
