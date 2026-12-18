#include "vega_protocol.h"

#include <string.h>

#include "cp1251.h"

static uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)((v >> 8) & 0xFF);
    p[2] = (uint8_t)((v >> 16) & 0xFF);
    p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static void wr_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

typedef struct {
    vega_client_t *client;
    uint32_t want_req;      /* 0 = not waiting for a command answer */
    uint32_t auth_seq_base;
    bool got_cmd;
    uint8_t status;
    uint8_t data[256];
    size_t data_len;
    bool got_auth;
    uint8_t auth_status;
} wait_ctx_t;

static void on_frame(void *ctx, uint8_t cmd, const uint8_t *payload, size_t plen)
{
    vega_client_t *c = (vega_client_t *)ctx;
    if (!c) {
        return;
    }
    if (cmd == VEGA_CMD_AUTH_ANS) {
        if (plen >= 1) {
            c->auth_events++;
            c->last_auth_status = payload[0];
            if (payload[0] == 0) {
                c->authed = false;
            }
        }
        return;
    }
    /* Nothing else is cached here: callers poll the wait context below. */
}

/*
 * Parser callback needs both the client and the current wait context. The
 * parser API has one ctx pointer, so we keep the active wait context in the
 * client-independent wrapper below.
 */
typedef struct {
    vega_client_t *client;
    wait_ctx_t *wait;
} frame_sink_t;

static void on_frame_sink(void *ctx, uint8_t cmd, const uint8_t *payload, size_t plen)
{
    frame_sink_t *sink = (frame_sink_t *)ctx;
    vega_client_t *c = sink->client;
    wait_ctx_t *w = sink->wait;

    on_frame(c, cmd, payload, plen);

    if (cmd == VEGA_CMD_AUTH_ANS && w && plen >= 1 &&
        c->auth_events > w->auth_seq_base && !w->got_auth) {
        w->got_auth = true;
        w->auth_status = payload[0];
        return;
    }
    if (cmd == VEGA_CMD_COMMAND_ANS && w && w->want_req != 0 &&
        plen >= 6 && rd_u32(payload) == w->want_req) {
        size_t sz = payload[5];
        size_t avail = plen - 6;
        if (sz > avail) {
            sz = avail; /* truncated answer: caller's body-length check will reject it */
        }
        if (sz > sizeof(w->data)) {
            sz = sizeof(w->data);
        }
        memcpy(w->data, payload + 6, sz);
        w->data_len = sz;
        w->status = payload[4];
        w->got_cmd = true;
    }
}

void vega_client_init(vega_client_t *c, vega_io_t io, void *io_ctx)
{
    if (!c) {
        return;
    }
    memset(c, 0, sizeof(*c));
    c->io = io;
    c->io_ctx = io_ctx;
    c->next_req = 1;
    vega_parser_init(&c->parser);
}

bool vega_auth(vega_client_t *c, const char *pin, uint32_t timeout_ms,
               bool *authed, bool *rejected, bool *timed_out)
{
    if (authed) *authed = false;
    if (rejected) *rejected = false;
    if (timed_out) *timed_out = false;
    if (!c || !c->io.write || !c->io.read || !c->io.now_ms) {
        return false;
    }
    if (pin && pin[0] == '\0') {
        return false;
    }

    uint8_t payload[VEGA_AUTH_PAYLOAD_LONG];
    size_t plen = vega_auth_payload(pin, payload);
    if (plen == 0) {
        return false;
    }
    uint8_t frame[VEGA_FRAME_OVERHEAD + VEGA_AUTH_PAYLOAD_LONG];
    size_t flen = vega_frame_encode(VEGA_CMD_AUTH, payload, plen, frame, sizeof(frame));
    memset(payload, 0, sizeof(payload));
    if (flen == 0) {
        return false;
    }

    wait_ctx_t w;
    memset(&w, 0, sizeof(w));
    w.client = c;
    w.auth_seq_base = c->auth_events;
    frame_sink_t sink = { .client = c, .wait = &w };

    if (c->io.write(c->io_ctx, frame, flen, timeout_ms) != 0) {
        return false;
    }

    uint32_t start = c->io.now_ms(c->io_ctx);
    uint8_t rx[512];
    while (!w.got_auth) {
        uint32_t elapsed = c->io.now_ms(c->io_ctx) - start;
        if (elapsed >= timeout_ms) {
            break;
        }
        uint32_t slice = timeout_ms - elapsed;
        if (slice > 25) {
            slice = 25;
        }
        int n = c->io.read(c->io_ctx, rx, sizeof(rx), slice);
        if (n < 0) {
            return false;
        }
        if (n > 0) {
            vega_parser_feed(&c->parser, rx, (size_t)n, on_frame_sink, &sink);
        }
    }

    if (!w.got_auth) {
        if (timed_out) *timed_out = true;
        return false;
    }
    if (w.auth_status == 1) {
        c->authed = true;
        if (authed) *authed = true;
        return true;
    }
    c->authed = false;
    if (rejected) *rejected = true;
    return false;
}

vega_result_t vega_read_setting(vega_client_t *c, uint16_t setting_id, uint16_t sub_id,
                                uint8_t *value, size_t value_cap, size_t *value_len,
                                uint32_t timeout_ms)
{
    if (value_len) {
        *value_len = 0;
    }
    if (!c || !c->io.write || !c->io.read || !c->io.now_ms || !value_len) {
        return VEGA_RES_BAD;
    }
    if (!c->authed) {
        return VEGA_RES_AUTH;
    }

    uint32_t req = c->next_req++;
    if (req == 0) {
        req = c->next_req++;
    }
    uint8_t payload[10];
    wr_u32(payload, req);
    payload[4] = 0x03; /* read setting/sensor */
    payload[5] = 0x04;
    wr_u16(payload + 6, setting_id);
    wr_u16(payload + 8, sub_id);

    uint8_t frame[VEGA_FRAME_OVERHEAD + sizeof(payload)];
    size_t flen = vega_frame_encode(VEGA_CMD_COMMAND, payload, sizeof(payload), frame, sizeof(frame));
    if (flen == 0) {
        return VEGA_RES_BAD;
    }

    wait_ctx_t w;
    memset(&w, 0, sizeof(w));
    w.client = c;
    w.want_req = req;
    frame_sink_t sink = { .client = c, .wait = &w };

    if (c->io.write(c->io_ctx, frame, flen, timeout_ms) != 0) {
        return VEGA_RES_IO;
    }

    uint32_t start = c->io.now_ms(c->io_ctx);
    uint8_t rx[512];
    while (!w.got_cmd) {
        uint32_t elapsed = c->io.now_ms(c->io_ctx) - start;
        if (elapsed >= timeout_ms) {
            break;
        }
        uint32_t slice = timeout_ms - elapsed;
        if (slice > 25) {
            slice = 25;
        }
        int n = c->io.read(c->io_ctx, rx, sizeof(rx), slice);
        if (n < 0) {
            return VEGA_RES_IO;
        }
        if (n > 0) {
            vega_parser_feed(&c->parser, rx, (size_t)n, on_frame_sink, &sink);
        }
    }

    if (!w.got_cmd) {
        return VEGA_RES_TIMEOUT;
    }
    if (w.status != 1) {
        return VEGA_RES_REFUSED;
    }
    /* body = sensor/setting id (u16) | value length (u8) | value bytes */
    if (w.data_len < 3) {
        return VEGA_RES_BAD;
    }
    uint16_t rid = rd_u16(w.data);
    if (rid != setting_id) {
        return VEGA_RES_BAD;
    }
    size_t vlen = w.data[2];
    if (vlen != w.data_len - 3) {
        return VEGA_RES_BAD;
    }
    if (vlen > value_cap || (vlen > 0 && !value)) {
        return VEGA_RES_BAD;
    }
    memcpy(value, w.data + 3, vlen);
    *value_len = vlen;
    return VEGA_RES_OK;
}

bool vega_decode_5500(uint8_t slot, const uint8_t *record, size_t len, vega_decoder_t *out)
{
    if (!record || !out || len < VEGA_DECODER_RECORD_LEN) {
        return false;
    }
    memset(out, 0, sizeof(*out));
    out->slot = slot;
    out->bus = (uint8_t)((record[0] & 0x03) + 1);
    out->enabled = (record[0] & 0x08) != 0;
    out->type = record[8];
    out->sensor_id = rd_u16(record + 9);
    /* Bytes 11..41 are a 31-byte CP1251 string. */
    cp1251_to_utf8(record + 11, 31, out->name, sizeof(out->name));
    out->can_id = rd_u32(record + 42);
    out->len_bytes = record[55];
    uint32_t fbits = rd_u32(record + 73);
    uint32_t obits = rd_u32(record + 77);
    memcpy(&out->factor, &fbits, sizeof(float));
    memcpy(&out->offset, &obits, sizeof(float));
    return out->enabled && out->sensor_id != 0 && out->can_id != 0;
}
