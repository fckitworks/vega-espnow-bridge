/*
 * Host-side unit tests for the pure-C modules (no ESP-IDF needed):
 *   cc -std=c11 -Wall -Wextra -Iinclude test/test_host.c src/vega_frame.c \
 *      src/vega_protocol.c src/cp1251.c src/link_proto.c -o /tmp/vega_test && /tmp/vega_test
 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cp1251.h"
#include "link_proto.h"
#include "vega_frame.h"
#include "vega_protocol.h"

static int fails;

#define CHECK(cond)                                                               \
    do {                                                                          \
        if (!(cond)) {                                                            \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            fails++;                                                              \
        }                                                                         \
    } while (0)

/* ---- mock tracker ------------------------------------------------------ */
typedef struct {
    uint8_t rx[4096];
    size_t rx_len;
    uint8_t tx[4096];
    size_t tx_len;
    uint32_t now;
    uint16_t expect_pin_ok;
} mock_t;

static void mock_push(mock_t *m, uint8_t cmd, const uint8_t *payload, size_t plen)
{
    m->tx_len += vega_frame_encode(cmd, payload, plen, m->tx + m->tx_len,
                                   sizeof(m->tx) - m->tx_len);
}

static int mock_write(void *ctx, const uint8_t *data, size_t len, uint32_t timeout)
{
    (void)timeout;
    mock_t *m = ctx;
    memcpy(m->rx + m->rx_len, data, len);
    m->rx_len += len;
    return 0;
}

static int mock_read(void *ctx, uint8_t *buf, size_t cap, uint32_t timeout)
{
    (void)timeout;
    mock_t *m = ctx;
    if (m->tx_len == 0) {
        m->now += 10;
        return 0;
    }
    size_t n = m->tx_len < cap ? m->tx_len : cap;
    memcpy(buf, m->tx, n);
    memmove(m->tx, m->tx + n, m->tx_len - n);
    m->tx_len -= n;
    return (int)n;
}

static void mock_delay(void *ctx, uint32_t ms) { ((mock_t *)ctx)->now += ms; }
static uint32_t mock_now(void *ctx) { return ((mock_t *)ctx)->now; }

/* ---- tests -------------------------------------------------------------- */
static void test_crc(void)
{
    const uint8_t s[] = "123456789";
    CHECK(vega_crc32(s, 9) == 0xCBF43926u);
    const uint8_t z[1] = {0};
    CHECK(vega_crc32(z, 0) == 0);
}

static void test_auth_payload(void)
{
    uint8_t p[17];
    CHECK(vega_auth_payload("1234", p) == 5);
    CHECK(memcmp(p, "1234\0", 5) == 0);
    CHECK(vega_auth_payload("12345", p) == 17);
    CHECK(memcmp(p, "12345", 5) == 0 && p[5] == 0 && p[16] == 0);
    CHECK(vega_auth_payload("", p) == 0);
    CHECK(vega_auth_payload("12345678901234567", p) == 0);
}

static void test_frames(void)
{
    uint8_t out[64];
    size_t n = vega_frame_encode(VEGA_CMD_AUTH, (const uint8_t *)"TESTPIN", 7, out, sizeof(out));
    CHECK(n == 3 + 7 + 4);
    /* Known vector from Python zlib.crc32. */
    uint8_t pin17[17] = "TESTPIN";
    n = vega_frame_encode(VEGA_CMD_AUTH, pin17, 17, out, sizeof(out));
    CHECK(n == 24);
    const uint8_t vec[24] = {0x11, 0x00, 0x05, 'T', 'E', 'S', 'T', 'P', 'I', 'N', 0, 0, 0, 0,
                             0, 0, 0, 0, 0, 0, 0x97, 0xd8, 0x8b, 0x82};
    CHECK(memcmp(out, vec, 24) == 0);

    /* GET 5500/0 frame: 10-byte payload, req_id=7. */
    uint8_t payload[10] = {7, 0, 0, 0, 0x03, 0x04, 0x7c, 0x15, 0, 0};
    n = vega_frame_encode(VEGA_CMD_COMMAND, payload, 10, out, sizeof(out));
    CHECK(n == 17);
    CHECK(out[0] == 10 && out[2] == 1);
    CHECK(vega_crc32(out, 13) == 0x5e694eccu);
}

static void feed_count(void *ctx, uint8_t cmd, const uint8_t *payload, size_t len)
{
    (void)cmd;
    (void)payload;
    (void)len;
    (*(int *)ctx)++;
}

static void test_parser_resync(void)
{
    uint8_t a[64], b[64];
    size_t na = vega_frame_encode(VEGA_CMD_GET_DEV_INF_ANS, (const uint8_t *)"abc", 3, a, sizeof(a));
    size_t nb = vega_frame_encode(VEGA_CMD_COMMAND_ANS, (const uint8_t *)"xy", 2, b, sizeof(b));
    /* Garbage + corrupt frame + two valid frames, fed byte by byte. */
    uint8_t stream[128];
    size_t at = 0;
    stream[at++] = 0xAA;
    stream[at++] = 0xFF;
    stream[at++] = 0x13;
    stream[at++] = 0x37;
    for (size_t i = 0; i < na; ++i) {
        stream[at + i] = a[i];
    }
    stream[at + na / 2] ^= 0x55; /* break CRC of first frame */
    at += na;
    memcpy(stream + at, b, nb);
    at += nb;
    memcpy(stream + at, a, na);
    at += na;

    vega_parser_t p;
    vega_parser_init(&p);
    int got = 0;
    for (size_t i = 0; i < at; ++i) {
        vega_parser_feed(&p, stream + i, 1, feed_count, &got);
    }
    CHECK(got == 2);
    CHECK(p.frames_ok == 2);
    CHECK(p.crc_errors >= 1);
    /* Also in one big chunk including invalid length prefix. */
    vega_parser_init(&p);
    got = 0;
    vega_parser_feed(&p, stream, at, feed_count, &got);
    CHECK(got == 2);
    CHECK(p.frames_ok == 2);
}

static void test_protocol_auth_and_read(void)
{
    mock_t m;
    memset(&m, 0, sizeof(m));
    vega_io_t io = {mock_write, mock_read, mock_delay, mock_now};
    vega_client_t c;
    vega_client_init(&c, io, &m);

    /* Not authenticated yet. */
    uint8_t val[32];
    size_t vlen = 0;
    CHECK(vega_read_setting(&c, 2800, 0, val, sizeof(val), &vlen, 100) == VEGA_RES_AUTH);

    /* Auth reject. */
    uint8_t rej[1] = {0};
    mock_push(&m, VEGA_CMD_AUTH_ANS, rej, 1);
    bool authed, rejected, timed_out;
    CHECK(!vega_auth(&c, "1234", 100, &authed, &rejected, &timed_out));
    CHECK(rejected && !timed_out);

    /* Auth success; check wire payload. */
    m.rx_len = 0;
    uint8_t ok[1] = {1};
    mock_push(&m, VEGA_CMD_AUTH_ANS, ok, 1);
    CHECK(vega_auth(&c, "1234", 100, &authed, &rejected, &timed_out));
    CHECK(authed && !rejected && !timed_out);
    CHECK(m.rx_len == 3 + 5 + 4);
    CHECK(m.rx[0] == 5 && m.rx[2] == VEGA_CMD_AUTH);
    CHECK(memcmp(m.rx + 3, "1234\0", 5) == 0);

    /* Read sensor 2800/0 -> 4-byte value. */
    uint8_t ans[6 + 3 + 4] = {0};
    ans[0] = 1; /* req id 1 */
    ans[4] = 1; /* status ok */
    ans[5] = 7; /* size */
    ans[6] = 0xF0; ans[7] = 0x0A; /* 2800 = 0x0AF0 */
    ans[8] = 4;
    ans[9] = 0x11; ans[10] = 0x22; ans[11] = 0x33; ans[12] = 0x44;
    mock_push(&m, VEGA_CMD_COMMAND_ANS, ans, sizeof(ans));
    m.rx_len = 0;
    CHECK(vega_read_setting(&c, 2800, 0, val, sizeof(val), &vlen, 100) == VEGA_RES_OK);
    CHECK(vlen == 4 && memcmp(val, "\x11\x22\x33\x44", 4) == 0);
    CHECK(m.rx_len == 17);
    CHECK(m.rx[2] == VEGA_CMD_COMMAND);
    CHECK(m.rx[3] == 1 && m.rx[7] == 3 && m.rx[8] == 4 && m.rx[9] == 0xf0);
    CHECK(m.rx[10] == 0x0a && m.rx[11] == 0 && m.rx[12] == 0);

    /* Stale answer (req id 1) to request 2 is ignored -> timeout. */
    mock_push(&m, VEGA_CMD_COMMAND_ANS, ans, sizeof(ans));
    CHECK(vega_read_setting(&c, 2800, 0, val, sizeof(val), &vlen, 30) == VEGA_RES_TIMEOUT);
    CHECK(vega_read_setting(&c, 2800, 0, val, sizeof(val), &vlen, 30) == VEGA_RES_TIMEOUT);
    /* Tracked answer with status 0 -> refused (req id 4 after the two timeouts). */
    m.tx_len = 0;
    ans[0] = 4;
    ans[4] = 0;
    mock_push(&m, VEGA_CMD_COMMAND_ANS, ans, sizeof(ans));
    CHECK(vega_read_setting(&c, 2800, 0, val, sizeof(val), &vlen, 100) == VEGA_RES_REFUSED);
}

static void test_cp1251(void)
{
    /* "Скорость (км/ч)" in CP1251. */
    const uint8_t src[] = {0xD1, 0xEA, 0xEE, 0xF0, 0xEE, 0xF1, 0xF2, 0xFC, ' ', '(', 0xEA, 0xEC,
                           '/', 0xF7, ')', ' ', ' ', 0};
    char out[96];
    size_t n = cp1251_to_utf8(src, sizeof(src), out, sizeof(out));
    CHECK(strcmp(out, "\xD0\xA1\xD0\xBA\xD0\xBE\xD1\x80\xD0\xBE\xD1\x81\xD1\x82\xD1\x8C "
                      "(\xD0\xBA\xD0\xBC/\xD1\x87)") == 0);
    CHECK(n == strlen(out));
    char small[4];
    cp1251_to_utf8(src, sizeof(src), small, sizeof(small));
    CHECK(small[0] != 0);
}

static void test_decode_5500(void)
{
    /* Slot 1 "Скорость (км/ч)": bus 2, enabled, sensor 2801 (0x0AF1), CAN 0x0A0. */
    uint8_t rec[84];
    memset(rec, 0, sizeof(rec));
    rec[0] = 0x09; /* bus bits = 1 => bus 2, enabled bit 3 */
    rec[1] = 1;
    rec[8] = 7;
    rec[9] = 0xF1; rec[10] = 0x0A;
    const char name_cp[] = "\xD1\xEA\xEE\xF0\xEE\xF1\xF2\xFC ("
                           "\xEA\xEC/\xF7)";
    memcpy(rec + 11, name_cp, strlen(name_cp));
    rec[42] = 0xA0; rec[43] = 0x00; rec[44] = 0; rec[45] = 0;
    rec[55] = 16;
    float f = 0.01f, o = -100.0f;
    memcpy(rec + 73, &f, 4);
    memcpy(rec + 77, &o, 4);
    vega_decoder_t d;
    CHECK(vega_decode_5500(1, rec, sizeof(rec), &d));
    CHECK(d.slot == 1 && d.bus == 2 && d.enabled && d.type == 7);
    CHECK(d.sensor_id == 2801 && d.can_id == 0x0A0 && d.len_bytes == 16);
    CHECK(strcmp(d.name, "\xD0\xA1\xD0\xBA\xD0\xBE\xD1\x80\xD0\xBE\xD1\x81\xD1\x82\xD1\x8C "
                         "(\xD0\xBA\xD0\xBC/\xD1\x87)") == 0);
    CHECK(fabsf(d.factor - 0.01f) < 1e-6f && fabsf(d.offset + 100.0f) < 1e-4f);

    /* Disabled record: same id/can but no enabled bit -> inactive. */
    rec[0] = 0x00;
    CHECK(!vega_decode_5500(31, rec, sizeof(rec), &d));
    CHECK(d.sensor_id == 2801); /* still parsed for diagnostics */
    /* Empty slot. */
    memset(rec, 0, sizeof(rec));
    CHECK(!vega_decode_5500(50, rec, sizeof(rec), &d));
    CHECK(!vega_decode_5500(0, rec, 80, &d));
}

static void test_link_proto(void)
{
    link_entry_t e[3];
    memset(e, 0, sizeof(e));
    e[0].sensor_id = 2800; e[0].status = LINK_ENTRY_OK; e[0].len = 4;
    e[0].value[0] = 1; e[0].value[1] = 2; e[0].value[2] = 3; e[0].value[3] = 4;
    e[1].sensor_id = 2801; e[1].status = LINK_ENTRY_UNAVAILABLE; e[1].len = 0;
    e[2].sensor_id = 2802; e[2].status = LINK_ENTRY_OK; e[2].len = 2;
    e[2].value[0] = 0xAA; e[2].value[1] = 0xBB;
    CHECK(link_packet_size(e, 3) == 16 + 8 + 4 + 6 + 4);

    uint8_t buf[LINK_MAX_PACKET];
    size_t n = link_packet_encode(buf, sizeof(buf), LINK_TYPE_TELEMETRY, 42, 123456, 0, e, 3);
    CHECK(n == 38);
    link_packet_t p;
    CHECK(link_packet_decode(buf, n, &p));
    CHECK(p.type == LINK_TYPE_TELEMETRY && p.seq == 42 && p.uptime_ms == 123456 && p.count == 3);
    CHECK(p.entries[0].sensor_id == 2800 && p.entries[0].status == 0 &&
          p.entries[0].len == 4 && p.entries[0].value[3] == 4);
    CHECK(p.entries[1].sensor_id == 2801 && p.entries[1].status == 1 && p.entries[1].len == 0);
    CHECK(p.entries[2].sensor_id == 2802 && p.entries[2].len == 2 && p.entries[2].value[1] == 0xBB);

    /* Corruptions rejected. */
    buf[n - 1] ^= 1;
    CHECK(!link_packet_decode(buf, n, &p));
    buf[n - 1] ^= 1;
    CHECK(!link_packet_decode(buf, n - 1, &p));
    buf[2] = 2;
    CHECK(!link_packet_decode(buf, n, &p));

    /* Batch splitting: 32 x 8-byte values = 32*12+20 = 404 > 240, so only 18 fit. */
    link_entry_t many[32];
    memset(many, 0, sizeof(many));
    for (int i = 0; i < 32; ++i) {
        many[i].sensor_id = (uint16_t)(100 + i);
        many[i].len = 8;
    }
    n = link_packet_encode(buf, sizeof(buf), LINK_TYPE_TELEMETRY, 1, 1, 0, many, 32);
    CHECK(n == 16 + 18 * 12 + 4);
    CHECK(link_packet_decode(buf, n, &p) && p.count == 18);
    /* 31 real sensors with <= 8-byte values typically fit in 2 packets (~31*12+20=392). */
    /* HELLO with zero entries. */
    n = link_packet_encode(buf, sizeof(buf), LINK_TYPE_HELLO, 0, 0, 0, NULL, 0);
    CHECK(n == 20);
    CHECK(link_packet_decode(buf, n, &p) && p.type == LINK_TYPE_HELLO && p.count == 0);
}

int main(void)
{
    test_crc();
    test_auth_payload();
    test_frames();
    test_parser_resync();
    test_protocol_auth_and_read();
    test_cp1251();
    test_decode_5500();
    test_link_proto();
    if (fails) {
        printf("%d check(s) FAILED\n", fails);
        return 1;
    }
    printf("all host tests passed\n");
    return 0;
}
