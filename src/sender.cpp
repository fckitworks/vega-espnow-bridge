/*
 * Vega MT X CAN LTE v5 -> ESP-NOW sender (ESP32-S3, Arduino framework + ESP-IDF USB Host).
 *
 * Read-only: logs in to the tracker (AUTH), reads CAN decoder map (5500),
 * polls every active decoder's sensor value (CMD_COMMAND subcmd 0x03) and
 * broadcasts/unicasts full telemetry batches over ESP-NOW.
 * It never sends subcmd 0x02 (write) or 0x43 (run CAN script).
 */
#include <Arduino.h>

#include <cstring>

#include "app_config.h"
#include "esp_log.h"
#include "esp_log_runtime.h"
#include "espnow_link.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "link_proto.h"
#include "vega_frame.h"
#include "vega_protocol.h"
#include "vega_usb_cdc.h"

static const char *TAG = "vega_tx";
static const uint8_t k_broadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

enum state_t {
    ST_WAIT_USB = 0,
    ST_WAKE,
    ST_AUTH,
    ST_DISCOVER,
    ST_POLL,
    ST_BACKOFF,
};

static state_t s_state = ST_WAIT_USB;
static uint32_t s_state_at;
static uint32_t s_backoff_until;
static uint8_t s_dev_addr;
static bool s_have_addr;

static vega_client_t s_client;
static vega_decoder_t s_decoders[VEGA_DECODER_SLOT_COUNT];
static size_t s_decoder_count;

static link_entry_t s_batch[LINK_MAX_ENTRIES];
static size_t s_batch_count;
static uint8_t s_tx_packet[LINK_MAX_PACKET];
static uint32_t s_seq;
static uint32_t s_tx_packets;
static uint32_t s_tx_failures;
static uint32_t s_rounds;
static int s_auth_timeouts;

/* ESP-NOW peer discovery (receiver sends HELLO broadcasts). */
static uint8_t s_candidate_mac[6];
static volatile bool s_candidate_ready;
static uint8_t s_peer_mac[6];
static volatile bool s_have_peer;

static uint32_t now_ms()
{
    return (uint32_t)millis();
}

/* ---- vega_protocol transport glue ------------------------------------- */
static int io_write(void *ctx, const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    (void)ctx;
    return vega_usb_cdc_write(data, len, timeout_ms);
}

static int io_read(void *ctx, uint8_t *buf, size_t cap, uint32_t timeout_ms)
{
    (void)ctx;
    return (int)vega_usb_cdc_read(buf, cap, timeout_ms);
}

static void io_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    vTaskDelay(pdMS_TO_TICKS(ms));
}

static uint32_t io_now(void *ctx)
{
    (void)ctx;
    return now_ms();
}

/* ---- ESP-NOW receive (WiFi task context) ------------------------------ */
static void on_espnow_rx(const uint8_t src_mac[6], const uint8_t *data, int len)
{
    if (!src_mac || !data || len < LINK_HEADER_LEN) {
        return;
    }
    if (data[0] != LINK_MAGIC0 || data[1] != LINK_MAGIC1 ||
        data[2] != LINK_VERSION || data[3] != LINK_TYPE_HELLO) {
        return;
    }
    if (!s_have_peer && !s_candidate_ready) {
        memcpy(s_candidate_mac, src_mac, 6);
        __sync_synchronize();
        s_candidate_ready = true;
    }
}

static void process_peer_candidate()
{
    if (!s_candidate_ready || s_have_peer) {
        return;
    }
    uint8_t mac[6];
    memcpy(mac, s_candidate_mac, 6);
    __sync_synchronize();
    s_candidate_ready = false;
    esp_err_t err = espnow_link_add_peer(mac);
    if (err == ESP_OK) {
        memcpy(s_peer_mac, mac, 6);
        s_have_peer = true;
        ESP_LOGI(TAG, "receiver paired: %02X:%02X:%02X:%02X:%02X:%02X (unicast ACK on)",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        ESP_LOGW(TAG, "add peer failed: %s", esp_err_to_name(err));
    }
}

/* ---- ESP-NOW send ------------------------------------------------------ */
static bool send_packet(const uint8_t *pkt, size_t plen)
{
    bool have_peer = s_have_peer;
    uint8_t dest[6];
    memcpy(dest, have_peer ? s_peer_mac : k_broadcast, 6);

    bool sent_ok = false;
    for (int attempt = 0; attempt <= ESPNOW_SEND_RETRIES && !sent_ok; ++attempt) {
        bool delivered = false;
        int rc = espnow_link_send(dest, pkt, plen, ESPNOW_SEND_TIMEOUT_MS, &delivered);
        sent_ok = (rc == 0 && delivered);
        if (!sent_ok) {
            vTaskDelay(pdMS_TO_TICKS(8));
        }
    }
    if (!sent_ok && have_peer) {
        /* A lost ACK does not mean the receiver cannot hear a broadcast. */
        bool delivered = false;
        int rc = espnow_link_send(k_broadcast, pkt, plen, ESPNOW_SEND_TIMEOUT_MS, &delivered);
        sent_ok = (rc == 0 && delivered);
    }
    return sent_ok;
}

static void flush_batch()
{
    if (s_batch_count == 0) {
        return;
    }
    uint32_t seq = s_seq++;
    size_t plen = link_packet_encode(s_tx_packet, sizeof(s_tx_packet), LINK_TYPE_TELEMETRY,
                                     seq, now_ms(), 0, s_batch, s_batch_count);
    if (plen == 0) {
        s_batch_count = 0;
        return;
    }
    bool sent_ok = send_packet(s_tx_packet, plen);
    if (sent_ok) {
        s_tx_packets++;
    } else {
        s_tx_failures++;
        ESP_LOGW(TAG, "ESP-NOW send failed (seq=%lu, %u entries)",
                 (unsigned long)seq, (unsigned)s_batch_count);
    }
    s_batch_count = 0;
}

static void send_heartbeat()
{
    uint8_t flags = (s_state == ST_POLL && s_decoder_count > 0) ? 0x01 : 0x00;
    uint8_t pkt[LINK_HEADER_LEN + LINK_CRC_LEN];
    size_t plen = link_packet_encode(pkt, sizeof(pkt), LINK_TYPE_HEARTBEAT, 0, now_ms(),
                                     flags, NULL, 0);
    if (plen > 0) {
        send_packet(pkt, plen);
    }
}

static size_t batch_wire_size(size_t count, size_t extra_entry_size)
{
    size_t base = LINK_HEADER_LEN + LINK_CRC_LEN;
    for (size_t i = 0; i < count; ++i) {
        size_t len = s_batch[i].len;
        if (len > LINK_MAX_VALUE_LEN) {
            len = LINK_MAX_VALUE_LEN;
        }
        base += 4 + len;
    }
    return base + extra_entry_size;
}

static void batch_add(uint16_t sensor_id, uint8_t status, const uint8_t *value, size_t len)
{
    if (status == LINK_ENTRY_OK) {
        if (!value || len > LINK_MAX_VALUE_LEN) {
            /* Never truncate a numeric value: report it as unavailable instead. */
            status = LINK_ENTRY_UNAVAILABLE;
            len = 0;
        }
    } else {
        status = LINK_ENTRY_UNAVAILABLE;
        len = 0;
    }
    size_t entry_size = 4 + (status == LINK_ENTRY_OK ? len : 0);
    if (s_batch_count >= LINK_MAX_ENTRIES ||
        batch_wire_size(s_batch_count, entry_size) > LINK_MAX_PACKET) {
        flush_batch();
    }
    link_entry_t *e = &s_batch[s_batch_count++];
    memset(e, 0, sizeof(*e));
    e->sensor_id = sensor_id;
    e->status = status;
    e->len = (uint8_t)len;
    if (status == LINK_ENTRY_OK && len > 0) {
        memcpy(e->value, value, len);
    }
}

/* ---- USB / tracker session -------------------------------------------- */
static void pulse_dtr_and_reset_parser()
{
    /* Order matters: line coding first, then DTR high->low wake pulse. */
    vega_usb_cdc_set_line_coding(VEGA_USB_BAUD);
    vega_usb_cdc_set_dtr_rts(true, false);
    vTaskDelay(pdMS_TO_TICKS(VEGA_DTR_PULSE_MS));
    vega_usb_cdc_set_dtr_rts(false, false);
    vTaskDelay(pdMS_TO_TICKS(VEGA_DTR_PULSE_MS));
    vega_usb_cdc_flush_rx();
    vega_parser_init(&s_client.parser);
    s_client.authed = false;
}

static void enter_wait_usb(const char *why)
{
    ESP_LOGW(TAG, "%s -> waiting for Vega USB", why);
    s_batch_count = 0;
    s_client.authed = false;
    s_have_addr = false;
    s_state = ST_WAIT_USB;
    s_state_at = now_ms();
}

static void session_recover(const char *why)
{
    ESP_LOGW(TAG, "%s", why);
    s_batch_count = 0;
    s_client.authed = false;
    if (!vega_usb_cdc_is_connected()) {
        vega_usb_cdc_close();
        enter_wait_usb("USB disconnected");
        return;
    }
    s_state = ST_WAKE;
    s_state_at = now_ms();
}

static void reopen_device()
{
    if (!s_have_addr) {
        enter_wait_usb("no device address to reopen");
        return;
    }
    uint8_t addr = s_dev_addr;
    vega_usb_cdc_close();
    esp_err_t err = vega_usb_cdc_open(addr);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "USB session reopened at address %u", addr);
        s_state = ST_WAKE;
        s_state_at = now_ms();
    } else {
        enter_wait_usb("reopen failed");
    }
}

static vega_result_t read_with_retries(uint16_t id, uint16_t sub, uint8_t *buf, size_t cap,
                                       size_t *out_len, uint32_t timeout_ms, int attempts)
{
    vega_result_t r = VEGA_RES_TIMEOUT;
    for (int a = 0; a < attempts; ++a) {
        r = vega_read_setting(&s_client, id, sub, buf, cap, out_len, timeout_ms);
        if (r == VEGA_RES_OK || r == VEGA_RES_REFUSED || r == VEGA_RES_AUTH) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(8));
    }
    return r;
}

static void do_discover()
{
    size_t found = 0;
    int consecutive_timeouts = 0;
    uint8_t rec[VEGA_DECODER_RECORD_LEN];

    for (uint16_t slot = 0; slot < VEGA_DECODER_SLOT_COUNT; ++slot) {
        if (!vega_usb_cdc_is_connected()) {
            vega_usb_cdc_close();
            enter_wait_usb("USB disconnected during discovery");
            return;
        }
        size_t len = 0;
        vega_result_t r = read_with_retries(5500, slot, rec, sizeof(rec), &len,
                                            VEGA_DISCOVERY_TIMEOUT_MS, 3);
        if (r == VEGA_RES_OK) {
            consecutive_timeouts = 0;
            if (len == VEGA_DECODER_RECORD_LEN && found < VEGA_DECODER_SLOT_COUNT) {
                vega_decoder_t d;
                if (vega_decode_5500((uint8_t)slot, rec, len, &d)) {
                    s_decoders[found++] = d;
                }
            }
        } else if (r == VEGA_RES_REFUSED) {
            consecutive_timeouts = 0;
        } else if (r == VEGA_RES_TIMEOUT) {
            if (++consecutive_timeouts >= 3) {
                session_recover("tracker stopped answering during discovery");
                return;
            }
        } else if (r == VEGA_RES_IO) {
            session_recover("USB I/O error during discovery");
            return;
        } else if (r == VEGA_RES_AUTH) {
            session_recover("authorisation lost during discovery");
            return;
        } else {
            consecutive_timeouts = 0;
        }
    }

    if (found == 0) {
        /*
         * Empty profile, or the tracker dropped our session (all reads
         * refused). Re-run wake + AUTH after a pause instead of polling
         * 128 empty slots forever.
         */
        ESP_LOGW(TAG, "no active CAN decoders in 5500 (empty profile or session lost); re-auth in 5 s");
        vTaskDelay(pdMS_TO_TICKS(5000));
        if (!vega_usb_cdc_is_connected()) {
            vega_usb_cdc_close();
            enter_wait_usb("USB disconnected while waiting for decoders");
            return;
        }
        s_state = ST_WAKE;
        s_state_at = now_ms();
        return;
    }

    s_decoder_count = found;
    ESP_LOGI(TAG, "active CAN decoders: %u", (unsigned)found);
    for (size_t i = 0; i < found; ++i) {
        const vega_decoder_t *d = &s_decoders[i];
        ESP_LOGI(TAG, "  slot %3u  sensor %-5u  CAN 0x%03lX  bus %u  %u bit  %s",
                 (unsigned)d->slot, (unsigned)d->sensor_id, (unsigned long)d->can_id,
                 (unsigned)d->bus, (unsigned)d->len_bytes, d->name);
    }
    s_rounds = 0;
    s_batch_count = 0;
    s_state = ST_POLL;
    s_state_at = now_ms();
}

static void do_poll_round()
{
    uint32_t t0 = now_ms();
    int ok = 0, failed = 0, consecutive_timeouts = 0;

    for (size_t i = 0; i < s_decoder_count; ++i) {
        if (!vega_usb_cdc_is_connected()) {
            vega_usb_cdc_close();
            enter_wait_usb("USB disconnected during polling");
            return;
        }
        uint8_t value[64];
        size_t vlen = 0;
        uint16_t sid = s_decoders[i].sensor_id;
        vega_result_t r = read_with_retries(sid, 0, value, sizeof(value), &vlen,
                                            VEGA_POLL_TIMEOUT_MS, 2);
        switch (r) {
        case VEGA_RES_OK:
            ok++;
            consecutive_timeouts = 0;
            batch_add(sid, LINK_ENTRY_OK, value, vlen);
            break;
        case VEGA_RES_REFUSED:
            failed++;
            consecutive_timeouts = 0;
            batch_add(sid, LINK_ENTRY_UNAVAILABLE, NULL, 0);
            break;
        case VEGA_RES_TIMEOUT:
            failed++;
            batch_add(sid, LINK_ENTRY_UNAVAILABLE, NULL, 0);
            if (++consecutive_timeouts >= VEGA_MAX_CONSECUTIVE_TIMEOUTS) {
                s_rounds++;
                session_recover("tracker stopped answering (timeout)");
                return;
            }
            break;
        case VEGA_RES_AUTH:
            s_rounds++;
            session_recover("authorisation lost during polling");
            return;
        case VEGA_RES_IO:
            s_rounds++;
            session_recover("USB I/O error during polling");
            return;
        default:
            failed++;
            consecutive_timeouts = 0;
            batch_add(sid, LINK_ENTRY_UNAVAILABLE, NULL, 0);
            break;
        }
    }

    flush_batch();
    s_rounds++;
    uint32_t dt = now_ms() - t0;
    if (s_rounds <= 3 || (s_rounds % 50) == 0) {
        ESP_LOGI(TAG, "round %lu: ok=%d fail=%d pkts=%lu tx_fail=%lu %lu ms -> %s",
                 (unsigned long)s_rounds, ok, failed, (unsigned long)s_tx_packets,
                 (unsigned long)s_tx_failures, (unsigned long)dt,
                 s_have_peer ? "unicast" : "broadcast");
    }
    vTaskDelay(pdMS_TO_TICKS(VEGA_POLL_GAP_MS));
}

/* ---- Arduino entry points --------------------------------------------- */
void setup()
{
    Serial.begin(115200);
    delay(200);
    esp_log_level_set("*", ESP_LOG_INFO);
    ESP_LOGI(TAG, "Vega MT X CAN LTE v5 -> ESP-NOW sender (ESP32-S3)");
    ESP_LOGI(TAG, "read-only mode: AUTH + GET 5500 + sensor reads; no writes/CAN scripts");

    if (strlen(VEGA_PIN) == 0) {
        ESP_LOGE(TAG, "VEGA_PIN is empty: export VEGA_PIN=... before building the sender");
    }

    vega_io_t io;
    io.write = io_write;
    io.read = io_read;
    io.delay_ms = io_delay;
    io.now_ms = io_now;
    vega_client_init(&s_client, io, NULL);

    uint8_t mac[6] = {0};
    esp_err_t err = espnow_link_init(ESPNOW_CHANNEL, on_espnow_rx);
    if (err == ESP_OK) {
        espnow_link_get_mac(mac);
        ESP_LOGI(TAG, "ESP-NOW channel %u, TX mac %02X:%02X:%02X:%02X:%02X:%02X",
                 ESPNOW_CHANNEL, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    } else {
        ESP_LOGE(TAG, "ESP-NOW init failed: %s", esp_err_to_name(err));
    }

    err = vega_usb_cdc_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB CDC host start failed: %s", esp_err_to_name(err));
    }
    s_state = ST_WAIT_USB;
    s_state_at = now_ms();
}

void loop()
{
    process_peer_candidate();

    uint32_t loop_now = now_ms();
    static uint32_t s_last_heartbeat_ms;
    if ((uint32_t)(loop_now - s_last_heartbeat_ms) >= ESPNOW_HEARTBEAT_MS) {
        s_last_heartbeat_ms = loop_now;
        /* Keeps receiver's ESP-NOW link indicator green even without a tracker. */
        send_heartbeat();
    }

    switch (s_state) {
    case ST_WAIT_USB: {
        uint8_t addr = 0;
        if (vega_usb_cdc_wait_device(20, &addr)) {
            esp_err_t err = vega_usb_cdc_open(addr);
            if (err == ESP_OK) {
                s_dev_addr = addr;
                s_have_addr = true;
                ESP_LOGI(TAG, "Vega USB device opened at address %u", addr);
                s_state = ST_WAKE;
                s_state_at = now_ms();
            } else if (err != ESP_ERR_NOT_FOUND) {
                ESP_LOGW(TAG, "USB open failed: %s", esp_err_to_name(err));
            }
        }
        break;
    }

    case ST_WAKE: {
        if (!vega_usb_cdc_is_connected()) {
            vega_usb_cdc_close();
            enter_wait_usb("USB disconnected before wake");
            break;
        }
        uint32_t elapsed = now_ms() - s_state_at;
        if (elapsed < VEGA_RECOVERY_DELAY_MS) {
            vTaskDelay(pdMS_TO_TICKS(20));
            break;
        }
        pulse_dtr_and_reset_parser();
        s_state = ST_AUTH;
        break;
    }

    case ST_AUTH: {
        if (!vega_usb_cdc_is_connected()) {
            vega_usb_cdc_close();
            enter_wait_usb("USB disconnected before auth");
            break;
        }
        if (strlen(VEGA_PIN) == 0) {
            ESP_LOGE(TAG, "cannot authenticate: VEGA_PIN is empty");
            s_backoff_until = now_ms() + 60000u;
            s_state = ST_BACKOFF;
            break;
        }
        bool authed = false, rejected = false, timed_out = false;
        bool ok = vega_auth(&s_client, VEGA_PIN, VEGA_AUTH_TIMEOUT_MS,
                            &authed, &rejected, &timed_out);
        if (ok && authed) {
            s_auth_timeouts = 0;
            ESP_LOGI(TAG, "authorised, reading CAN decoder map (5500)");
            s_state = ST_DISCOVER;
            break;
        }
        if (rejected) {
            s_auth_timeouts = 0;
            ESP_LOGE(TAG, "PIN rejected; waiting %u s (tracker cooldown protection)",
                     (unsigned)(VEGA_BACKOFF_REJECTED_MS / 1000u));
            s_backoff_until = now_ms() + VEGA_BACKOFF_REJECTED_MS;
            s_state = ST_BACKOFF;
            break;
        }
        if (timed_out) {
            s_auth_timeouts++;
            ESP_LOGW(TAG, "auth timeout %d/3", s_auth_timeouts);
            if (s_auth_timeouts >= 3) {
                s_auth_timeouts = 0;
                reopen_device();
            } else {
                s_state = ST_WAKE;
                s_state_at = now_ms();
            }
            break;
        }
        /* Transport/write error or invalid PIN string. */
        ESP_LOGW(TAG, "auth transport error (timeout=%d)", (int)timed_out);
        s_auth_timeouts++;
        if (s_auth_timeouts >= 3) {
            s_auth_timeouts = 0;
            reopen_device();
        } else {
            s_state = ST_WAKE;
            s_state_at = now_ms();
        }
        break;
    }

    case ST_DISCOVER:
        do_discover();
        break;

    case ST_POLL:
        do_poll_round();
        break;

    case ST_BACKOFF: {
        if (!vega_usb_cdc_is_connected()) {
            vega_usb_cdc_close();
            enter_wait_usb("USB disconnected during backoff");
            break;
        }
        if ((int32_t)(now_ms() - s_backoff_until) >= 0) {
            s_state = ST_WAKE;
            s_state_at = now_ms();
        } else {
            vTaskDelay(pdMS_TO_TICKS(50));
        }
        break;
    }

    default:
        s_state = ST_WAIT_USB;
        break;
    }
}
