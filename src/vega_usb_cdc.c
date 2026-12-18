#include "vega_usb_cdc.h"

#include <string.h>

#include "app_config.h"
#include "esp_log.h"
#include "esp_log_runtime.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "usb/usb_helpers.h"
#include "usb/usb_host.h"

static const char *TAG = "vega_usb";

#define EV_LIB_READY    BIT0
#define EV_CLIENT_READY BIT1
#define RX_STREAM_SIZE  8192
#define TX_BUF_SIZE     512

static EventGroupHandle_t s_events;
static QueueHandle_t s_dev_queue;
static StreamBufferHandle_t s_rx_stream;

static usb_host_client_handle_t s_client;
static usb_device_handle_t volatile s_dev;
static volatile bool s_connected;
static volatile bool s_rx_stop;

static TaskHandle_t s_rx_task;
static SemaphoreHandle_t s_rx_done;
static SemaphoreHandle_t s_rx_exited;
static SemaphoreHandle_t s_io_done;
static SemaphoreHandle_t s_ctrl_done;
static SemaphoreHandle_t s_ctrl_lock;
static usb_transfer_t *volatile s_rx_transfer;
static usb_transfer_t *s_tx_transfer;
static usb_transfer_t *s_ctrl_transfer;

static uint8_t s_if_comm = 0xFF;
static uint8_t s_if_data = 0xFF;
static uint8_t s_ep_in;
static uint8_t s_ep_out;
static uint16_t s_mps_in;

static void rx_done_cb(usb_transfer_t *t)
{
    (void)t;
    xSemaphoreGive(s_rx_done);
}

static void io_done_cb(usb_transfer_t *t)
{
    (void)t;
    xSemaphoreGive(s_io_done);
}

static void ctrl_done_cb(usb_transfer_t *t)
{
    (void)t;
    xSemaphoreGive(s_ctrl_done);
}

static void client_event_cb(const usb_host_client_event_msg_t *msg, void *arg)
{
    (void)arg;
    switch (msg->event) {
    case USB_HOST_CLIENT_EVENT_NEW_DEV: {
        uint8_t addr = msg->new_dev.address;
        ESP_LOGI(TAG, "NEW_DEV addr=%u", (unsigned)addr);
        xQueueSend(s_dev_queue, &addr, 0);
        break;
    }
    case USB_HOST_CLIENT_EVENT_DEV_GONE:
        ESP_LOGW(TAG, "DEV_GONE hdl=%p", (void *)msg->dev_gone.dev_hdl);
        if (s_dev && msg->dev_gone.dev_hdl == s_dev) {
            s_connected = false;
        }
        break;
    default:
        break;
    }
}

static void usb_lib_task(void *arg)
{
    (void)arg;
    usb_host_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.skip_phy_setup = false;
    cfg.intr_flags = ESP_INTR_FLAG_LOWMED;
    /*
     * Tracker's GD32 CDC-ACM sends oversized bulk-IN packets (declares HS
     * MPS 512, sends responses up to its whole frame in one FS packet).
     * rx=34 lines -> in_mps=(34-2)*4=128 bytes. nptx=16 (64 B) keeps OUT at 64.
     * Note: HCCHAR MPS >= 128 wedges this DWC core in FS mode; 120 works.
     */
    cfg.fifo_settings_custom.nptx_fifo_lines = 16;
    cfg.fifo_settings_custom.ptx_fifo_lines = 16;
    cfg.fifo_settings_custom.rx_fifo_lines = 34;

    esp_err_t err = usb_host_install(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install failed: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }
    xEventGroupSetBits(s_events, EV_LIB_READY);
    for (;;) {
        uint32_t flags = 0;
        usb_host_lib_handle_events(portMAX_DELAY, &flags);
    }
}

static void usb_client_task(void *arg)
{
    (void)arg;
    /* Client registration is only valid after the host library is installed. */
    xEventGroupWaitBits(s_events, EV_LIB_READY, pdFALSE, pdTRUE, portMAX_DELAY);
    usb_host_client_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.is_synchronous = false;
    cfg.max_num_event_msg = 8;
    cfg.async.client_event_callback = client_event_cb;
    cfg.async.callback_arg = NULL;

    usb_host_client_handle_t client = NULL;
    esp_err_t err = usb_host_client_register(&cfg, &client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_client_register failed: %s", esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }
    s_client = client;
    xEventGroupSetBits(s_events, EV_CLIENT_READY);
    for (;;) {
        usb_host_client_handle_events(s_client, portMAX_DELAY);
    }
}

static esp_err_t ctrl_request(uint8_t bm_request_type, uint8_t request, uint16_t value,
                              uint16_t index, const uint8_t *data, uint16_t length);

/* Clear a device-side endpoint halt (standard CLEAR_FEATURE) and host pipe. */
static esp_err_t ep_clear_halt(usb_device_handle_t dev, uint8_t ep)
{
    esp_err_t ec = ctrl_request(USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_STANDARD |
                                    USB_BM_REQUEST_TYPE_RECIP_ENDPOINT,
                                0x01 /* CLEAR_FEATURE */, 0x0000, ep, NULL, 0);
    esp_err_t eh = usb_host_endpoint_halt(dev, ep);
    esp_err_t ef = usb_host_endpoint_flush(dev, ep);
    esp_err_t epc = usb_host_endpoint_clear(dev, ep);
    ESP_LOGI(TAG, "ep %02x clear_halt: ctrl=%d halt=%d flush=%d clear=%d",
             (unsigned)ep, (int)ec, (int)eh, (int)ef, (int)epc);
    return (ec == ESP_OK && epc == ESP_OK) ? ESP_OK : ESP_FAIL;
}

static void rx_task(void *arg)
{
    (void)arg;
    int rx_size = usb_round_up_to_mps(512, (int)s_mps_in);
    if (rx_size < (int)s_mps_in || rx_size <= 0) {
        rx_size = (int)s_mps_in;
    }
    if (rx_size <= 0) {
        rx_size = 128;
    }
    usb_transfer_t *t = NULL;
    esp_err_t err = usb_host_transfer_alloc((size_t)rx_size, 0, &t);
    if (err != ESP_OK || !t) {
        ESP_LOGE(TAG, "RX transfer alloc failed: %s", esp_err_to_name(err));
        xSemaphoreGive(s_rx_exited);
        vTaskDelete(NULL);
        return;
    }
    s_rx_transfer = t;
    ep_clear_halt(s_dev, s_ep_in);

    int fail_logs = 0;
    while (!s_rx_stop && s_connected) {
        usb_device_handle_t dev = s_dev;
        if (!dev) {
            break;
        }
        t->device_handle = dev;
        t->bEndpointAddress = s_ep_in;
        t->num_bytes = rx_size;
        t->actual_num_bytes = 0;
        t->callback = rx_done_cb;
        t->context = NULL;
        t->timeout_ms = 0;
        xSemaphoreTake(s_rx_done, 0);

        err = usb_host_transfer_submit(t);
        if (err != ESP_OK) {
            if (!s_connected || s_rx_stop) {
                break;
            }
            if (fail_logs++ < 5) {
                ESP_LOGW(TAG, "IN submit failed: %s", esp_err_to_name(err));
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        bool done = false;
        for (;;) {
            if (xSemaphoreTake(s_rx_done, pdMS_TO_TICKS(50)) == pdTRUE) {
                done = true;
                break;
            }
            if (s_rx_stop || !s_connected) {
                /* Cancel the pending IN transfer from this task. */
                usb_host_endpoint_halt(dev, s_ep_in);
                usb_host_endpoint_flush(dev, s_ep_in);
                if (xSemaphoreTake(s_rx_done, pdMS_TO_TICKS(1000)) == pdTRUE) {
                    done = true;
                }
                break;
            }
        }
        if (!done) {
            /* Transfer may still be owned by the host stack: never free it here. */
            s_rx_transfer = NULL;
            ESP_LOGE(TAG, "RX transfer did not complete on stop");
            xSemaphoreGive(s_rx_exited);
            vTaskDelete(NULL);
            return;
        }

        usb_transfer_status_t st = t->status;
        if (st != USB_TRANSFER_STATUS_COMPLETED && fail_logs++ < 20) {
            ESP_LOGW(TAG, "IN done status=%d actual=%d", (int)st, (int)t->actual_num_bytes);
        }
        if (st == USB_TRANSFER_STATUS_COMPLETED) {
            if (t->actual_num_bytes > 0) {
                xStreamBufferSend(s_rx_stream, t->data_buffer, (size_t)t->actual_num_bytes, 0);
            }
        } else if (st == USB_TRANSFER_STATUS_NO_DEVICE ||
                   st == USB_TRANSFER_STATUS_CANCELED) {
            if (s_rx_stop || !s_connected) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        } else {
            if (!s_connected) {
                break;
            }
            /* STALL/OVERFLOW/ERROR leave pipe (and device EP) halted: clear both. */
            if (fail_logs++ < 20) {
                ep_clear_halt(dev, s_ep_in);
            } else {
                ep_clear_halt(dev, s_ep_in);
                vTaskDelay(pdMS_TO_TICKS(50));
            }
            vTaskDelay(pdMS_TO_TICKS(5));
        }
    }

    s_rx_transfer = NULL;
    usb_host_transfer_free(t);
    xSemaphoreGive(s_rx_exited);
    vTaskDelete(NULL);
}

esp_err_t vega_usb_cdc_start(void)
{
    if (s_events) {
        return ESP_OK;
    }
    s_events = xEventGroupCreate();
    s_dev_queue = xQueueCreate(8, sizeof(uint8_t));
    s_rx_stream = xStreamBufferCreate(RX_STREAM_SIZE, 1);
    s_rx_done = xSemaphoreCreateBinary();
    s_rx_exited = xSemaphoreCreateBinary();
    s_io_done = xSemaphoreCreateBinary();
    s_ctrl_done = xSemaphoreCreateBinary();
    s_ctrl_lock = xSemaphoreCreateMutex();
    if (!s_events || !s_dev_queue || !s_rx_stream || !s_rx_done ||
        !s_rx_exited || !s_io_done || !s_ctrl_done || !s_ctrl_lock) {
        return ESP_ERR_NO_MEM;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(usb_lib_task, "usb_lib", 4096, NULL, 3, NULL, 0);
    if (ok != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }
    ok = xTaskCreatePinnedToCore(usb_client_task, "usb_client", 4096, NULL, 4, NULL, 0);
    if (ok != pdTRUE) {
        return ESP_ERR_NO_MEM;
    }

    EventBits_t bits = xEventGroupWaitBits(s_events, EV_LIB_READY | EV_CLIENT_READY,
                                           pdFALSE, pdTRUE, pdMS_TO_TICKS(3000));
    if ((bits & (EV_LIB_READY | EV_CLIENT_READY)) != (EV_LIB_READY | EV_CLIENT_READY)) {
        ESP_LOGE(TAG, "USB host stack did not start");
        return ESP_ERR_TIMEOUT;
    }
    ESP_LOGI(TAG, "USB host started (waiting for Vega CDC-ACM)");
    return ESP_OK;
}

bool vega_usb_cdc_is_connected(void)
{
    return s_connected;
}

bool vega_usb_cdc_wait_device(uint32_t timeout_ms, uint8_t *dev_addr)
{
    if (!s_dev_queue || !dev_addr) {
        return false;
    }
    return xQueueReceive(s_dev_queue, dev_addr, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

esp_err_t vega_usb_cdc_open(uint8_t dev_addr)
{
    if (!s_client) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_connected || s_dev) {
        return ESP_ERR_INVALID_STATE;
    }

    usb_device_handle_t dev = NULL;
    esp_err_t err = usb_host_device_open(s_client, dev_addr, &dev);
    if (err != ESP_OK) {
        return err;
    }

    const usb_device_desc_t *dd = NULL;
    err = usb_host_get_device_descriptor(dev, &dd);
    if (err != ESP_OK || !dd) {
        usb_host_device_close(s_client, dev);
        return err != ESP_OK ? err : ESP_FAIL;
    }
    if (dd->idVendor != VEGA_USB_VID || dd->idProduct != VEGA_USB_PID) {
        ESP_LOGI(TAG, "skip USB device %04x:%04x", dd->idVendor, dd->idProduct);
        usb_host_device_close(s_client, dev);
        return ESP_ERR_NOT_FOUND;
    }

    const usb_config_desc_t *cfg = NULL;
    err = usb_host_get_active_config_descriptor(dev, &cfg);
    if (err != ESP_OK || !cfg) {
        usb_host_device_close(s_client, dev);
        return err != ESP_OK ? err : ESP_FAIL;
    }

    ESP_LOGI(TAG, "Vega cfg: bNumInterfaces=%u wTotalLength=%u descLen=%u",
             (unsigned)cfg->bNumInterfaces, (unsigned)cfg->wTotalLength,
             (unsigned)cfg->bLength);
    {
        const uint8_t *raw = (const uint8_t *)cfg;
        char line[256];
        size_t pos = 0;
        for (size_t i = 0; i < cfg->wTotalLength; ++i) {
            if (pos + 4 >= sizeof(line)) {
                line[pos] = '\0';
                ESP_LOGI(TAG, "cfg dump: %s", line);
                pos = 0;
            }
            static const char hx[] = "0123456789abcdef";
            line[pos++] = hx[raw[i] >> 4];
            line[pos++] = hx[raw[i] & 0x0F];
            line[pos++] = ' ';
        }
        line[pos] = '\0';
        ESP_LOGI(TAG, "cfg dump: %s", line);
    }

    /*
     * Walk the raw configuration descriptor directly. The IDF helper
     * usb_parse_endpoint_descriptor_by_index() returned NULL for the second
     * endpoint of this tracker's CDC data interface (GD32-CDC_ACM).
     */
    uint8_t if_comm = 0xFF, if_data = 0xFF;
    uint8_t ep_in = 0, ep_out = 0;
    uint16_t mps_in = 0;
    const uint8_t *raw = (const uint8_t *)cfg;
    uint8_t *rw = (uint8_t *)cfg; /* host object's descriptor buffer, patched below */
    size_t at = 0;
    uint8_t cur_if = 0xFF;
    uint8_t cur_class = 0;
    while (at + 2 <= cfg->wTotalLength) {
        uint8_t blen = raw[at];
        uint8_t dtype = raw[at + 1];
        if (blen < 2 || at + blen > cfg->wTotalLength) {
            break;
        }
        if (dtype == 0x04 && blen >= 9) { /* interface */
            cur_if = raw[at + 2];
            cur_class = raw[at + 5];
            ESP_LOGI(TAG, "intf %u: class=%02x sub=%02x proto=%02x eps=%u alt=%u",
                     (unsigned)cur_if, (unsigned)cur_class,
                     (unsigned)raw[at + 6], (unsigned)raw[at + 7],
                     (unsigned)raw[at + 4], (unsigned)raw[at + 3]);
            if (raw[at + 3] == 0) {
                if (cur_class == USB_CLASS_COMM && if_comm == 0xFF) {
                    if_comm = cur_if;
                } else if (cur_class == USB_CLASS_CDC_DATA && if_data == 0xFF) {
                    if_data = cur_if;
                }
            }
        } else if (dtype == 0x05 && blen >= 7) { /* endpoint */
            uint8_t addr = raw[at + 2];
            uint8_t attr = raw[at + 3];
            uint16_t mps = (uint16_t)(raw[at + 4] | ((uint16_t)raw[at + 5] << 8));
            /*
             * ESP32-S3 OTG is Full-Speed only, but this GD32-CDC_ACM tracker
             * declares HS bulk MPS 512 and actually emits >64-byte single
             * packets on FS (DWC reports babble/OVERFLOW on a 64-byte MPS).
             * We raise bulk-IN MPS to 120 (fits in the 128-byte RX FIFO
             * limit below; HCCHAR MPS >= 128 wedges this DWC core in FS mode)
             * and keep bulk-OUT at 64 (nptx FIFO limit).
             */
            if ((attr & 0x03) == 0x02) {
                uint16_t want = (addr & 0x80) ? 120 : 64;
                if (mps > want) {
                    ESP_LOGI(TAG, "set ep %02x mps %u -> %u (FS host)",
                             (unsigned)addr, (unsigned)mps, (unsigned)want);
                    mps = want;
                    rw[at + 4] = (uint8_t)(want & 0xFF);
                    rw[at + 5] = (uint8_t)(want >> 8);
                }
            }
            ESP_LOGI(TAG, "  ep on intf %u: addr=%02x attr=%02x mps=%u",
                     (unsigned)cur_if, (unsigned)addr, (unsigned)attr,
                     (unsigned)mps);
            if (cur_if == if_data && (attr & 0x03) == 0x02) { /* bulk */
                if (addr & 0x80) {
                    ep_in = addr;
                    mps_in = mps;
                } else {
                    ep_out = addr;
                }
            }
        }
        at += blen;
    }
    if (if_comm == 0xFF || if_data == 0xFF || !ep_in || !ep_out || !mps_in) {
        ESP_LOGE(TAG, "Vega CDC-ACM interfaces/endpoints not found (comm=%u data=%u in=%u out=%u mps=%u)",
                 (unsigned)if_comm, (unsigned)if_data, (unsigned)ep_in,
                 (unsigned)ep_out, (unsigned)mps_in);
        usb_host_device_close(s_client, dev);
        return ESP_ERR_NOT_FOUND;
    }

    err = usb_host_interface_claim(s_client, dev, if_comm, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "claim comm iface %u failed: %s", if_comm, esp_err_to_name(err));
        usb_host_device_close(s_client, dev);
        return err;
    }
    if (if_data != if_comm) {
        err = usb_host_interface_claim(s_client, dev, if_data, 0);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "claim data iface %u failed: %s", if_data, esp_err_to_name(err));
            usb_host_interface_release(s_client, dev, if_comm);
            usb_host_device_close(s_client, dev);
            return err;
        }
    }

    if (usb_host_transfer_alloc(TX_BUF_SIZE, 0, &s_tx_transfer) != ESP_OK ||
        usb_host_transfer_alloc(64, 0, &s_ctrl_transfer) != ESP_OK) {
        ESP_LOGE(TAG, "transfer alloc failed");
        if (s_tx_transfer) { usb_host_transfer_free(s_tx_transfer); s_tx_transfer = NULL; }
        if (s_ctrl_transfer) { usb_host_transfer_free(s_ctrl_transfer); s_ctrl_transfer = NULL; }
        if (if_data != if_comm) usb_host_interface_release(s_client, dev, if_data);
        usb_host_interface_release(s_client, dev, if_comm);
        usb_host_device_close(s_client, dev);
        return ESP_ERR_NO_MEM;
    }

    s_if_comm = if_comm;
    s_if_data = if_data;
    s_ep_in = ep_in;
    s_ep_out = ep_out;
    s_mps_in = mps_in;

    xStreamBufferReset(s_rx_stream);
    xSemaphoreTake(s_rx_exited, 0);
    s_rx_stop = false;
    s_dev = dev;
    s_connected = true;

    BaseType_t ok = xTaskCreatePinnedToCore(rx_task, "vega_rx", 3072, NULL, 5, &s_rx_task, 0);
    if (ok != pdTRUE) {
        s_connected = false;
        s_dev = NULL;
        s_rx_task = NULL;
        usb_host_transfer_free(s_tx_transfer); s_tx_transfer = NULL;
        usb_host_transfer_free(s_ctrl_transfer); s_ctrl_transfer = NULL;
        if (if_data != if_comm) usb_host_interface_release(s_client, dev, if_data);
        usb_host_interface_release(s_client, dev, if_comm);
        usb_host_device_close(s_client, dev);
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "Vega opened: comm=%u data=%u ep_in=0x%02x ep_out=0x%02x mps=%u",
             if_comm, if_data, ep_in, ep_out, mps_in);
    return ESP_OK;
}

void vega_usb_cdc_close(void)
{
    if (!s_dev) {
        s_connected = false;
        return;
    }
    usb_device_handle_t dev = s_dev;
    s_connected = false;
    s_rx_stop = true;

    if (s_rx_task) {
        if (xSemaphoreTake(s_rx_exited, pdMS_TO_TICKS(2000)) != pdTRUE) {
            /* Do not release/close while RX task may still use the transfers. */
            ESP_LOGE(TAG, "RX task did not exit; leaving USB handle open");
            return;
        }
        s_rx_task = NULL;
    }

    if (s_tx_transfer) { usb_host_transfer_free(s_tx_transfer); s_tx_transfer = NULL; }
    if (s_ctrl_transfer) { usb_host_transfer_free(s_ctrl_transfer); s_ctrl_transfer = NULL; }

    if (s_if_data != 0xFF) {
        usb_host_interface_release(s_client, dev, s_if_data);
    }
    if (s_if_comm != 0xFF && s_if_comm != s_if_data) {
        usb_host_interface_release(s_client, dev, s_if_comm);
    }
    usb_host_device_close(s_client, dev);
    s_if_comm = 0xFF;
    s_if_data = 0xFF;
    s_dev = NULL;
    xStreamBufferReset(s_rx_stream);
}

static esp_err_t ctrl_request_locked(uint8_t bm_request_type, uint8_t request, uint16_t value,
                                     uint16_t index, const uint8_t *data, uint16_t length)
{
    if (!s_connected || !s_ctrl_transfer || !s_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    usb_transfer_t *t = s_ctrl_transfer;
    usb_setup_packet_t *setup = (usb_setup_packet_t *)t->data_buffer;
    setup->bmRequestType = bm_request_type;
    setup->bRequest = request;
    setup->wValue = value;
    setup->wIndex = index;
    setup->wLength = length;
    if (length > 0 && data) {
        memcpy(t->data_buffer + USB_SETUP_PACKET_SIZE, data, length);
    }
    t->num_bytes = (int)(USB_SETUP_PACKET_SIZE + length);
    t->device_handle = s_dev;
    t->bEndpointAddress = 0;
    t->callback = ctrl_done_cb;
    t->context = NULL;
    t->timeout_ms = 0;

    xSemaphoreTake(s_ctrl_done, 0);
    esp_err_t err = usb_host_transfer_submit_control(s_client, t);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ctrl req bm=%02x req=%02x submit failed: %s",
                 bm_request_type, request, esp_err_to_name(err));
        return err;
    }
    /* Control transfers always complete (COMPLETED/STALL/NO_DEVICE). */
    if (xSemaphoreTake(s_ctrl_done, pdMS_TO_TICKS(1500)) != pdTRUE) {
        ESP_LOGW(TAG, "ctrl req bm=%02x req=%02x timed out", bm_request_type, request);
        return ESP_ERR_TIMEOUT;
    }
    if (t->status != USB_TRANSFER_STATUS_COMPLETED) {
        ESP_LOGW(TAG, "ctrl req bm=%02x req=%02x status=%d",
                 bm_request_type, request, (int)t->status);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t ctrl_request(uint8_t bm_request_type, uint8_t request, uint16_t value,
                              uint16_t index, const uint8_t *data, uint16_t length)
{
    if (!s_ctrl_lock) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_ctrl_lock, portMAX_DELAY);
    esp_err_t err = ctrl_request_locked(bm_request_type, request, value, index, data, length);
    xSemaphoreGive(s_ctrl_lock);
    return err;
}

esp_err_t vega_usb_cdc_set_line_coding(uint32_t baud)
{
    uint8_t data[7];
    data[0] = (uint8_t)(baud & 0xFF);
    data[1] = (uint8_t)((baud >> 8) & 0xFF);
    data[2] = (uint8_t)((baud >> 16) & 0xFF);
    data[3] = (uint8_t)((baud >> 24) & 0xFF);
    data[4] = 0; /* 1 stop bit */
    data[5] = 0; /* no parity */
    data[6] = 8; /* 8 data bits */
    return ctrl_request(USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                            USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                        0x20 /* SET_LINE_CODING */, 0, s_if_comm, data, sizeof(data));
}

esp_err_t vega_usb_cdc_set_dtr_rts(bool dtr, bool rts)
{
    uint16_t value = (dtr ? 0x0001 : 0) | (rts ? 0x0002 : 0);
    return ctrl_request(USB_BM_REQUEST_TYPE_DIR_OUT | USB_BM_REQUEST_TYPE_TYPE_CLASS |
                            USB_BM_REQUEST_TYPE_RECIP_INTERFACE,
                        0x22 /* SET_CONTROL_LINE_STATE */, value, s_if_comm, NULL, 0);
}

int vega_usb_cdc_write(const uint8_t *data, size_t len, uint32_t timeout_ms)
{
    if (!s_connected || !s_tx_transfer || !s_dev || !data || len == 0) {
        return -1;
    }
    usb_transfer_t *t = s_tx_transfer;
    if (len > t->data_buffer_size) {
        return -1;
    }
    memcpy(t->data_buffer, data, len);
    t->num_bytes = (int)len;
    t->actual_num_bytes = 0;
    t->device_handle = s_dev;
    t->bEndpointAddress = s_ep_out;
    t->callback = io_done_cb;
    t->context = NULL;
    t->timeout_ms = 0;

    xSemaphoreTake(s_io_done, 0);
    esp_err_t err = usb_host_transfer_submit(t);
    if (err != ESP_OK) {
        return -1;
    }
    if (xSemaphoreTake(s_io_done, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        usb_host_endpoint_halt(s_dev, s_ep_out);
        usb_host_endpoint_flush(s_dev, s_ep_out);
        if (xSemaphoreTake(s_io_done, pdMS_TO_TICKS(300)) == pdTRUE) {
            usb_host_endpoint_clear(s_dev, s_ep_out);
            return -1;
        }
        return -1;
    }
    if (t->status != USB_TRANSFER_STATUS_COMPLETED ||
        t->actual_num_bytes != (int)len) {
        return -1;
    }
    return 0;
}

size_t vega_usb_cdc_read(uint8_t *buf, size_t cap, uint32_t timeout_ms)
{
    if (!s_rx_stream || !buf || cap == 0) {
        return 0;
    }
    return xStreamBufferReceive(s_rx_stream, buf, cap, pdMS_TO_TICKS(timeout_ms));
}

void vega_usb_cdc_flush_rx(void)
{
    if (s_rx_stream) {
        xStreamBufferReset(s_rx_stream);
    }
}
