#include "usb8dev.h"
#include "config.h"
#include "esp_log.h"

// Global instance
USB8DevHost usb8dev;

// -----------------------------------------------------------------------------
// Bitrate preset -> bit timing (32 MHz adapter clock)
//   bitrate = 32 MHz / (BRP * (1 + SEG1 + SEG2)), ~87.5% sample point
// -----------------------------------------------------------------------------
struct CanTiming {
    uint8_t     seg1;   // prop_seg + phase_seg1
    uint8_t     seg2;   // phase_seg2
    uint8_t     sjw;
    uint16_t    brp;
    uint32_t    kbps;
    const char* label;
};

static const CanTiming CAN_TIMINGS[BITRATE_COUNT] = {
    { 13, 2, 1, 16,  125,  "125k"  },  // 32M / (16 * 16) = 125k
    { 13, 2, 1,  8,  250,  "250k"  },  // 32M / (8  * 16) = 250k
    { 13, 2, 1,  4,  500,  "500k"  },  // 32M / (4  * 16) = 500k
    { 16, 3, 1,  2,  800,  "800k"  },  // 32M / (2  * 20) = 800k
    { 13, 2, 1,  2, 1000,  "1000k" },  // 32M / (2  * 16) = 1000k
};

uint32_t bitratePresetToKbps(BitratePreset preset) {
    return (preset < BITRATE_COUNT) ? CAN_TIMINGS[preset].kbps : 0;
}

const char* bitratePresetLabel(BitratePreset preset) {
    return (preset < BITRATE_COUNT) ? CAN_TIMINGS[preset].label : "?";
}

// Runtime CAN parameters (set via setCanParams, read by open_channel)
static BitratePreset s_bitrate_preset = BITRATE_500K;
static bool          s_listen_only    = true;

#if CONFIG_IDF_TARGET_ESP32S3 && CONFIG_USB_OTG_SUPPORTED

#include "usb/usb_host.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

static const char* TAG = "USB8DEV";

// -----------------------------------------------------------------------------
// usb_8dev protocol (see Linux drivers/net/can/usb/usb_8dev.c)
// -----------------------------------------------------------------------------
#define USB8DEV_VID             0x0483
#define USB8DEV_PID             0x1234

// Fixed bulk endpoint addresses
#define EP_DATA_IN              0x81
#define EP_DATA_OUT             0x02
#define EP_CMD_IN               0x83
#define EP_CMD_OUT              0x04

// Commands
#define CMD_RESET               1
#define CMD_OPEN                2
#define CMD_CLOSE               3
#define CMD_GET_SOFTW_HARDW_VER 12

// Command framing
#define CMD_MSG_START           0x11
#define CMD_MSG_END             0x22
#define OPT_BAUD_MANUAL         0x09

// Data framing
#define DATA_MSG_START          0x55
#define DATA_MSG_END            0xAA

#define MSG_TYPE_CAN_FRAME      0
#define MSG_TYPE_ERROR_FRAME    3

#define MSG_FLAG_EXTID          0x01
#define MSG_FLAG_RTR            0x02

// Open flags (big-endian 32-bit in the open command)
#define OPEN_FLAG_SILENT        0x01  // listen-only: never ACK / transmit
#define OPEN_FLAG_STATUS_FRAME  0x08  // report bus errors as type-3 frames

// 16-byte command message, both directions; response opt1 == 0 means success
struct __attribute__((packed)) Usb8devCmdMsg {
    uint8_t begin;
    uint8_t channel;
    uint8_t command;
    uint8_t opt1;
    uint8_t opt2;
    uint8_t data[10];
    uint8_t end;
};
static_assert(sizeof(Usb8devCmdMsg) == 16, "cmd msg must be 16 bytes");

// 21-byte received message; several are packed per bulk IN transfer
struct __attribute__((packed)) Usb8devRxMsg {
    uint8_t  begin;
    uint8_t  type;
    uint8_t  flags;
    uint32_t id;         // big-endian
    uint8_t  dlc;
    uint8_t  data[8];
    uint32_t timestamp;  // big-endian, milliseconds
    uint8_t  end;
};
static_assert(sizeof(Usb8devRxMsg) == 21, "rx msg must be 21 bytes");

// -----------------------------------------------------------------------------
// State
// -----------------------------------------------------------------------------
#define NUM_DATA_IN_XFERS  3
#define XFER_BUF_SIZE      64   // multiple of every possible bulk MPS
#define RX_QUEUE_LEN       128

static usb_host_client_handle_t s_client = NULL;
static volatile bool s_stop_lib = false, s_lib_done = false;
static volatile bool s_stop_client = false, s_client_done = false;
static usb_device_handle_t s_dev = NULL;

static volatile bool s_connected = false;
static volatile bool s_claimed = false;
static volatile bool s_opened = false;

static QueueHandle_t s_rx_queue = NULL;
static SemaphoreHandle_t s_cmd_out_done = NULL;
static SemaphoreHandle_t s_cmd_in_done = NULL;

static usb_transfer_t* s_xfer_data_in[NUM_DATA_IN_XFERS] = {};
static usb_transfer_t* s_xfer_cmd_out = NULL;
static usb_transfer_t* s_xfer_cmd_in = NULL;

static volatile uint32_t s_rx_count = 0;
static volatile uint32_t s_drop_count = 0;
static volatile uint32_t s_err_frame_count = 0;
static volatile uint32_t s_inject_count = 0;   // debug-injected, never from the bus

static char s_version[32] = "unknown";
static uint32_t s_connect_ms = 0;
static uint32_t s_last_open_attempt = 0;

static volatile bool s_reopen_requested = false;
static bool s_data_in_primed = false;  // IN transfers primed for this connection

// Diagnostic trail (written by USB tasks, read via /usb endpoint)
static char s_diag_init[48] = "begin() not called";
static char s_diag_last_dev[64] = "none seen";
static volatile uint32_t s_evt_new_dev = 0;
static volatile uint32_t s_evt_dev_gone = 0;

// -----------------------------------------------------------------------------
// Transfer callbacks (run in the USB client task)
// -----------------------------------------------------------------------------
static void data_in_callback(usb_transfer_t* xfer) {
    if (xfer->status == USB_TRANSFER_STATUS_COMPLETED) {
        int pos = 0;
        while (pos + (int)sizeof(Usb8devRxMsg) <= xfer->actual_num_bytes) {
            const Usb8devRxMsg* msg = (const Usb8devRxMsg*)(xfer->data_buffer + pos);
            pos += sizeof(Usb8devRxMsg);

            if (msg->begin != DATA_MSG_START || msg->end != DATA_MSG_END) {
                continue;
            }

            if (msg->type == MSG_TYPE_CAN_FRAME) {
                CANFrame frame = {};
                frame.id = __builtin_bswap32(msg->id);
                frame.dlc = msg->dlc <= 8 ? msg->dlc : 8;
                frame.extended = msg->flags & MSG_FLAG_EXTID;
                frame.rtr = msg->flags & MSG_FLAG_RTR;
                memcpy(frame.data, msg->data, 8);
                frame.timestamp = __builtin_bswap32(msg->timestamp);
                frame.valid = true;

                if (xQueueSend(s_rx_queue, &frame, 0) == pdTRUE) {
                    s_rx_count++;
                } else {
                    s_drop_count++;
                }
            } else if (msg->type == MSG_TYPE_ERROR_FRAME) {
                s_err_frame_count++;
            }
        }
    }

    // Keep the IN pipe primed while the device is present
    if (s_connected && s_claimed) {
        xfer->num_bytes = XFER_BUF_SIZE;
        usb_host_transfer_submit(xfer);
    }
}

static void cmd_out_callback(usb_transfer_t* xfer) {
    xSemaphoreGive(s_cmd_out_done);
}

static void cmd_in_callback(usb_transfer_t* xfer) {
    xSemaphoreGive(s_cmd_in_done);
}

// -----------------------------------------------------------------------------
// Synchronous command exchange (must NOT run in the USB client task: it waits
// on callbacks that the client task dispatches)
// -----------------------------------------------------------------------------
static bool send_cmd(uint8_t command, uint8_t opt1, const uint8_t* data10,
                     Usb8devCmdMsg* response) {
    if (!s_connected || !s_dev) return false;

    Usb8devCmdMsg* out = (Usb8devCmdMsg*)s_xfer_cmd_out->data_buffer;
    memset(out, 0, sizeof(*out));
    out->begin = CMD_MSG_START;
    out->end = CMD_MSG_END;
    out->command = command;
    out->opt1 = opt1;
    if (data10) {
        memcpy(out->data, data10, sizeof(out->data));
    }

    // Drain any stale completions
    xSemaphoreTake(s_cmd_out_done, 0);
    xSemaphoreTake(s_cmd_in_done, 0);

    s_xfer_cmd_out->device_handle = s_dev;
    s_xfer_cmd_out->num_bytes = sizeof(Usb8devCmdMsg);
    if (usb_host_transfer_submit(s_xfer_cmd_out) != ESP_OK) return false;
    if (xSemaphoreTake(s_cmd_out_done, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
    if (s_xfer_cmd_out->status != USB_TRANSFER_STATUS_COMPLETED) return false;

    s_xfer_cmd_in->device_handle = s_dev;
    s_xfer_cmd_in->num_bytes = XFER_BUF_SIZE;
    if (usb_host_transfer_submit(s_xfer_cmd_in) != ESP_OK) return false;
    if (xSemaphoreTake(s_cmd_in_done, pdMS_TO_TICKS(1000)) != pdTRUE) return false;
    if (s_xfer_cmd_in->status != USB_TRANSFER_STATUS_COMPLETED) return false;

    if (s_xfer_cmd_in->actual_num_bytes < (int)sizeof(Usb8devCmdMsg)) return false;
    const Usb8devCmdMsg* in = (const Usb8devCmdMsg*)s_xfer_cmd_in->data_buffer;
    if (in->begin != CMD_MSG_START || in->end != CMD_MSG_END || in->opt1 != 0) {
        ESP_LOGW(TAG, "Command %d failed (opt1=%d)", command, in->opt1);
        return false;
    }

    if (response) {
        memcpy(response, in, sizeof(*response));
    }
    return true;
}

// -----------------------------------------------------------------------------
// Open sequence: version query, prime RX transfers, open CAN channel
// -----------------------------------------------------------------------------
static bool open_channel() {
    Usb8devCmdMsg resp;
    if (send_cmd(CMD_GET_SOFTW_HARDW_VER, 0, NULL, &resp)) {
        snprintf(s_version, sizeof(s_version), "fw %u.%u hw %u.%u",
                 resp.data[0], resp.data[1], resp.data[2], resp.data[3]);
        ESP_LOGI(TAG, "USB2CAN version: %s", s_version);
    }

    // Prime the data IN pipe once per connection so no frames are missed. On a
    // reopen the transfers are still primed (CAN data just paused), so we must
    // not resubmit them.
    if (!s_data_in_primed) {
        for (int i = 0; i < NUM_DATA_IN_XFERS; i++) {
            s_xfer_data_in[i]->device_handle = s_dev;
            s_xfer_data_in[i]->num_bytes = XFER_BUF_SIZE;
            esp_err_t err = usb_host_transfer_submit(s_xfer_data_in[i]);
            if (err != ESP_OK && err != ESP_ERR_NOT_FINISHED) {
                ESP_LOGE(TAG, "data IN submit failed: %s", esp_err_to_name(err));
                return false;
            }
        }
        s_data_in_primed = true;
    }

    const CanTiming& t = CAN_TIMINGS[s_bitrate_preset < BITRATE_COUNT
                                     ? s_bitrate_preset : BITRATE_500K];

    uint32_t flags = OPEN_FLAG_STATUS_FRAME;
    if (s_listen_only) {
        flags |= OPEN_FLAG_SILENT;
    }

    uint8_t d[10] = {};
    d[0] = t.seg1;
    d[1] = t.seg2;
    d[2] = t.sjw;
    d[3] = (t.brp >> 8) & 0xFF;   // BRP, big-endian 16-bit
    d[4] = t.brp & 0xFF;
    d[5] = (flags >> 24) & 0xFF;  // flags, big-endian 32-bit
    d[6] = (flags >> 16) & 0xFF;
    d[7] = (flags >> 8) & 0xFF;
    d[8] = flags & 0xFF;

    if (!send_cmd(CMD_OPEN, OPT_BAUD_MANUAL, d, NULL)) {
        ESP_LOGE(TAG, "CAN open command failed");
        return false;
    }

    ESP_LOGI(TAG, "CAN channel open at %s%s", t.label,
             (flags & OPEN_FLAG_SILENT) ? " (listen-only)" : "");
    return true;
}

// -----------------------------------------------------------------------------
// USB Host client event callback (runs in the USB client task)
// -----------------------------------------------------------------------------
static void client_event_callback(const usb_host_client_event_msg_t* msg, void* arg) {
    switch (msg->event) {
        case USB_HOST_CLIENT_EVENT_NEW_DEV: {
            s_evt_new_dev = s_evt_new_dev + 1;
            if (s_dev) break;  // single-device bridge

            if (usb_host_device_open(s_client, msg->new_dev.address, &s_dev) != ESP_OK) {
                ESP_LOGE(TAG, "device open failed");
                snprintf(s_diag_last_dev, sizeof(s_diag_last_dev),
                         "addr %d: open failed", msg->new_dev.address);
                s_dev = NULL;
                break;
            }

            const usb_device_desc_t* desc = NULL;
            if (usb_host_get_device_descriptor(s_dev, &desc) != ESP_OK ||
                desc->idVendor != USB8DEV_VID || desc->idProduct != USB8DEV_PID) {
                ESP_LOGW(TAG, "ignoring device %04x:%04x (not USB2CAN)",
                         desc ? desc->idVendor : 0, desc ? desc->idProduct : 0);
                snprintf(s_diag_last_dev, sizeof(s_diag_last_dev),
                         "addr %d: ignored %04x:%04x", msg->new_dev.address,
                         desc ? desc->idVendor : 0, desc ? desc->idProduct : 0);
                usb_host_device_close(s_client, s_dev);
                s_dev = NULL;
                break;
            }

            esp_err_t claim_err = usb_host_interface_claim(s_client, s_dev, 0, 0);
            if (claim_err != ESP_OK) {
                ESP_LOGE(TAG, "interface claim failed");
                snprintf(s_diag_last_dev, sizeof(s_diag_last_dev),
                         "addr %d: USB2CAN claim failed (%s)",
                         msg->new_dev.address, esp_err_to_name(claim_err));
                usb_host_device_close(s_client, s_dev);
                s_dev = NULL;
                break;
            }
            snprintf(s_diag_last_dev, sizeof(s_diag_last_dev),
                     "addr %d: USB2CAN claimed", msg->new_dev.address);

            s_claimed = true;
            s_connect_ms = millis();
            s_last_open_attempt = 0;
            s_data_in_primed = false;
            s_connected = true;
            ESP_LOGI(TAG, "USB2CAN connected (addr %d)", msg->new_dev.address);
            break;
        }

        case USB_HOST_CLIENT_EVENT_DEV_GONE:
            s_evt_dev_gone = s_evt_dev_gone + 1;
            ESP_LOGI(TAG, "USB2CAN disconnected");
            s_opened = false;
            s_connected = false;
            s_data_in_primed = false;
            s_reopen_requested = false;
            if (s_dev) {
                if (s_claimed) {
                    usb_host_interface_release(s_client, s_dev, 0);
                    s_claimed = false;
                }
                usb_host_device_close(s_client, s_dev);
                s_dev = NULL;
            }
            break;

        default:
            break;
    }
}

// -----------------------------------------------------------------------------
// USB Host library / client tasks
// -----------------------------------------------------------------------------
// Both loop until end() sets the stop flag and unblocks them.
static void usb_host_lib_task(void* arg) {
    while (!s_stop_lib) {
        uint32_t event_flags;
        usb_host_lib_handle_events(portMAX_DELAY, &event_flags);
    }
    s_lib_done = true;
    vTaskDelete(NULL);
}

static void usb_host_client_task(void* arg) {
    while (!s_stop_client) {
        usb_host_client_handle_events(s_client, portMAX_DELAY);
    }
    s_client_done = true;
    vTaskDelete(NULL);
}

// -----------------------------------------------------------------------------
// Public interface
// -----------------------------------------------------------------------------
bool USB8DevHost::begin() {
    s_rx_queue = xQueueCreate(RX_QUEUE_LEN, sizeof(CANFrame));
    s_cmd_out_done = xSemaphoreCreateBinary();
    s_cmd_in_done = xSemaphoreCreateBinary();
    if (!s_rx_queue || !s_cmd_out_done || !s_cmd_in_done) {
        return false;
    }

    const usb_host_config_t host_config = {
        .skip_phy_setup = false,
        .intr_flags = ESP_INTR_FLAG_LEVEL1,
    };
    esp_err_t err = usb_host_install(&host_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "USB host install failed: %s", esp_err_to_name(err));
        snprintf(s_diag_init, sizeof(s_diag_init), "install FAILED: %s",
                 esp_err_to_name(err));
        return false;
    }

    xTaskCreate(usb_host_lib_task, "usb_host_lib", 4096, NULL, 2, NULL);

    const usb_host_client_config_t client_config = {
        .is_synchronous = false,
        .max_num_event_msg = 5,
        .async = {
            .client_event_callback = client_event_callback,
            .callback_arg = NULL,
        }
    };
    err = usb_host_client_register(&client_config, &s_client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "client register failed: %s", esp_err_to_name(err));
        snprintf(s_diag_init, sizeof(s_diag_init), "client register FAILED: %s",
                 esp_err_to_name(err));
        return false;
    }
    snprintf(s_diag_init, sizeof(s_diag_init), "install OK, client OK");

    xTaskCreate(usb_host_client_task, "usb_client", 4096, NULL, 2, NULL);

    // Pre-allocate all transfers; device handles are filled in on connect
    for (int i = 0; i < NUM_DATA_IN_XFERS; i++) {
        if (usb_host_transfer_alloc(XFER_BUF_SIZE, 0, &s_xfer_data_in[i]) != ESP_OK) {
            return false;
        }
        s_xfer_data_in[i]->bEndpointAddress = EP_DATA_IN;
        s_xfer_data_in[i]->callback = data_in_callback;
    }
    if (usb_host_transfer_alloc(XFER_BUF_SIZE, 0, &s_xfer_cmd_out) != ESP_OK) return false;
    s_xfer_cmd_out->bEndpointAddress = EP_CMD_OUT;
    s_xfer_cmd_out->callback = cmd_out_callback;

    if (usb_host_transfer_alloc(XFER_BUF_SIZE, 0, &s_xfer_cmd_in) != ESP_OK) return false;
    s_xfer_cmd_in->bEndpointAddress = EP_CMD_IN;
    s_xfer_cmd_in->callback = cmd_in_callback;

    ESP_LOGI(TAG, "USB host ready - waiting for USB2CAN adapter");
    return true;
}

// Teardown order required by usb_host_uninstall(): client task stopped, device
// closed, transfers freed, client deregistered, devices freed, lib task
// stopped, then uninstall (which also deletes the PHY: skip_phy_setup=false).
// ponytail: bounded busy-waits on the task flags; a hung task means a reboot.
static bool wait_flag(volatile bool& f) {
    for (uint32_t t0 = millis(); !f; delay(1)) {
        if (millis() - t0 > 1000) return false;
    }
    return true;
}

bool USB8DevHost::end() {
    if (!s_client) return false;
    s_stop_client = true;
    usb_host_client_unblock(s_client);
    if (!wait_flag(s_client_done)) return false;

    if (s_dev) {   // device slipped in after the zero-count check
        if (s_claimed) usb_host_interface_release(s_client, s_dev, 0);
        usb_host_device_close(s_client, s_dev);
        s_dev = NULL;
    }
    s_opened = s_connected = s_claimed = false;
    for (int i = 0; i < NUM_DATA_IN_XFERS; i++) {
        usb_host_transfer_free(s_xfer_data_in[i]);
        s_xfer_data_in[i] = NULL;
    }
    usb_host_transfer_free(s_xfer_cmd_out);
    usb_host_transfer_free(s_xfer_cmd_in);
    s_xfer_cmd_out = s_xfer_cmd_in = NULL;
    usb_host_client_deregister(s_client);
    s_client = NULL;

    // Lib task is still running here, so it can process the frees.
    if (usb_host_device_free_all() == ESP_ERR_NOT_FINISHED) delay(300);
    s_stop_lib = true;
    usb_host_lib_unblock();
    if (!wait_flag(s_lib_done)) return false;

    esp_err_t err = usb_host_uninstall();
    snprintf(s_diag_init, sizeof(s_diag_init), "host ended: %s", esp_err_to_name(err));
    ESP_LOGI(TAG, "USB host uninstalled: %s", esp_err_to_name(err));
    return err == ESP_OK;
}

int USB8DevHost::deviceCount() {
    if (!s_client) return -1;
    uint8_t addrs[8];
    int n = 0;
    if (usb_host_device_addr_list_fill(sizeof(addrs), addrs, &n) != ESP_OK) return -1;
    return n;
}

void USB8DevHost::task() {
    // Runtime reopen (e.g. after changing bitrate/listen-only). Close the open
    // channel, then fall through to the open logic below with the new timing.
    if (s_reopen_requested && s_connected && s_claimed) {
        s_reopen_requested = false;
        if (s_opened) {
            send_cmd(CMD_CLOSE, 0, NULL, NULL);  // 16-byte close, params zero
            s_opened = false;
        }
        s_last_open_attempt = 0;  // allow an immediate reopen below
    }

    if (s_connected && s_claimed && !s_opened) {
        uint32_t now = millis();
        // Give enumeration a moment to settle, retry failed opens every 2s
        if (now - s_connect_ms > 300 &&
            (s_last_open_attempt == 0 || now - s_last_open_attempt > 2000)) {
            s_last_open_attempt = now;
            if (open_channel()) {
                s_opened = true;
            }
        }
    }
}

void USB8DevHost::setCanParams(BitratePreset preset, bool listenOnly) {
    s_bitrate_preset = (preset < BITRATE_COUNT) ? preset : BITRATE_500K;
    s_listen_only = listenOnly;
}

void USB8DevHost::requestReopen() { s_reopen_requested = true; }

BitratePreset USB8DevHost::getBitratePreset() { return s_bitrate_preset; }
bool USB8DevHost::isListenOnly() { return s_listen_only; }

bool USB8DevHost::isConnected() { return s_connected; }
bool USB8DevHost::isOpened() { return s_opened; }

bool USB8DevHost::receiveFrame(CANFrame& frame) {
    return xQueueReceive(s_rx_queue, &frame, 0) == pdTRUE;
}

bool USB8DevHost::injectFrame(const CANFrame& frame) {
    if (!s_rx_queue) return false;                  // begin() has not run
    // Deliberately NOT s_rx_count: /usb rx= must keep meaning "frames the car
    // actually sent", which is the signal the ignition-on playtest checks.
    if (xQueueSend(s_rx_queue, &frame, 0) != pdTRUE) return false;
    s_inject_count++;
    return true;
}

uint32_t USB8DevHost::getInjectCount() { return s_inject_count; }

uint32_t USB8DevHost::getRxCount() { return s_rx_count; }
uint32_t USB8DevHost::getDropCount() { return s_drop_count; }
uint32_t USB8DevHost::getErrorFrameCount() { return s_err_frame_count; }
const char* USB8DevHost::getVersionString() { return s_version; }

String USB8DevHost::getStatusString() {
    String status = "[USB] ";
    if (s_opened) {
        status += "CAN open (";
        status += s_version;
        status += ")";
    } else if (s_connected) {
        status += "Connected, opening CAN...";
    } else {
        status += "Waiting for USB2CAN...";
    }
    return status;
}

String USB8DevHost::getDiagString() {
    usb_host_lib_info_t info = {};
    usb_host_lib_info(&info);

    char buf[384];
    snprintf(buf, sizeof(buf),
             "init: %s\n"
             "lib: devices=%d clients=%d\n"
             "events: new_dev=%lu dev_gone=%lu\n"
             "last device: %s\n"
             "state: connected=%d claimed=%d opened=%d\n"
             "frames: rx=%lu dropped=%lu err=%lu\n"
             "injected=%lu\n"
             "version: %s\n",
             s_diag_init,
             info.num_devices, info.num_clients,
             (unsigned long)s_evt_new_dev, (unsigned long)s_evt_dev_gone,
             s_diag_last_dev,
             (int)s_connected, (int)s_claimed, (int)s_opened,
             (unsigned long)s_rx_count, (unsigned long)s_drop_count,
             (unsigned long)s_err_frame_count,
             (unsigned long)s_inject_count,
             s_version);
    return String(buf);
}

#else  // !ESP32-S3

bool USB8DevHost::begin() {
    Serial.println("[USB] USB Host not supported on this platform");
    return false;
}
bool USB8DevHost::end() { return false; }
int USB8DevHost::deviceCount() { return -1; }
void USB8DevHost::task() {}
void USB8DevHost::setCanParams(BitratePreset preset, bool listenOnly) {
    s_bitrate_preset = (preset < BITRATE_COUNT) ? preset : BITRATE_500K;
    s_listen_only = listenOnly;
}
void USB8DevHost::requestReopen() {}
BitratePreset USB8DevHost::getBitratePreset() { return s_bitrate_preset; }
bool USB8DevHost::isListenOnly() { return s_listen_only; }
bool USB8DevHost::isConnected() { return false; }
bool USB8DevHost::isOpened() { return false; }
bool USB8DevHost::receiveFrame(CANFrame& frame) { return false; }
bool USB8DevHost::injectFrame(const CANFrame& frame) { (void)frame; return false; }
uint32_t USB8DevHost::getInjectCount() { return 0; }
uint32_t USB8DevHost::getRxCount() { return 0; }
uint32_t USB8DevHost::getDropCount() { return 0; }
uint32_t USB8DevHost::getErrorFrameCount() { return 0; }
const char* USB8DevHost::getVersionString() { return "n/a"; }
String USB8DevHost::getStatusString() { return "[USB] Not supported"; }
String USB8DevHost::getDiagString() { return "USB host not supported"; }

#endif  // CONFIG_IDF_TARGET_ESP32S3
