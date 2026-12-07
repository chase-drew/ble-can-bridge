#include "usb_net.h"
#include <Arduino.h>
#include "config.h"
#include <Network.h>
#include "USB.h"
#include "esp32-hal-tinyusb.h"
#include "tusb.h"
#include "device/usbd_pvt.h"   // usbd_defer_func: run code in the TinyUSB task
#include "esp_netif.h"
#include "dhcpserver/dhcpserver.h"
#include "esp_mac.h"
#include "freertos/queue.h"
#include "freertos/timers.h"

static esp_netif_t* s_netif = NULL;
static QueueHandle_t s_txq = NULL;
static bool s_active = false;
static char s_host_mac_str[13];   // MAC the *computer* uses for its side

bool usbNetActive() { return s_active; }

// ---- USB descriptor (Arduino core's custom-interface hook) -----------------
static uint16_t load_ncm_descriptor(uint8_t* dst, uint8_t* itf) {
    uint8_t str_name = tinyusb_add_string_descriptor("CAN Bridge Network");
    uint8_t str_mac  = tinyusb_add_string_descriptor(s_host_mac_str);
    uint8_t ep_data  = tinyusb_get_free_duplex_endpoint();
    uint8_t ep_notif = tinyusb_get_free_in_endpoint();
    TU_VERIFY(ep_data && ep_notif);
    uint8_t d[TUD_CDC_NCM_DESC_LEN] = {
        TUD_CDC_NCM_DESCRIPTOR(*itf, str_name, str_mac, (uint8_t)(0x80 | ep_notif), 64,
                               ep_data, (uint8_t)(0x80 | ep_data), 64, CFG_TUD_NET_MTU, 50, 0)
    };
    *itf += 2;  // control + data interface
    memcpy(dst, d, sizeof(d));
    return sizeof(d);
}

// ---- TX: lwIP (tcpip task) -> queue -> TinyUSB task ------------------------
// TinyUSB is not thread-safe, so tud_network_* only ever runs in its own task
// (same pattern as esp_tinyusb's tinyusb_net.c).
struct Pkt { uint16_t len; uint8_t data[]; };

static void tx_pump(void*) {
    Pkt* p;
    while (xQueuePeek(s_txq, &p, 0) == pdTRUE && tud_network_can_xmit(p->len)) {
        xQueueReceive(s_txq, &p, 0);
        tud_network_xmit(p, p->len);          // ownership -> tud_network_xmit_cb
    }
}

extern "C" uint16_t tud_network_xmit_cb(uint8_t* dst, void* ref, uint16_t) {
    Pkt* p = (Pkt*)ref;
    uint16_t n = p->len;
    memcpy(dst, p->data, n);
    free(p);
    return n;
}

static esp_err_t netif_transmit(void*, void* buf, size_t len) {
    if (len > CFG_TUD_NET_MTU || !tud_ready()) return ESP_OK;   // drop
    Pkt* p = (Pkt*)malloc(sizeof(Pkt) + len);
    if (!p) return ESP_ERR_NO_MEM;
    p->len = len;
    memcpy(p->data, buf, len);
    if (xQueueSend(s_txq, &p, 0) != pdTRUE) { free(p); return ESP_OK; }  // full: drop, TCP retransmits
    usbd_defer_func(tx_pump, NULL, false);
    return ESP_OK;
}

// NCM holds one IN NTB in flight; nothing tells us when it frees up, so a
// cheap timer re-kicks the pump while packets are waiting.
// ponytail: 2 ms poll; hook the IN-complete path if throughput ever matters.
static void tx_kick(TimerHandle_t) {
    if (uxQueueMessagesWaiting(s_txq) && tud_ready()) usbd_defer_func(tx_pump, NULL, false);
}

// ---- RX: TinyUSB task -> lwIP ---------------------------------------------
extern "C" bool tud_network_recv_cb(const uint8_t* src, uint16_t size) {
    if (s_netif && size) {
        void* b = malloc(size);
        if (b) {
            memcpy(b, src, size);
            esp_netif_receive(s_netif, b, size, NULL);   // netif owns b (frees via netif_free_rx)
        }
    }
    tud_network_recv_renew();
    return true;
}

static void netif_free_rx(void*, void* buf) { free(buf); }

// ---- bring-up --------------------------------------------------------------
bool usbNetBegin() {
    Network.begin();   // esp_netif_init + default event loop (idempotent; WiFi already did it)
    s_txq = xQueueCreate(16, sizeof(Pkt*));
    TimerHandle_t kick = xTimerCreate("ncm_tx", pdMS_TO_TICKS(2), pdTRUE, NULL, tx_kick);
    if (!s_txq || !kick) return false;

    // Locally administered MACs from the chip's base MAC: device side ...:01, computer side ...:02
    uint8_t mac[6];
    esp_efuse_mac_get_default(mac);
    mac[0] = 0x02; mac[5] = 0x01;
    snprintf(s_host_mac_str, sizeof(s_host_mac_str), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], 0x02);

    static esp_netif_ip_info_t ip = {};
    ip.ip.addr      = esp_ip4addr_aton(USBNET_IP);
    ip.netmask.addr = ESP_IP4TOADDR(255, 255, 255, 0);
    ip.gw.addr      = 0;   // no gateway: never become the computer's default route
    esp_netif_inherent_config_t base = {};
    base.flags = (esp_netif_flags_t)(ESP_NETIF_DHCP_SERVER | ESP_NETIF_FLAG_AUTOUP);
    memcpy(base.mac, mac, 6);
    base.ip_info = &ip;
    base.if_key = "USB_NCM";
    base.if_desc = "usb";
    base.route_prio = 5;    // below WiFi STA (100) / AP (10)
    esp_netif_driver_ifconfig_t drv = {};
    drv.handle = (void*)1;  // non-NULL; unused
    drv.transmit = netif_transmit;
    drv.driver_free_rx_buffer = netif_free_rx;
    esp_netif_config_t cfg = { .base = &base, .driver = &drv, .stack = ESP_NETIF_NETSTACK_DEFAULT_ETH };
    s_netif = esp_netif_new(&cfg);
    if (!s_netif) return false;

    // DHCP: offer an address only -- no router, no DNS -- so the computer keeps
    // its real internet connection.
    esp_netif_dhcps_stop(s_netif);
    dhcps_offer_t offer = 0;
    esp_netif_dhcps_option(s_netif, ESP_NETIF_OP_SET, ESP_NETIF_ROUTER_SOLICITATION_ADDRESS, &offer, sizeof(offer));
    esp_netif_dhcps_option(s_netif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER, &offer, sizeof(offer));

    esp_netif_action_start(s_netif, NULL, 0, NULL);       // starts DHCP server
    esp_netif_action_connected(s_netif, NULL, 0, NULL);   // link up

    xTimerStart(kick, 0);

    // Own VID/PID so Windows does not reuse a cached driver binding for the
    // Arduino 2341:0070 composite (CDC+DFU).
    // ponytail: Espressif test VID/PID placeholder, fine for personal use;
    // get a real PID (Espressif PID program / pid.codes) before distributing.
    USB.VID(0x303A);
    USB.PID(0x4011);
    USB.productName("CAN Bridge (USB network)");
    if (tinyusb_enable_interface(USB_INTERFACE_CUSTOM, TUD_CDC_NCM_DESC_LEN, load_ncm_descriptor) != ESP_OK) return false;
    s_active = USB.begin();
    return s_active;
}
