// USB HS host lifecycle for the Tanmatsu USB-A port.
// Uses only the USB-OTG 2.0 HS controller (peripheral_map BIT(0)); the USB-Serial-JTAG
// console on the USB-C connector stays untouched.
#include "usbhs.h"

#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "usb/usb_host.h"

static const char* TAG = "usbhs";

static usb_host_client_handle_t s_client = NULL;
static usbhs_device_cb_t        s_dev_cb = NULL;
static QueueHandle_t            s_evt_q  = NULL;
static bool                     s_installed = false;

struct dev_evt {
    bool                 attached;
    bool                 removed;   // DEV_REMOVED (not open/claimed) vs DEV_GONE
    uint8_t              addr;
    usb_device_handle_t  hdl;  // valid on DEV_GONE
};

static void client_event_cb(const usb_host_client_event_msg_t* msg, void* arg) {
    (void) arg;
    struct dev_evt ev = {0};
    if (msg->event == USB_HOST_CLIENT_EVENT_NEW_DEV) {
        ev.attached = true;
        ev.addr     = msg->new_dev.address;
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_GONE) {
        ev.attached = false;
        ev.hdl      = msg->dev_gone.dev_hdl;
    } else if (msg->event == USB_HOST_CLIENT_EVENT_DEV_REMOVED) {
        // Device unplugged while no client had it open: no handle involved.
        ev.attached = false;
        ev.removed  = true;
        ev.addr     = msg->dev_removed.address;
    } else {
        return;
    }
    if (xQueueSend(s_evt_q, &ev, 0) != pdTRUE) {
        ESP_LOGW(TAG, "device event queue full");
    }
}

// Library events and client events each get their own task, blocking without
// a timeout. (Alternating both calls with a timeout in one task delays every
// transfer completion callback by up to that timeout.)
static void lib_task(void* arg) {
    (void) arg;
    while (true) {
        uint32_t lib_flags = 0;
        usb_host_lib_handle_events(portMAX_DELAY, &lib_flags);
    }
}

static void client_task(void* arg) {
    (void) arg;
    while (true) {
        usb_host_client_handle_events(s_client, portMAX_DELAY);
    }
}

static const char* speed_name(usb_speed_t speed) {
    switch (speed) {
        case USB_SPEED_LOW:
            return "low";
        case USB_SPEED_FULL:
            return "full";
        case USB_SPEED_HIGH:
            return "high";
        default:
            return "?";
    }
}

// Log what attached to the port (descriptors are cached by the library, no transfers needed).
static void log_new_device(uint8_t addr) {
    usb_device_handle_t dev = NULL;
    if (usb_host_device_open(s_client, addr, &dev) != ESP_OK) {
        ESP_LOGW(TAG, "device %d: could not open for descriptor read", addr);
        return;
    }
    usb_device_info_t info = {0};
    usb_host_device_info(dev, &info);
    const usb_device_desc_t* dd = NULL;
    usb_host_get_device_descriptor(dev, &dd);
    if (dd) {
        ESP_LOGI(TAG, "device %d attached: %04x:%04x class=%02x/%02x/%02x speed=%s", addr, dd->idVendor, dd->idProduct,
                 dd->bDeviceClass, dd->bDeviceSubClass, dd->bDeviceProtocol, speed_name(info.speed));
    } else {
        ESP_LOGI(TAG, "device %d attached (no device descriptor)", addr);
    }
    const usb_config_desc_t* cfg = NULL;
    usb_host_get_active_config_descriptor(dev, &cfg);
    if (cfg) {
        ESP_LOGI(TAG, "  config %d: %d interface(s), power %d mA", cfg->bConfigurationValue, cfg->bNumInterfaces,
                 cfg->bmAttributes & 0x1f ? (1 << (cfg->bmAttributes & 0x1f)) * 2 : 0);
        const uint8_t* d   = (const uint8_t*) cfg;
        const uint8_t* end = d + cfg->wTotalLength;
        // Walk to the interface descriptors and summarize them.
        while (d + 2 <= end) {
            uint8_t len   = d[0];
            uint8_t type  = d[1];
            if (len == 0) {
                break;
            }
            if (type == 0x04 && d + 9 <= end) {  // interface descriptor
                ESP_LOGI(TAG, "  interface %d alt %d: class=%02x/%02x/%02x eps=%d", d[2], d[3], d[5], d[6], d[7],
                         d[4]);
            }
            d += len;
        }
    }
    usb_host_device_close(s_client, dev);
}

static void devmgr_task(void* arg) {
    (void) arg;
    struct dev_evt ev;
    while (true) {
        if (xQueueReceive(s_evt_q, &ev, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (ev.attached) {
            ESP_LOGI(TAG, "NEW_DEV addr=%d", ev.addr);
            log_new_device(ev.addr);
            if (s_dev_cb) {
                s_dev_cb(true, ev.addr);
            }
        } else {
            ESP_LOGI(TAG, "DEV_%s addr=%d hdl=%p", ev.removed ? "REMOVED" : "GONE", ev.addr, ev.hdl);
            if (s_dev_cb) {
                s_dev_cb(false, 0);
            }
        }
    }
}

void usbhs_set_device_cb(usbhs_device_cb_t cb) {
    s_dev_cb = cb;
}

usb_host_client_handle_t usbhs_get_client(void) {
    return s_client;
}

esp_err_t usbhs_init(void) {
    if (s_installed) {
        return ESP_OK;
    }
    s_evt_q = xQueueCreate(8, sizeof(struct dev_evt));
    if (s_evt_q == NULL) {
        return ESP_ERR_NO_MEM;
    }

    // peripheral_map bit 0 = USB-OTG 2.0 HS controller only; the FS pads are shared
    // with the USB-Serial-JTAG console and must stay untouched.
    usb_host_config_t host_config = {
        .skip_phy_setup      = false,
        .root_port_unpowered = false,
        .intr_flags          = ESP_INTR_FLAG_LOWMED,
        .peripheral_map      = BIT(0),
    };
    esp_err_t res = usb_host_install(&host_config);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_install: %s", esp_err_to_name(res));
        return res;
    }

    usb_host_client_config_t client_config = {
        .is_synchronous    = false,
        .max_num_event_msg = 5,
        .flags.notify_dev_removed = 1,
        .async = {
            .client_event_callback = client_event_cb,
            .callback_arg          = NULL,
        },
    };
    res = usb_host_client_register(&client_config, &s_client);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "usb_host_client_register: %s", esp_err_to_name(res));
        usb_host_uninstall();
        return res;
    }

    xTaskCreate(lib_task, "usbhs_lib", 3072, NULL, 6, NULL);
    xTaskCreate(client_task, "usbhs_client", 4096, NULL, 10, NULL); // recycles ISO transfers: keep it prompt
    xTaskCreate(devmgr_task, "usbhs_dev", 4096, NULL, 5, NULL);
    s_installed = true;
    ESP_LOGI(TAG, "USB HS host ready, waiting for devices");
    return ESP_OK;
}