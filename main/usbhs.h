// USB HS host (USB-OTG 2.0 HS controller) lifecycle for the Tanmatsu USB-A port.
// The FS pads are shared with the USB-Serial-JTAG console and must stay untouched;
// only the HS peripheral (peripheral_map BIT(0)) is used here.
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

// Called from the USB host pump task context when a device attaches/detaches.
// bus_addr is the USB host library device address (valid on attach).
typedef void (*usbhs_device_cb_t)(bool attached, uint8_t bus_addr);

// Install the USB host library and start the event pump. Must be called once,
// after bsp_power_set_usb_host_boost_enabled(true).
esp_err_t usbhs_init(void);

// Optional attach/detach notification (call before usbhs_init).
void usbhs_set_device_cb(usbhs_device_cb_t cb);

// The USB host client handle (valid after usbhs_init). Needed for
// usb_host_interface_claim / transfer submission from the USB/IP server.
#include "usb/usb_host.h"
usb_host_client_handle_t usbhs_get_client(void);