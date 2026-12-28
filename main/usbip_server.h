// Minimal USB/IP v1.1.1 server for the Tanmatsu USB-A port (ESP32-P4 HS host).
//
// Presents the single device attached to the USB-A port over USB/IP on TCP
// port 3240. One device at a time can be imported by a Linux client
// (usbip attach). Only the USB HS peripheral is used (see usbhs.h).
#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Prepare server state (mutexes, semaphores) and nothing else.
// Call before usbhs_init().
esp_err_t usbip_server_init(void);

// Create the TCP listener on port 3240 and start the accept task.
// Call after usbhs_init() so attach events can be received.
esp_err_t usbip_server_start(void);

#ifdef __cplusplus
}
#endif