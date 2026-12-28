#include <stdio.h>
#include "bsp/device.h"
#include "bsp/display.h"
#include "bsp/input.h"
#include "bsp/led.h"
#include "bsp/power.h"
#include "custom_certificates.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_types.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "hal/lcd_types.h"
#include "nvs_flash.h"
#include "pax_fonts.h"
#include "pax_gfx.h"
#include "pax_text.h"
#include "pax_types.h"
#include "portmacro.h"
#include "speedtest.h"
#include "usbhs.h"
#include "usbip_server.h"
#include "wifi_connection.h"
#include "wifi_remote.h"

#if CONFIG_IDF_TARGET_ESP32P4
#include "esp_hosted.h"
#endif

#if CONFIG_BT_NIMBLE_ENABLED
#include "host/ble_hs.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#endif

// Constants
static char const TAG[] = "main";

#if defined(CONFIG_BSP_TARGET_KAMI)
#define BLACK 0
#define WHITE 1
#define RED   2
#else
#define BLACK 0xFF000000
#define WHITE 0xFFFFFFFF
#define RED   0xFFFF0000
#endif

// Global variables
static size_t                     display_h_res        = 0;
static size_t                     display_v_res        = 0;
static bsp_display_color_format_t display_color_format = 0;
static bsp_display_endianness_t   display_data_endian  = 0;
static pax_buf_t                  fb                   = {0};
static QueueHandle_t              input_event_queue    = NULL;

#if defined(CONFIG_BSP_TARGET_KAMI)
// Temporary addition for supporting epaper devices (irrelevant for Tanmatsu)
static pax_col_t palette[] = {0xffffffff, 0xff000000, 0xffff0000};  // white, black, red
#endif

static void blit(void) {
    esp_err_t res = bsp_display_blit(0, 0, display_h_res, display_v_res, pax_buf_get_pixels(&fb));
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to blit to display: %d", res);
    }
}

static void display_message(const char* message) {
    if (pax_buf_get_width(&fb) > 0) {
        pax_background(&fb, BLACK);
        pax_draw_text(&fb, WHITE, pax_font_sky_mono, 16, 0, 0, message);
        blit();
    } else {
        ESP_LOGI(TAG, "Message: %s", message);
    }
}

// Info screen (replaces the template's "Welcome!" message): shows how to reach
// this board's USB/IP server.
static void display_info_screen(void) {
    char line[64];
    if (pax_buf_get_width(&fb) == 0) {
        return;
    }
    pax_background(&fb, BLACK);
    pax_draw_text(&fb, WHITE, pax_font_sky_mono, 16, 0, 0, "Tanmatsu USB/IP server");
    int y = 24;
    if (wifi_connection_is_connected()) {
        esp_netif_ip_info_t* info = wifi_get_ip_info();
        if (info != NULL) {
            snprintf(line, sizeof(line), "IP: %u.%u.%u.%u", (uint8_t)((info->ip.addr >> 0) & 0xFF), (uint8_t)((info->ip.addr >> 8) & 0xFF), (uint8_t)((info->ip.addr >> 16) & 0xFF), (uint8_t)((info->ip.addr >> 24) & 0xFF));
        } else {
            snprintf(line, sizeof(line), "IP: (unavailable)");
        }
    } else {
        snprintf(line, sizeof(line), "WiFi: not connected");
    }
    pax_draw_text(&fb, WHITE, pax_font_sky_mono, 16, 0, y, line);
    y += 18;
    pax_draw_text(&fb, WHITE, pax_font_sky_mono, 16, 0, y, "USB/IP port: 3240");
    y += 18;
    blit();
}

// Log the properties of the WiFi link (diagnostics for throughput tuning).
static void log_wifi_link(void) {
    wifi_ap_record_t ap = {0};
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        ESP_LOGI(TAG, "WiFi link: rssi %d dBm, channel %u (second %d), phy %s%s%s%s", ap.rssi, ap.primary,
                 (int)ap.second, ap.phy_11b ? "b" : "", ap.phy_11g ? "g" : "", ap.phy_11n ? "n" : "",
                 ap.phy_11ax ? "ax" : "");
    }
    wifi_bandwidth_t bw = 0;
    uint8_t proto = 0;
    esp_err_t e1 = esp_wifi_get_bandwidth(WIFI_IF_STA, &bw);
    esp_err_t e2 = esp_wifi_get_protocol(WIFI_IF_STA, &proto);
    ESP_LOGI(TAG, "WiFi bandwidth %d (%s), protocol bitmap 0x%02x (%s)", (int)bw, esp_err_to_name(e1), proto,
             esp_err_to_name(e2));
    wifi_ps_type_t ps = WIFI_PS_MAX_MODEM;
    esp_err_t e3 = esp_wifi_get_ps(&ps);
    ESP_LOGI(TAG, "WiFi power save type %d (%s)", (int)ps, esp_err_to_name(e3));
}

#if CONFIG_BT_NIMBLE_ENABLED
// NimBLE host task: runs until nimble_port_stop() is called
static void ble_host_task(void* param) {
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void ble_on_reset(int reason) {
    ESP_LOGW(TAG, "BLE host reset, reason: %d", reason);
}

static void ble_on_sync(void) {
    ESP_LOGI(TAG, "BLE host synced with controller");
    // Add your GAP/GATT service setup and start advertising here
}

// Starts the NimBLE host. On targets where BT is provided by a co-processor (connected over
// esp-hosted) the companion chip's BT controller must be brought up before the NimBLE host's
// transport buffers exist, otherwise an incoming HCI event can crash the allocator.
// If you don't need BT then disable the CONFIG_BT_NIMBLE_ENABLED configuration option in the
// sdkconfig file too to prevent incoming HCI events from crashing the application.

static esp_err_t ble_init(void) {
#if CONFIG_IDF_TARGET_ESP32P4
    if (esp_hosted_bt_controller_init() != ESP_OK) {
        ESP_LOGW(TAG, "Failed to initialize hosted BT controller");
    }
    if (esp_hosted_bt_controller_enable() != ESP_OK) {
        ESP_LOGW(TAG, "Failed to enable hosted BT controller");
    }
#endif

    esp_err_t res = nimble_port_init();
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize NimBLE host stack: %d", res);
        return res;
    }

    ble_hs_cfg.reset_cb = ble_on_reset;
    ble_hs_cfg.sync_cb  = ble_on_sync;

    nimble_port_freertos_init(ble_host_task);
    return ESP_OK;
}
#endif

void app_main(void) {
    // Start the GPIO interrupt service
    gpio_install_isr_service(0);

    // Initialize the Non Volatile Storage partition
    esp_err_t res = nvs_flash_init();
    if (res == ESP_ERR_NVS_NO_FREE_PAGES || res == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        res = nvs_flash_erase();
        if (res != ESP_OK) {
            ESP_LOGE(TAG, "Failed to erase NVS flash: %d", res);
            return;
        }
        res = nvs_flash_init();
    }
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize NVS flash: %d", res);
        return;
    }

    // Initialize the Board Support Package
    const bsp_configuration_t bsp_configuration = {
        .display =
            {
                .requested_color_format = BSP_DISPLAY_COLOR_FORMAT_24_888RGB,
                .num_fbs                = 1,
            },
    };
    res = bsp_device_initialize(&bsp_configuration);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize BSP: %d", res);
        return;
    }

    // Get display parameters and rotation
    res = bsp_display_get_parameters(&display_h_res, &display_v_res, &display_color_format, &display_data_endian);
    if (res != ESP_ERR_NOT_SUPPORTED) {
        if (res != ESP_OK) {
            ESP_LOGE(TAG, "Failed to get display parameters: %d", res);
            return;
        }

        // Convert ESP-IDF color format into PAX buffer type
        pax_buf_type_t format = PAX_BUF_24_888RGB;
        switch (display_color_format) {
            case BSP_DISPLAY_COLOR_FORMAT_1_PAL:
                format = PAX_BUF_1_PAL;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_2_PAL:
                format = PAX_BUF_2_PAL;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_4_PAL:
                format = PAX_BUF_4_PAL;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_8_PAL:
                format = PAX_BUF_8_PAL;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_16_PAL:
                format = PAX_BUF_16_PAL;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_1_GREY:
                format = PAX_BUF_1_GREY;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_2_GREY:
                format = PAX_BUF_2_GREY;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_4_GREY:
                format = PAX_BUF_4_GREY;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_8_GREY:
                format = PAX_BUF_8_GREY;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_8_332RGB:
                format = PAX_BUF_8_332RGB;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_16_565RGB:
                format = PAX_BUF_16_565RGB;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_4_1111ARGB:
                format = PAX_BUF_4_1111ARGB;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_8_2222ARGB:
                format = PAX_BUF_8_2222ARGB;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_16_4444ARGB:
                format = PAX_BUF_16_4444ARGB;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_24_888RGB:
                format = PAX_BUF_24_888RGB;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_32_8888ARGB:
                format = PAX_BUF_32_8888ARGB;
                break;
            case BSP_DISPLAY_COLOR_FORMAT_18_666RGB:
            default:
                ESP_LOGW(TAG, "BSP requests color format not supported by PAX (%u)", format);
                break;
        }

        // Convert BSP display rotation format into PAX orientation type
        bsp_display_rotation_t display_rotation = bsp_display_get_default_rotation();
        pax_orientation_t      orientation      = PAX_O_UPRIGHT;
        switch (display_rotation) {
            case BSP_DISPLAY_ROTATION_90:
                orientation = PAX_O_ROT_CCW;
                break;
            case BSP_DISPLAY_ROTATION_180:
                orientation = PAX_O_ROT_HALF;
                break;
            case BSP_DISPLAY_ROTATION_270:
                orientation = PAX_O_ROT_CW;
                break;
            case BSP_DISPLAY_ROTATION_0:
            default:
                orientation = PAX_O_UPRIGHT;
                break;
        }

        // Initialize graphics stack
        printf("Initializing framebuffer with w=%d h=%d format=%d endian=%d orientation=%d\n", display_h_res,
               display_v_res, format, display_data_endian, orientation);
        pax_buf_init(&fb, NULL, display_h_res, display_v_res, format);
        pax_buf_reversed(&fb, display_data_endian == BSP_DISPLAY_ENDIAN_BIG);
#if defined(CONFIG_BSP_TARGET_KAMI)
        // Temporary addition for supporting Kami
        fb.palette      = palette;
        fb.palette_size = sizeof(palette) / sizeof(pax_col_t);
#endif
        pax_buf_set_orientation(&fb, orientation);
    } else {
        ESP_LOGI(TAG, "This board has no display support");
    }

    // Get input event queue from BSP
    ESP_ERROR_CHECK(bsp_input_get_queue(&input_event_queue));

    // Start WiFi stack (if your app does not require WiFi or BLE you can remove this section)
    pax_background(&fb, BLACK);
    pax_draw_text(&fb, WHITE, pax_font_sky_mono, 16, 0, 0, "Connecting to radio...");
    blit();

    if (wifi_remote_initialize() == ESP_OK) {
        display_message("Starting WiFi stack...");
        wifi_connection_init_stack();  // Start the Espressif WiFi stack

        display_message("Connecting to WiFi network...");

        if (wifi_connect_try_all() == ESP_OK) {
            display_message("Successfully connected to WiFi network");
        } else {
            display_message("Failed to connect to WiFi network");
        }
    } else {
        bsp_power_set_radio_state(BSP_POWER_RADIO_STATE_OFF);
        ESP_LOGE(TAG, "WiFi radio not responding, WiFi not available");
        display_message("WiFi radio unavailable");
    }

#if CONFIG_BT_NIMBLE_ENABLED
    // Only bring up BLE once the radio (or the esp-hosted co-processor link, on targets where BT
    // and WiFi share that link) is confirmed to be up. If your app does not require BLE you can
    // remove this section (and disable Bluetooth/NimBLE in menuconfig).
    if (wifi_remote_get_initialized()) {
        display_message("Starting BLE stack...");
        if (ble_init() != ESP_OK) {
            ESP_LOGE(TAG, "Failed to start BLE stack");
            display_message("Failed to start BLE stack");
        }
    }
#endif

    vTaskDelay(pdMS_TO_TICKS(500));

    // USB/IP is latency bound (every SCSI command is several request/response
    // round trips): WiFi modem power save adds 50-100 ms per packet.
    if (wifi_connection_is_connected()) {
        esp_err_t ps_err = esp_wifi_set_ps(WIFI_PS_NONE);
        ESP_LOGI(TAG, "WiFi power save off: %s", esp_err_to_name(ps_err));
        log_wifi_link();
        speedtest_start();
    }

    // USB HS host for the USB-A port. The boost must be on before the host library
    // starts; only the HS OTG controller is used (see usbhs.c), the USB-Serial-JTAG
    // console on USB-C is not touched.
    bsp_power_set_usb_host_boost_enabled(true);
    // The USB/IP server registers its device callback first, then the host
    // library starts, then the TCP listener comes up.
    if (usbip_server_init() != ESP_OK) {
        ESP_LOGE(TAG, "USB/IP server init failed");
        display_message("USB/IP server init failed");
        return;
    }
    if (usbhs_init() != ESP_OK) {
        ESP_LOGE(TAG, "USB HS host failed to initialize");
        display_message("USB HS host init failed");
        return;
    } else if (usbip_server_start() != ESP_OK) {
        ESP_LOGE(TAG, "USB/IP server failed to start");
        display_message("USB/IP server start failed");
        return;
    }

    while (1) {
        display_info_screen();

        bsp_input_event_t event;
        if (xQueueReceive(input_event_queue, &event, pdMS_TO_TICKS(1000)) == pdTRUE) {
            switch (event.type) {
                case INPUT_EVENT_TYPE_NAVIGATION: {
                    if (event.args_navigation.key == BSP_INPUT_NAVIGATION_KEY_F1) {
                        bsp_device_restart_to_launcher();
                    }
                }
                default:
                    break;
            }
        }
    }
}
