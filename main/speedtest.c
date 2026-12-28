// Minimal TCP throughput test server (diagnostics for WiFi tuning).
//
// Port 5001, one client at a time. The client sends one command byte:
//   'D'  device -> client: the server sends data until the client closes.
//   'U'  client -> device: the server discards everything until the client
//        half-closes, then answers "<bytes> <milliseconds>\n".
//   'B'/'R' UDP device -> client / client -> device (see serve()).
// Use tools/speedtest.py on the PC.

#include "speedtest.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"

#define SPEEDTEST_PORT  5001
#define SPEEDTEST_CHUNK (16 * 1024)

static const char *TAG = "speedtest";
static uint8_t s_buf[SPEEDTEST_CHUNK];

static void serve(int sock) {
    uint8_t cmd = 0;
    if (recv(sock, &cmd, 1, 0) != 1) {
        return;
    }
    const int64_t t0 = esp_timer_get_time();
    uint64_t bytes = 0;
    if (cmd == 'D') {
        for (;;) {
            int n = send(sock, s_buf, sizeof(s_buf), 0);
            if (n <= 0) {
                break;
            }
            bytes += (uint64_t)n;
        }
    } else if (cmd == 'U') {
        for (;;) {
            int n = recv(sock, s_buf, sizeof(s_buf), 0);
            if (n <= 0) {
                break;
            }
            bytes += (uint64_t)n;
        }
        char line[48];
        int len = snprintf(line, sizeof(line), "%" PRIu64 " %" PRId64 "\n", bytes,
                           (esp_timer_get_time() - t0) / 1000);
        send(sock, line, len, 0);
    } else if (cmd == 'B' || cmd == 'R') {
        // UDP. 'B': device blasts datagrams to the client's address, port given by the client.
        // 'R': client blasts to device port 5002, device counts. Then the device reports
        // "<bytes> <milliseconds> <errors>\n" over the TCP connection.
        uint8_t arg[6];  // port (2, big endian), duration ms (4, big endian)
        int got = 0;
        while (got < (int)sizeof(arg)) {
            int n = recv(sock, arg + got, sizeof(arg) - got, 0);
            if (n <= 0) {
                return;
            }
            got += n;
        }
        const uint32_t dur_ms = ((uint32_t)arg[2] << 24) | ((uint32_t)arg[3] << 16) | ((uint32_t)arg[4] << 8) | arg[5];
        int us_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        uint32_t errors = 0;
        if (cmd == 'B') {
            struct sockaddr_in peer;
            socklen_t plen = sizeof(peer);
            getpeername(sock, (struct sockaddr *)&peer, &plen);
            peer.sin_port = htons(((uint16_t)arg[0] << 8) | arg[1]);
            const int64_t end = esp_timer_get_time() + (int64_t)dur_ms * 1000;
            uint32_t seq = 0;
            while (esp_timer_get_time() < end) {
                memcpy(s_buf, &seq, sizeof(seq));
                int n = sendto(us_sock, s_buf, 1472, 0, (struct sockaddr *)&peer, sizeof(peer));
                if (n > 0) {
                    bytes += (uint64_t)n;
                    seq++;
                } else {
                    errors++;
                    vTaskDelay(1);
                }
            }
        } else {
            struct sockaddr_in a = {
                .sin_family = AF_INET, .sin_port = htons(5002), .sin_addr.s_addr = htonl(INADDR_ANY)};
            bind(us_sock, (struct sockaddr *)&a, sizeof(a));
            struct timeval tv = {.tv_sec = 0, .tv_usec = 200000};
            setsockopt(us_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            send(sock, "G", 1, 0);
            int64_t first = 0, last = 0;
            const int64_t end = esp_timer_get_time() + (int64_t)dur_ms * 1000 + 1000000;
            while (esp_timer_get_time() < end) {
                int n = recv(us_sock, s_buf, sizeof(s_buf), 0);
                if (n > 0) {
                    last = esp_timer_get_time();
                    if (!first) {
                        first = last;
                    } else {
                        bytes += (uint64_t)n;  // first datagram only starts the clock
                    }
                }
            }
            close(us_sock);
            char line[64];
            int len = snprintf(line, sizeof(line), "%" PRIu64 " %" PRId64 " 0\n", bytes, (last - first) / 1000);
            send(sock, line, len, 0);
            ESP_LOGI(TAG, "R: %" PRIu64 " bytes in %" PRId64 " ms", bytes, (last - first) / 1000);
            return;
        }
        close(us_sock);
        char line[64];
        int len = snprintf(line, sizeof(line), "%" PRIu64 " %" PRIu32 " %" PRIu32 "\n", bytes, dur_ms, errors);
        send(sock, line, len, 0);
    } else {
        return;
    }
    const int64_t us = esp_timer_get_time() - t0;
    ESP_LOGI(TAG, "%c: %" PRIu64 " bytes in %" PRId64 " ms = %" PRIu64 " kB/s", cmd, bytes, us / 1000,
             us > 0 ? bytes * 1000 / (uint64_t)us : 0);
}

static void speedtest_task(void *arg) {
    int ls = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(SPEEDTEST_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(ls, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(ls, 1) != 0) {
        ESP_LOGE(TAG, "listen failed: %d", errno);
        close(ls);
        vTaskDelete(NULL);
        return;
    }
    memset(s_buf, 0x5A, sizeof(s_buf));
    ESP_LOGI(TAG, "listening on tcp port %d", SPEEDTEST_PORT);
    for (;;) {
        int s = accept(ls, NULL, NULL);
        if (s < 0) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        struct timeval tv = { .tv_sec = 10, .tv_usec = 0 };
        setsockopt(s, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        serve(s);
        close(s);
    }
}

esp_err_t speedtest_start(void) {
    return xTaskCreate(speedtest_task, "speedtest", 4096, NULL, 5, NULL) == pdPASS ? ESP_OK : ESP_FAIL;
}
