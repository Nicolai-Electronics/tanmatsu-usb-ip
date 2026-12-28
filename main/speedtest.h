#pragma once

#include "esp_err.h"

// Starts the TCP throughput test server (port 5001), see speedtest.c.
esp_err_t speedtest_start(void);
