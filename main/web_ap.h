/**
 * @file web_ap.h
 * @brief Wi-Fi Access Point and HTTP dashboard for live WINDCON data, CSV download, and log reset.
 */
#pragma once

#include "esp_err.h"

#define WEB_AP_SSID "TCU_Logger"
#define WEB_AP_PASS "12345678"

esp_err_t web_ap_start(void);
