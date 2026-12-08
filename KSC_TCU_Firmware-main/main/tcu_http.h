/**
 * @file tcu_http.h
 * @brief Direct HTTP/HTTPS 5-second telemetry & self-provisioning via Quectel EG915N.
 *
 * Works locally over HTTP (http://192.168.1.148:3000) or on Render Free over HTTPS
 * (https://your-app.onrender.com) with zero MQTT broker and zero ThingsBoard.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Set to your local server URL for local testing, or your Render HTTPS URL for production:
 *   Local:  "http://192.168.1.148:3000"
 *   Render: "https://kilikawi-smart-dashboard.onrender.com"
 */
#ifndef TCU_HTTP_BASE_URL
#define TCU_HTTP_BASE_URL          "https://cmzlooiqfotybnriydpk.supabase.co/functions/v1/tcu-relay"
#endif

#ifndef TCU_HTTP_POST_INTERVAL_MS
#define TCU_HTTP_POST_INTERVAL_MS  2500
#endif

/** Start the background 5-second HTTP/HTTPS provisioning & telemetry task. */
void tcu_http_start(void);

#ifdef __cplusplus
}
#endif
