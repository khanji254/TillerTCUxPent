/**
 * @file web_ap.c
 * @brief SoftAP (192.168.4.1) + ESP-IDF HTTP Server for live telemetry, CSV download, and log erase.
 */
#include "web_ap.h"
#include "flash_log.h"
#include "tcu_clock.h"

#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TAG "WEB_AP"

/* --------------------------------------------------------- Embedded Web UI */
static const char INDEX_HTML[] =
"<!DOCTYPE html><html lang='en'><head><meta charset='UTF-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>TCU WINDCON Logger</title><style>"
"*{box-sizing:border-box;font-family:system-ui,-apple-system,sans-serif}"
"body{margin:0;padding:16px;background:#0f172a;color:#f1f5f9}"
".wrap{max-width:860px;margin:0 auto}"
"h1{margin:0 0 6px;font-size:1.35rem;display:flex;justify-content:space-between;align-items:center}"
".badge{font-size:.8rem;padding:4px 10px;border-radius:999px;font-weight:600}"
".ok{background:#14532d;color:#86efac}.warn{background:#7c2d12;color:#fdba74}"
".sub{color:#94a3b8;font-size:.85rem;margin-bottom:14px}"
".actions{display:flex;flex-wrap:wrap;gap:10px;margin-bottom:16px}"
"button,a.btn{border:none;border-radius:8px;padding:11px 16px;font-size:.95rem;font-weight:600;cursor:pointer;text-decoration:none;display:inline-flex;align-items:center;gap:6px}"
".btn-dl{background:#2563eb;color:#fff}.btn-dl:hover{background:#1d4ed8}"
".btn-clr{background:#dc2626;color:#fff}.btn-clr:hover{background:#b91c1c}"
".btn-sec{background:#334155;color:#f1f5f9}"
".msg{padding:10px 12px;border-radius:8px;margin-bottom:14px;display:none;font-size:.9rem}"
".msg.show{display:block;background:#1e293b;border-left:4px solid #38bdf8}"
".grid{display:grid;grid-template-columns:repeat(auto-fill,minmax(155px,1fr));gap:10px;margin-bottom:16px}"
".card{background:#1e293b;border-radius:10px;padding:12px;border:1px solid #334155}"
".lbl{font-size:.75rem;color:#94a3b8;text-transform:uppercase;letter-spacing:.04em}"
".val{font-size:1.35rem;font-weight:700;margin-top:4px;color:#f8fafc}"
".unit{font-size:.8rem;color:#94a3b8;font-weight:400}"
".panel{background:#1e293b;border-radius:10px;padding:14px;border:1px solid #334155;font-size:.88rem;line-height:1.6}"
".bar-bg{height:10px;background:#0f172a;border-radius:6px;overflow:hidden;margin:8px 0}"
".bar-fg{height:100%;background:#38bdf8;width:0%;transition:width .3s}"
"</style></head><body><div class='wrap'>"
"<h1>TCU WINDCON Logger <span id='conn' class='badge warn'>Connecting...</span></h1>"
"<div class='sub' id='meta'>Boot: -- | Mux: -- | Clock: --</div>"
"<div class='actions'>"
"<a class='btn btn-dl' href='/download' download='windcon_datalog.csv'>Download CSV Log</a>"
"<button class='btn btn-clr' onclick='eraseLogs()'>Erase Logs (New Test)</button>"
"<button class='btn btn-sec' id='pauseBtn' onclick='togglePause()'>Pause Live View</button>"
"</div>"
"<div id='msg' class='msg'></div>"
"<div class='grid'>"
"<div class='card'><div class='lbl'>Road Speed</div><div class='val'><span id='kmh'>--</span> <span class='unit'>km/h</span></div></div>"
"<div class='card'><div class='lbl'>Motor RPM</div><div class='val'><span id='rpm'>--</span> <span class='unit'>rpm</span></div></div>"
"<div class='card'><div class='lbl'>Bus Voltage</div><div class='val'><span id='vbus'>--</span> <span class='unit'>V</span></div></div>"
"<div class='card'><div class='lbl'>Battery SOC</div><div class='val'><span id='soc'>--</span> <span class='unit'>%</span></div></div>"
"<div class='card'><div class='lbl'>Bus Current</div><div class='val'><span id='ibus'>--</span> <span class='unit'>A</span></div></div>"
"<div class='card'><div class='lbl'>Motor Current</div><div class='val'><span id='imot'>--</span> <span class='unit'>A</span></div></div>"
"<div class='card'><div class='lbl'>Throttle</div><div class='val'><span id='thr'>--</span> <span class='unit'>mV</span></div></div>"
"<div class='card'><div class='lbl'>Brake</div><div class='val'><span id='brk'>--</span> <span class='unit'>mV</span></div></div>"
"<div class='card'><div class='lbl'>Ctrl / Motor Temp</div><div class='val'><span id='temps'>--</span> <span class='unit'>&deg;C</span></div></div>"
"<div class='card'><div class='lbl'>State / Gear</div><div class='val' id='gear'>--</div></div>"
"<div class='card'><div class='lbl'>Fault Code</div><div class='val' id='flt'>--</div></div>"
"<div class='card'><div class='lbl'>Stat / IO Hex</div><div class='val' style='font-size:1rem' id='hex'>--</div></div>"
"</div>"
"<div class='panel'>"
"<div><strong>Flash Storage:</strong> <span id='fsize'>--</span> logged | <span id='samples'>0</span> samples this boot | Free: <span id='ffree'>--</span></div>"
"<div class='bar-bg'><div id='fbar' class='bar-fg'></div></div>"
"<div><strong>UTC Time:</strong> <span id='utc'>No sync yet</span> &nbsp;|&nbsp; <strong>GPS:</strong> <span id='gps'>--</span></div>"
"</div></div><script>"
"let paused=false;"
"function fmtB(b){if(b>=1048576)return(b/1048576).toFixed(2)+' MB';if(b>=1024)return(b/1024).toFixed(1)+' KB';return b+' B';}"
"function showMsg(t){const m=document.getElementById('msg');m.textContent=t;m.className='msg show';setTimeout(()=>m.className='msg',5000);}"
"function togglePause(){paused=!paused;document.getElementById('pauseBtn').textContent=paused?'Resume Live View':'Pause Live View';}"
"async function eraseLogs(){"
"if(!confirm('Erase all saved logs on flash and prepare for a new test?'))return;"
"try{const r=await fetch('/api/clear',{method:'POST'});const j=await r.json();"
"if(j.ok){showMsg('Logs erased! Flash is clean and ready for a new test.');poll();}else{showMsg('Erase failed: '+(j.error||'busy'));}}"
"catch(e){showMsg('Error communicating with TCU.');}}"
"async function poll(){"
"if(paused)return;"
"try{const r=await fetch('/api/live',{cache:'no-store'});const d=await r.json();"
"const c=document.getElementById('conn');"
"c.textContent=d.connected?'WINDCON Online':'Searching RS-485';"
"c.className='badge '+(d.connected?'ok':'warn');"
"document.getElementById('meta').textContent='Boot #'+d.boot_id+' | '+d.mux+' | '+d.blocks+' blk / '+d.words+' words | Fails: '+d.fails;"
"document.getElementById('kmh').textContent=d.kmh.toFixed(2);"
"document.getElementById('rpm').textContent=d.rpm;"
"document.getElementById('vbus').textContent=d.vbus.toFixed(1);"
"document.getElementById('soc').textContent=d.soc;"
"document.getElementById('ibus').textContent=d.ibus.toFixed(1);"
"document.getElementById('imot').textContent=d.imot.toFixed(1);"
"document.getElementById('thr').textContent=d.thr;"
"document.getElementById('brk').textContent=d.brk;"
"document.getElementById('temps').textContent=d.ctemp+' / '+d.mtemp;"
"document.getElementById('gear').textContent=(d.locked?'LOCK':'UNLK')+' / '+d.gear;"
"document.getElementById('flt').textContent=d.flt;"
"document.getElementById('hex').textContent=d.stat+' / '+d.io;"
"document.getElementById('fsize').textContent=fmtB(d.file_bytes);"
"document.getElementById('samples').textContent=d.samples;"
"document.getElementById('ffree').textContent=fmtB(d.free_bytes)+' / '+fmtB(d.total_bytes);"
"const usedPct=d.total_bytes>0?Math.min(100,((d.total_bytes-d.free_bytes)/d.total_bytes)*100):0;"
"document.getElementById('fbar').style.width=usedPct.toFixed(1)+'%';"
"document.getElementById('utc').textContent=d.utc?d.utc+' (src '+d.clk_src+')':'No modem time sync yet';"
"document.getElementById('gps').textContent=d.has_time?(d.lat.toFixed(5)+', '+d.lon.toFixed(5)+' (sat '+d.nsat+')'):'--';"
"}catch(e){const c=document.getElementById('conn');c.textContent='Wi-Fi Disconnected';c.className='badge warn';}}"
"setInterval(poll,500);poll();"
"</script></body></html>";

/* ----------------------------------------------------------- HTTP Handlers */

static esp_err_t handle_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_api_live(httpd_req_t *req)
{
    fl_live_data_t live;
    fl_time_info_t tinfo;
    uint64_t fbytes = 0, free_b = 0, total_b = 0;
    uint32_t samples = 0, boot_id = 0;

    flash_log_get_live(&live);
    flash_log_get_time_info((uint64_t)esp_timer_get_time(), &tinfo);
    flash_log_get_storage(&fbytes, &free_b, &total_b, &samples, &boot_id);

    char json[768];
    int n = snprintf(json, sizeof(json),
        "{\"connected\":%s,\"mux\":\"%s\",\"blocks\":%d,\"words\":%d,\"fails\":%d,"
        "\"vbus\":%.1f,\"soc\":%u,\"ctemp\":%d,\"mtemp\":%d,\"thr\":%d,\"brk\":%d,"
        "\"rpm\":%d,\"kmh\":%.2f,\"ibus\":%.1f,\"imot\":%.1f,"
        "\"flt\":%u,\"stat\":\"0x%04X\",\"io\":\"0x%04X\",\"locked\":%s,\"gear\":\"%s\","
        "\"file_bytes\":%" PRIu64 ",\"free_bytes\":%" PRIu64 ",\"total_bytes\":%" PRIu64 ","
        "\"samples\":%" PRIu32 ",\"boot_id\":%" PRIu32 ","
        "\"has_time\":%s,\"clk_src\":%u,\"nsat\":%u,\"utc\":\"%s\",\"lat\":%.5f,\"lon\":%.5f}",
        live.controller_connected ? "true" : "false",
        live.mux_label, live.nblocks, live.total_words, live.fails,
        live.vbus_v, (unsigned)live.soc_pct, (int)live.ctemp_c, (int)live.mtemp_c,
        (int)live.thr_mv, (int)live.brk_mv, (int)live.spd_rpm, live.road_kmh,
        live.ibus_a, live.imot_a,
        (unsigned)live.flt, (unsigned)live.stat, (unsigned)live.io,
        live.locked ? "true" : "false", live.gear,
        fbytes, free_b, total_b, samples, boot_id,
        tinfo.has_time ? "true" : "false", (unsigned)tinfo.source, (unsigned)tinfo.nsat,
        tinfo.utc_str, tinfo.lat, tinfo.lon);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, n);
}

static esp_err_t handle_download(httpd_req_t *req)
{
    uint64_t fsize = 0;
    if (flash_log_download_begin(&fsize) != ESP_OK) {
        httpd_resp_set_status(req, "409 Conflict");
        return httpd_resp_sendstr(req, "Download already in progress");
    }

    char *buf = malloc(4096);
    if (!buf) {
        flash_log_download_end();
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    FILE *f = fopen(flash_log_csv_path(), "rb");
    if (!f) {
        free(buf);
        flash_log_download_end();
        httpd_resp_send_404(req);
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "text/csv");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"windcon_datalog.csv\"");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    esp_err_t err = ESP_OK;
    size_t n;
    while ((n = fread(buf, 1, 4096, f)) > 0) {
        err = httpd_resp_send_chunk(req, buf, (ssize_t)n);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "client aborted download");
            break;
        }
    }
    if (err == ESP_OK) {
        err = httpd_resp_send_chunk(req, NULL, 0); /* end chunked transfer */
    }

    fclose(f);
    free(buf);
    flash_log_download_end();
    ESP_LOGI(TAG, "CSV download finished (%" PRIu64 " bytes)", fsize);
    return err;
}

static esp_err_t handle_api_clear(httpd_req_t *req)
{
    esp_err_t err = flash_log_clear();
    httpd_resp_set_type(req, "application/json");
    if (err == ESP_OK) {
        return httpd_resp_sendstr(req, "{\"ok\":true}");
    }
    httpd_resp_set_status(req, "409 Conflict");
    return httpd_resp_sendstr(req, "{\"ok\":false,\"error\":\"download in progress\"}");
}

/* ---------------------------------------------------- Wi-Fi AP & Server Init */

esp_err_t web_ap_start(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t ap_cfg = {0};
    strncpy((char *)ap_cfg.ap.ssid, WEB_AP_SSID, sizeof(ap_cfg.ap.ssid) - 1);
    ap_cfg.ap.ssid_len       = (uint8_t)strlen(WEB_AP_SSID);
    strncpy((char *)ap_cfg.ap.password, WEB_AP_PASS, sizeof(ap_cfg.ap.password) - 1);
    ap_cfg.ap.channel        = 6;
    ap_cfg.ap.max_connection = 4;
    ap_cfg.ap.authmode       = WIFI_AUTH_WPA2_PSK;
    ap_cfg.ap.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    httpd_config_t hcfg  = HTTPD_DEFAULT_CONFIG();
    hcfg.stack_size      = 8192;
    hcfg.max_uri_handlers = 8;
    hcfg.lru_purge_enable = true;

    httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &hcfg));

    const httpd_uri_t uris[] = {
        { .uri = "/",          .method = HTTP_GET,  .handler = handle_index    },
        { .uri = "/api/live",  .method = HTTP_GET,  .handler = handle_api_live },
        { .uri = "/download",  .method = HTTP_GET,  .handler = handle_download },
        { .uri = "/api/clear", .method = HTTP_POST, .handler = handle_api_clear },
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &uris[i]));
    }

    ESP_LOGI(TAG, "Wi-Fi AP started | SSID: %s | PASS: %s | URL: http://192.168.4.1",
             WEB_AP_SSID, WEB_AP_PASS);
    return ESP_OK;
}
