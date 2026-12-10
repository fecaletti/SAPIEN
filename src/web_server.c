#include "web_server.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "calibration_config.h"
#include "calibration_core.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

static const char *TAG = "SAPIEN_WEB";

/* ============================================================================
 * Embedded Single-Page Web Dashboard (Zero External Dependencies)
 * ============================================================================ */

static const char INDEX_HTML[] =
"<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>SAPIEN Calibration</title>"
"<style>"
":root{--bg:#0f172a;--card:#1e293b;--txt:#f1f5f9;--mut:#94a3b8;--acc:#38bdf8;--ok:#22c55e;--err:#ef4444;--bdr:#334155}"
"*{box-sizing:border-box}body{margin:0;padding:16px;font-family:system-ui,-apple-system,sans-serif;background:var(--bg);color:var(--txt)}"
"h1{margin:0 0 4px;font-size:1.35rem}p.sub{margin:0 0 16px;color:var(--mut);font-size:.88rem}"
".grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:14px;max-width:1100px;margin:0 auto}"
".card{background:var(--card);border:1px solid var(--bdr);border-radius:10px;padding:14px}"
".card h2{margin:0 0 10px;font-size:1rem;color:var(--acc)}"
".metrics{display:grid;grid-template-columns:repeat(2,1fr);gap:8px}"
".m{background:#0f172a;border:1px solid var(--bdr);border-radius:8px;padding:8px 10px}"
".m .k{font-size:.75rem;color:var(--mut)}.m .v{font-size:1.25rem;font-weight:700;font-variant-numeric:tabular-nums}"
"label{display:block;font-size:.82rem;color:var(--mut);margin:8px 0 4px}"
"input[type=number],input[type=range]{width:100%}"
"input[type=number]{background:#0f172a;color:var(--txt);border:1px solid var(--bdr);border-radius:6px;padding:7px 9px;font-size:.92rem}"
".row{display:flex;gap:8px;align-items:center;margin-top:8px;flex-wrap:wrap}"
"button{border:0;border-radius:6px;padding:8px 12px;font-weight:600;cursor:pointer;background:var(--acc);color:#0f172a;font-size:.88rem}"
"button.sec{background:#334155;color:var(--txt)}button.stop{background:var(--err);color:#fff}"
"button.ok{background:var(--ok);color:#052e16}button:disabled{opacity:.5;cursor:not-allowed}"
"canvas{width:100%;height:190px;background:#0f172a;border:1px solid var(--bdr);border-radius:8px;display:block}"
".badge{display:inline-block;padding:2px 8px;border-radius:999px;font-size:.75rem;font-weight:700;background:#334155;color:var(--txt)}"
".badge.run{background:#f59e0b;color:#1c1917}"
"#msg{margin-top:8px;font-size:.82rem;color:var(--mut);min-height:1.1em}"
"</style></head><body>"
"<div style='max-width:1100px;margin:0 auto'>"
"<div style='display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px;margin-bottom:12px'>"
"<div><h1>SAPIEN &mdash; Tube-Sphere Calibration</h1>"
"<p class='sub'>AVC DE07015B12L (25 kHz PWM) + HC-SR04 Ultrasonic Sensor</p></div>"
"<div class='row' style='margin:0'>"
"<span id='modeBadge' class='badge'>IDLE</span>"
"<button class='stop' onclick='emergencyStop()'>STOP (0%)</button>"
"</div></div></div>"
"<div class='grid'>"
"<div class='card'><h2>Live Telemetry</h2>"
"<div class='metrics'>"
"<div class='m'><div class='k'>PWM Duty</div><div class='v' id='vDuty'>0.0%</div></div>"
"<div class='m'><div class='k'>Fan Speed</div><div class='v' id='vRpm'>0 RPM</div></div>"
"<div class='m'><div class='k'>Sphere Height</div><div class='v' id='vHeight'>-- cm</div></div>"
"<div class='m'><div class='k'>Sensor Distance</div><div class='v' id='vDist'>-- cm</div></div>"
"</div>"
"<div style='margin-top:10px'><canvas id='chart' width='480' height='190'></canvas></div>"
"<div id='msg'>Ready.</div></div>"

"<div class='card'><h2>Manual PWM &amp; Parameters</h2>"
"<label>PWM Duty Cycle (%): <strong id='lblDuty'>0.0</strong>%</label>"
"<input id='rngDuty' type='range' min='0' max='100' step='0.5' value='0' oninput='syncDutySlider(this.value)' onchange='sendDuty(this.value)'>"
"<div class='row'>"
"<input id='inDuty' type='number' min='0' max='100' step='0.1' value='0' style='width:110px'>"
"<button onclick='sendDuty(inDuty.value)'>Set PWM</button>"
"<button class='sec' onclick='sendDuty(0)'>0%</button>"
"<button class='sec' onclick='sendDuty(30)'>30%</button>"
"<button class='sec' onclick='sendDuty(50)'>50%</button>"
"<button class='sec' onclick='sendDuty(70)'>70%</button>"
"</div>"
"<div class='row' style='margin-top:14px'>"
"<div style='flex:1;min-width:120px'><label>Tube Height (cm)</label><input id='inTube' type='number' min='5' max='300' step='0.5' value='50'></div>"
"<div style='flex:1;min-width:120px'><label>Sample Period Ts (ms)</label><input id='inPeriod' type='number' min='25' max='2000' step='5' value='50'></div>"
"</div>"
"<div class='row'><button onclick='applyParams()'>Apply Parameters</button></div></div>"

"<div class='card'><h2>Step Response (Transfer Function)</h2>"
"<div class='row'>"
"<div style='flex:1'><label>Target Duty (%)</label><input id='stTarget' type='number' min='0' max='100' step='0.5' value='55'></div>"
"<div style='flex:1'><label>Duration (ms)</label><input id='stDur' type='number' min='500' max='60000' step='500' value='6000'></div>"
"<div style='flex:1'><label>Pre-step (ms)</label><input id='stPre' type='number' min='0' max='5000' step='100' value='500'></div>"
"</div>"
"<div class='row'>"
"<button id='btnStep' onclick='runStep()'>Run Step</button>"
"<button class='stop' onclick='emergencyStop()'>Abort</button>"
"<a href='/api/last.csv' download='sapien_data.csv'><button class='ok' type='button' id='btnCsv' disabled>Download CSV (0 B)</button></a>"
"</div></div>"

"<div class='card'><h2>Steady-State PWM Sweep</h2>"
"<div class='row'>"
"<div style='flex:1'><label>Start (%)</label><input id='swStart' type='number' min='0' max='100' step='1' value='20'></div>"
"<div style='flex:1'><label>End (%)</label><input id='swEnd' type='number' min='0' max='100' step='1' value='80'></div>"
"<div style='flex:1'><label>Step (%)</label><input id='swStep' type='number' min='0.5' max='50' step='0.5' value='5'></div>"
"<div style='flex:1'><label>Settle (ms)</label><input id='swSettle' type='number' min='200' max='15000' step='100' value='2000'></div>"
"</div>"
"<div class='row'>"
"<button id='btnSweep' onclick='runSweep()'>Run Sweep</button>"
"<button class='stop' onclick='emergencyStop()'>Abort</button>"
"</div></div>"
"</div>"

"<script>"
"const histH=[],histU=[],MAXP=100;let initDone=false;"
"function setMsg(t){document.getElementById('msg').textContent=t;}"
"function syncDutySlider(v){document.getElementById('lblDuty').textContent=Number(v).toFixed(1);document.getElementById('inDuty').value=v;}"
"async function post(url){const r=await fetch(url,{method:'POST'});const t=await r.text();if(!r.ok)throw new Error(t);return t;}"
"async function sendDuty(v){try{await post('/api/params?duty='+encodeURIComponent(v));syncDutySlider(v);document.getElementById('rngDuty').value=v;setMsg('PWM set to '+Number(v).toFixed(1)+'%');}catch(e){setMsg('Error: '+e.message);}}"
"async function applyParams(){try{const t=inTube.value,p=inPeriod.value;await post('/api/params?tube='+encodeURIComponent(t)+'&period='+encodeURIComponent(p));setMsg('Parameters updated (tube='+t+' cm, Ts='+p+' ms)');}catch(e){setMsg('Error: '+e.message);}}"
"async function emergencyStop(){try{await post('/api/stop');syncDutySlider(0);rngDuty.value=0;setMsg('STOPPED (PWM = 0%)');}catch(e){setMsg('Error: '+e.message);}}"
"async function runStep(){try{await post('/api/step?target='+stTarget.value+'&dur='+stDur.value+'&pre='+stPre.value);setMsg('Step response running...');}catch(e){setMsg('Error: '+e.message);}}"
"async function runSweep(){try{await post('/api/sweep?start='+swStart.value+'&end='+swEnd.value+'&step='+swStep.value+'&settle='+swSettle.value);setMsg('PWM sweep running...');}catch(e){setMsg('Error: '+e.message);}}"
"function drawChart(tubeH){"
"const c=document.getElementById('chart'),ctx=c.getContext('2d'),w=c.width,h=c.height;"
"ctx.clearRect(0,0,w,h);ctx.strokeStyle='#1e293b';ctx.lineWidth=1;"
"for(let i=1;i<4;i++){const y=h*i/4;ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();}"
"const plot=(arr,maxV,col)=>{ctx.strokeStyle=col;ctx.lineWidth=2;ctx.beginPath();let st=false;"
"for(let i=0;i<arr.length;i++){const v=arr[i];if(v===null){st=false;continue;}const x=w*(i/(MAXP-1));const y=h-Math.max(0,Math.min(1,v/maxV))*h;if(!st){ctx.moveTo(x,y);st=true;}else ctx.lineTo(x,y);}ctx.stroke();};"
"plot(histU,100,'#f59e0b');plot(histH,Math.max(10,tubeH),'#38bdf8');"
"ctx.fillStyle='#38bdf8';ctx.font='11px sans-serif';ctx.fillText('Height (cm)',8,14);"
"ctx.fillStyle='#f59e0b';ctx.fillText('PWM (%)',88,14);"
"}"
"async function poll(){"
"try{const r=await fetch('/api/status');const d=await r.json();"
"vDuty.textContent=d.duty_pct.toFixed(1)+'%';"
"vRpm.textContent=Math.round(d.rpm)+' RPM';"
"vHeight.textContent=d.valid?(d.height_cm.toFixed(2)+' cm'):'TIMEOUT';"
"vDist.textContent=d.valid?(d.dist_cm.toFixed(2)+' cm'):'TIMEOUT';"
"modeBadge.textContent=d.mode;modeBadge.className='badge'+(d.mode!=='IDLE'?' run':'');"
"btnStep.disabled=(d.mode!=='IDLE');btnSweep.disabled=(d.mode!=='IDLE');"
"btnCsv.disabled=(d.csv_len===0);btnCsv.textContent='Download CSV ('+d.csv_len+' B)';"
"if(!initDone){inTube.value=d.tube_height_cm;inPeriod.value=d.sample_period_ms;syncDutySlider(d.duty_pct);rngDuty.value=d.duty_pct;initDone=true;}"
"histH.push(d.valid?d.height_cm:null);histU.push(d.duty_pct);"
"if(histH.length>MAXP){histH.shift();histU.shift();}"
"drawChart(d.tube_height_cm);"
"}catch(e){}"
"setTimeout(poll,200);}"
"poll();"
"</script></body></html>";

/* ============================================================================
 * HTTP Request Helpers & Handlers
 * ============================================================================ */

static const char *mode_to_str(cal_mode_t m)
{
    switch (m) {
        case CAL_MODE_STEP:  return "STEP";
        case CAL_MODE_SWEEP: return "SWEEP";
        default:             return "IDLE";
    }
}

static bool query_get_float(const char *query, const char *key, float *out)
{
    char val[32];
    if (httpd_query_key_value(query, key, val, sizeof(val)) == ESP_OK) {
        char *end = NULL;
        float f = strtof(val, &end);
        if (end != val && *end == '\0') {
            *out = f;
            return true;
        }
    }
    return false;
}

static bool query_get_u32(const char *query, const char *key, uint32_t *out)
{
    char val[32];
    if (httpd_query_key_value(query, key, val, sizeof(val)) == ESP_OK) {
        char *end = NULL;
        unsigned long u = strtoul(val, &end, 10);
        if (end != val && *end == '\0') {
            *out = (uint32_t)u;
            return true;
        }
    }
    return false;
}

static esp_err_t handle_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t handle_api_status(httpd_req_t *req)
{
    cal_status_t st = cal_get_status(true);
    char json[360];
    int len = snprintf(
        json, sizeof(json),
        "{\"duty_pct\":%.2f,\"rpm\":%.1f,\"tube_height_cm\":%.2f,\"sample_period_ms\":%" PRIu32
        ",\"streaming\":%s,\"mode\":\"%s\",\"valid\":%s,\"echo_us\":%" PRId64
        ",\"dist_cm\":%.2f,\"height_cm\":%.2f,\"csv_len\":%u,\"csv_truncated\":%s}",
        st.duty_pct,
        st.fan_rpm,
        st.tube_height_cm,
        st.sample_period_ms,
        st.streaming ? "true" : "false",
        mode_to_str(st.mode),
        st.last_sample.valid ? "true" : "false",
        st.last_sample.echo_us,
        st.last_sample.dist_cm,
        st.last_sample.height_cm,
        (unsigned)st.csv_len,
        st.csv_truncated ? "true" : "false");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, len);
}

static esp_err_t handle_api_params(httpd_req_t *req)
{
    char query[192] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing query parameters");
        return ESP_OK;
    }

    float fval = 0.0f;
    uint32_t uval = 0;
    bool updated = false;

    if (query_get_float(query, "duty", &fval)) {
        cal_set_duty_pct(fval);
        updated = true;
    }
    if (query_get_float(query, "tube", &fval)) {
        if (!cal_set_tube_height_cm(fval)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid tube height (1..300 cm)");
            return ESP_OK;
        }
        updated = true;
    }
    if (query_get_u32(query, "period", &uval)) {
        if (!cal_set_sample_period_ms(uval)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid period (25..2000 ms)");
            return ESP_OK;
        }
        updated = true;
    }
    if (query_get_u32(query, "stream", &uval)) {
        cal_set_streaming(uval != 0U);
        updated = true;
    }

    if (!updated) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "No valid parameter provided");
        return ESP_OK;
    }

    return handle_api_status(req);
}

static esp_err_t handle_api_stop(httpd_req_t *req)
{
    cal_emergency_stop();
    return handle_api_status(req);
}

static esp_err_t handle_api_step(httpd_req_t *req)
{
    char query[192] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing query parameters");
        return ESP_OK;
    }

    float target = 0.0f;
    uint32_t dur = 0;
    uint32_t pre = DEFAULT_STEP_PRE_MS;

    if (!query_get_float(query, "target", &target) || !query_get_u32(query, "dur", &dur) || dur == 0U) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Required: target=<0..100>&dur=<ms>[&pre=<ms>]");
        return ESP_OK;
    }
    (void)query_get_u32(query, "pre", &pre);

    if (!cal_start_step_async(target, dur, pre)) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Calibration busy or failed to start");
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"started\",\"mode\":\"STEP\"}");
}

static esp_err_t handle_api_sweep(httpd_req_t *req)
{
    char query[192] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing query parameters");
        return ESP_OK;
    }

    float start_p = 0.0f, end_p = 0.0f, step_p = 0.0f;
    uint32_t settle_ms = 2000;

    if (!query_get_float(query, "start", &start_p) ||
        !query_get_float(query, "end", &end_p) ||
        !query_get_float(query, "step", &step_p) ||
        step_p == 0.0f) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Required: start=<pct>&end=<pct>&step=<pct>[&settle=<ms>]");
        return ESP_OK;
    }
    (void)query_get_u32(query, "settle", &settle_ms);

    if (!cal_start_sweep_async(start_p, end_p, step_p, settle_ms)) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Calibration busy or failed to start");
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, "{\"status\":\"started\",\"mode\":\"SWEEP\"}");
}

static esp_err_t handle_api_csv(httpd_req_t *req)
{
    char *buf = malloc(WEB_CSV_BUF_SIZE);
    if (buf == NULL) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
        return ESP_OK;
    }

    size_t len = cal_copy_csv(buf, WEB_CSV_BUF_SIZE);
    httpd_resp_set_type(req, "text/csv; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"sapien_calibration.csv\"");
    esp_err_t err = httpd_resp_send(req, buf, (ssize_t)len);
    free(buf);
    return err;
}

/* ============================================================================
 * Wi-Fi & HTTP Server Startup
 * ============================================================================ */

#if WIFI_USE_STA
static void wifi_sta_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        printf("# WEB: Connected to Wi-Fi '%s' -> http://" IPSTR "/\n",
               WIFI_STA_SSID, IP2STR(&event->ip_info.ip));
        fflush(stdout);
    }
}
#endif

static esp_err_t wifi_init_network(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

#if WIFI_USE_STA
    esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_sta_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_sta_event_handler, NULL, NULL));

    wifi_config_t wifi_cfg = {0};
    strncpy((char *)wifi_cfg.sta.ssid, WIFI_STA_SSID, sizeof(wifi_cfg.sta.ssid) - 1U);
    strncpy((char *)wifi_cfg.sta.password, WIFI_STA_PASS, sizeof(wifi_cfg.sta.password) - 1U);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
#else
    esp_netif_create_default_wifi_ap();

    wifi_config_t wifi_cfg = {0};
    strncpy((char *)wifi_cfg.ap.ssid, WIFI_AP_SSID, sizeof(wifi_cfg.ap.ssid) - 1U);
    wifi_cfg.ap.ssid_len       = (uint8_t)strlen(WIFI_AP_SSID);
    wifi_cfg.ap.channel        = WIFI_AP_CHANNEL;
    wifi_cfg.ap.max_connection = WIFI_AP_MAX_CONN;
    strncpy((char *)wifi_cfg.ap.password, WIFI_AP_PASS, sizeof(wifi_cfg.ap.password) - 1U);
    wifi_cfg.ap.authmode = (strlen(WIFI_AP_PASS) == 0U) ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    printf("# WEB: SoftAP '%s' (pass: '%s') -> http://192.168.4.1/\n",
           WIFI_AP_SSID, WIFI_AP_PASS);
    fflush(stdout);
#endif

    return ESP_OK;
}

esp_err_t web_server_start(void)
{
    ESP_ERROR_CHECK(wifi_init_network());

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.max_uri_handlers = 10;
    cfg.stack_size = 6144;

    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server: %s", esp_err_to_name(err));
        return err;
    }

    const httpd_uri_t uris[] = {
        { .uri = "/",             .method = HTTP_GET,  .handler = handle_index },
        { .uri = "/api/status",   .method = HTTP_GET,  .handler = handle_api_status },
        { .uri = "/api/params",   .method = HTTP_POST, .handler = handle_api_params },
        { .uri = "/api/stop",     .method = HTTP_POST, .handler = handle_api_stop },
        { .uri = "/api/step",     .method = HTTP_POST, .handler = handle_api_step },
        { .uri = "/api/sweep",    .method = HTTP_POST, .handler = handle_api_sweep },
        { .uri = "/api/last.csv", .method = HTTP_GET,  .handler = handle_api_csv },
    };

    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &uris[i]));
    }

    return ESP_OK;
}
