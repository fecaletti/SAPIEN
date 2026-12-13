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
"<title>SAPIEN Controller</title>"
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
"button.ok{background:var(--ok);color:#052e16}button:disabled{opacity:.45;cursor:not-allowed}"
"canvas{width:100%;height:190px;background:#0f172a;border:1px solid var(--bdr);border-radius:8px;display:block}"
".badge{display:inline-block;padding:3px 10px;border-radius:999px;font-size:.75rem;font-weight:700;background:#334155;color:var(--txt)}"
".badge.prod{background:#22c55e;color:#052e16}.badge.run{background:#f59e0b;color:#1c1917}"
"#msg{margin-top:8px;font-size:.82rem;color:var(--mut);min-height:1.1em}"
"</style></head><body>"
"<div style='max-width:1100px;margin:0 auto'>"
"<div style='display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px;margin-bottom:12px'>"
"<div><h1>SAPIEN &mdash; Tube-Sphere Controller</h1>"
"<p class='sub'>PID Height Control (Prod) + Calibration Suite &bull; AVC 25 kHz PWM + HC-SR04</p></div>"
"<div class='row' style='margin:0'>"
"<span id='modeBadge' class='badge prod'>PROD</span>"
"<button id='btnProd' class='ok' onclick='setMode(\"prod\")'>PROD Mode</button>"
"<button id='btnCal' class='sec' onclick='setMode(\"cal\")'>CAL Mode</button>"
"<button class='stop' onclick='emergencyStop()'>STOP (0%)</button>"
"</div></div></div>"
"<div class='grid'>"
"<div class='card'><h2>Live Telemetry</h2>"
"<div class='metrics'>"
"<div class='m'><div class='k'>PWM Duty</div><div class='v' id='vDuty'>0.0%</div></div>"
"<div class='m'><div class='k'>Fan Speed</div><div class='v' id='vRpm'>0 RPM</div></div>"
"<div class='m'><div class='k'>Sphere Height</div><div class='v' id='vHeight'>-- cm</div></div>"
"<div class='m'><div class='k'>Sensor Distance</div><div class='v' id='vDist'>-- cm</div></div>"
"<div class='m' style='grid-column:1/-1'><div class='k'>Real Sampling Frequency</div><div class='v' id='vFs'>-- Hz</div></div>"
"</div>"
"<div style='margin-top:10px'><canvas id='chart' width='480' height='190'></canvas></div>"
"<div style='margin-top:10px'><canvas id='chartPid' width='480' height='190'></canvas></div>"
"<div id='msg'>Ready.</div></div>"

"<div class='card'><h2>Production Mode &mdash; PID Controller</h2>"
"<label>Target Height (cm): <strong id='lblTarget'>12.0</strong> cm</label>"
"<input id='rngTarget' type='range' min='0' max='24' step='0.5' value='12' oninput='syncTargetSlider(this.value)' onchange='sendTarget(this.value)'>"
"<div class='row'>"
"<input id='inTarget' type='number' min='0' max='300' step='0.5' value='12' style='width:100px'>"
"<button onclick='sendTarget(inTarget.value)'>Set Target</button>"
"<button class='sec' onclick='sendTarget(8)'>8 cm</button>"
"<button class='sec' onclick='sendTarget(12)'>12 cm</button>"
"<button class='sec' onclick='sendTarget(16)'>16 cm</button>"
"</div>"
"<div class='row' style='margin-top:12px'>"
"<div style='flex:1;min-width:75px'><label>Kp</label><input id='inKp' type='number' min='0' step='0.05' value='2.45'></div>"
"<div style='flex:1;min-width:75px'><label>Ki</label><input id='inKi' type='number' min='0' step='0.05' value='2.60'></div>"
"<div style='flex:1;min-width:75px'><label>Kd</label><input id='inKd' type='number' min='0' step='0.05' value='0.81'></div>"
"</div>"
"<div class='row'>"
"<button onclick='applyPid()'>Apply PID Gains</button>"
"<button class='sec' onclick='resetPid()'>Reset Integral</button>"
"</div></div>"

"<div class='card'><h2>Calibration &mdash; Manual PWM &amp; Parameters</h2>"
"<label>PWM Duty Cycle (%): <strong id='lblDuty'>0.0</strong>%</label>"
"<input id='rngDuty' type='range' min='0' max='100' step='0.5' value='0' oninput='syncDutySlider(this.value)' onchange='sendDuty(this.value)'>"
"<div class='row'>"
"<input id='inDuty' type='number' min='0' max='100' step='0.1' value='0' style='width:110px'>"
"<button class='calOnly' onclick='sendDuty(inDuty.value)'>Set PWM</button>"
"<button class='sec calOnly' onclick='sendDuty(0)'>0%</button>"
"<button class='sec calOnly' onclick='sendDuty(80)'>80%</button>"
"<button class='sec calOnly' onclick='sendDuty(90)'>90%</button>"
"<button class='sec calOnly' onclick='sendDuty(100)'>100%</button>"
"</div>"
"<div class='row' style='margin-top:10px'>"
"<input id='inTargetH' type='number' min='0' max='300' step='0.5' value='12' style='width:110px'>"
"<button class='calOnly' onclick='sendHeightLut(inTargetH.value)'>Open-Loop LUT Height</button>"
"</div>"
"<div class='row' style='margin-top:12px'>"
"<div style='flex:1;min-width:120px'><label>Tube Height (cm)</label><input id='inTube' type='number' min='5' max='300' step='0.5' value='24'></div>"
"<div style='flex:1;min-width:120px'><label>Sample Period Ts (ms)</label><input id='inPeriod' type='number' min='25' max='2000' step='5' value='50'></div>"
"</div>"
"<div class='row'><button onclick='applyParams()'>Apply Parameters</button></div></div>"

"<div class='card'><h2>Step Response (CAL Mode)</h2>"
"<div class='row'>"
"<div style='flex:1'><label>Target Duty (%)</label><input id='stTarget' type='number' min='0' max='100' step='0.5' value='90'></div>"
"<div style='flex:1'><label>Duration (ms)</label><input id='stDur' type='number' min='500' max='60000' step='500' value='6000'></div>"
"<div style='flex:1'><label>Pre-step (ms)</label><input id='stPre' type='number' min='0' max='5000' step='100' value='500'></div>"
"</div>"
"<div class='row'>"
"<button id='btnStep' onclick='runStep()'>Run Step</button>"
"<button class='stop' onclick='emergencyStop()'>Abort</button>"
"<a href='/api/last.csv' download='sapien_data.csv'><button class='ok' type='button' id='btnCsv' disabled>Download CSV (0 B)</button></a>"
"</div></div>"

"<div class='card'><h2>Steady-State PWM Sweep (CAL Mode)</h2>"
"<div class='row'>"
"<div style='flex:1'><label>Start (%)</label><input id='swStart' type='number' min='0' max='100' step='1' value='80'></div>"
"<div style='flex:1'><label>End (%)</label><input id='swEnd' type='number' min='0' max='100' step='1' value='100'></div>"
"<div style='flex:1'><label>Step (%)</label><input id='swStep' type='number' min='0.5' max='50' step='0.5' value='2'></div>"
"<div style='flex:1'><label>Settle (ms)</label><input id='swSettle' type='number' min='200' max='15000' step='100' value='2000'></div>"
"</div>"
"<div class='row'>"
"<button id='btnSweep' onclick='runSweep()'>Run Sweep</button>"
"<button class='stop' onclick='emergencyStop()'>Abort</button>"
"</div></div>"
"</div>"

"<script>"
"const histH=[],histU=[],histSP=[],histE=[],histP=[],histI=[],histD=[],MAXP=100;let initDone=false;"
"function setMsg(t){document.getElementById('msg').textContent=t;}"
"function syncDutySlider(v){document.getElementById('lblDuty').textContent=Number(v).toFixed(1);document.getElementById('inDuty').value=v;}"
"function syncTargetSlider(v){document.getElementById('lblTarget').textContent=Number(v).toFixed(1);document.getElementById('inTarget').value=v;}"
"async function post(url){const r=await fetch(url,{method:'POST'});const t=await r.text();if(!r.ok)throw new Error(t);return t;}"
"async function setMode(m){try{await post('/api/params?mode='+m);setMsg('Switched to '+m.toUpperCase()+' mode');}catch(e){setMsg('Error: '+e.message);}}"
"async function sendTarget(v){try{await post('/api/params?target='+encodeURIComponent(v));syncTargetSlider(v);rngTarget.value=v;setMsg('Target height set to '+Number(v).toFixed(1)+' cm');}catch(e){setMsg('Error: '+e.message);}}"
"async function applyPid(){try{await post('/api/params?kp='+encodeURIComponent(inKp.value)+'&ki='+encodeURIComponent(inKi.value)+'&kd='+encodeURIComponent(inKd.value));setMsg('PID updated: Kp='+inKp.value+', Ki='+inKi.value+', Kd='+inKd.value);}catch(e){setMsg('Error: '+e.message);}}"
"async function resetPid(){try{await post('/api/params?reset_pid=1');setMsg('PID integral reset');}catch(e){setMsg('Error: '+e.message);}}"
"async function sendDuty(v){try{await post('/api/params?duty='+encodeURIComponent(v));syncDutySlider(v);rngDuty.value=v;setMsg('PWM set to '+Number(v).toFixed(1)+'%');}catch(e){setMsg('Error: '+e.message);}}"
"async function sendHeightLut(h){try{const txt=await post('/api/params?height='+encodeURIComponent(h));const d=JSON.parse(txt);syncDutySlider(d.duty_pct.toFixed(1));rngDuty.value=d.duty_pct;setMsg('LUT height '+Number(h).toFixed(1)+' cm -> PWM '+d.duty_pct.toFixed(2)+'%');}catch(e){setMsg('Error: '+e.message);}}"
"async function applyParams(){try{const t=inTube.value,p=inPeriod.value;await post('/api/params?tube='+encodeURIComponent(t)+'&period='+encodeURIComponent(p));rngTarget.max=t;setMsg('Parameters updated (tube='+t+' cm, Ts='+p+' ms)');}catch(e){setMsg('Error: '+e.message);}}"
"async function emergencyStop(){try{await post('/api/stop');syncDutySlider(0);rngDuty.value=0;setMsg('STOPPED (CAL mode, PWM = 0%)');}catch(e){setMsg('Error: '+e.message);}}"
"async function runStep(){try{await post('/api/step?target='+stTarget.value+'&dur='+stDur.value+'&pre='+stPre.value);setMsg('Step response running...');}catch(e){setMsg('Error: '+e.message);}}"
"async function runSweep(){try{await post('/api/sweep?start='+swStart.value+'&end='+swEnd.value+'&step='+swStep.value+'&settle='+swSettle.value);setMsg('PWM sweep running...');}catch(e){setMsg('Error: '+e.message);}}"
"function drawChart(tubeH,showSp){"
"const c=document.getElementById('chart'),ctx=c.getContext('2d'),w=c.width,h=c.height;"
"ctx.clearRect(0,0,w,h);ctx.strokeStyle='#1e293b';ctx.lineWidth=1;"
"for(let i=1;i<4;i++){const y=h*i/4;ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();}"
"const plot=(arr,maxV,col,dash)=>{ctx.strokeStyle=col;ctx.lineWidth=2;ctx.setLineDash(dash||[]);ctx.beginPath();let st=false;"
"for(let i=0;i<arr.length;i++){const v=arr[i];if(v===null){st=false;continue;}const x=w*(i/(MAXP-1));const y=h-Math.max(0,Math.min(1,v/maxV))*h;if(!st){ctx.moveTo(x,y);st=true;}else ctx.lineTo(x,y);}ctx.stroke();ctx.setLineDash([]);};"
"plot(histU,100,'#f59e0b');if(showSp)plot(histSP,Math.max(10,tubeH),'#22c55e',[5,4]);plot(histH,Math.max(10,tubeH),'#38bdf8');"
"ctx.fillStyle='#38bdf8';ctx.font='11px sans-serif';ctx.fillText('Height (cm)',8,14);"
"ctx.fillStyle='#f59e0b';ctx.fillText('PWM (%)',84,14);"
"if(showSp){ctx.fillStyle='#22c55e';ctx.fillText('Target (cm)',148,14);}"
"}"
"function drawPidChart(){"
"const c=document.getElementById('chartPid'),ctx=c.getContext('2d'),w=c.width,h=c.height;"
"ctx.clearRect(0,0,w,h);"
"let maxA=10;"
"for(const arr of [histE,histP,histI,histD]){for(const v of arr){if(v!==null&&Math.abs(v)>maxA)maxA=Math.abs(v);}}"
"maxA=Math.ceil(maxA/5)*5;"
"ctx.strokeStyle='#1e293b';ctx.lineWidth=1;"
"for(let i=1;i<4;i++){const y=h*i/4;ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(w,y);ctx.stroke();}"
"ctx.strokeStyle='#475569';ctx.setLineDash([4,4]);ctx.beginPath();ctx.moveTo(0,h/2);ctx.lineTo(w,h/2);ctx.stroke();ctx.setLineDash([]);"
"const plotS=(arr,col)=>{ctx.strokeStyle=col;ctx.lineWidth=1.8;ctx.beginPath();let st=false;"
"for(let i=0;i<arr.length;i++){const v=arr[i];if(v===null){st=false;continue;}const x=w*(i/(MAXP-1));const y=h/2-Math.max(-1,Math.min(1,v/maxA))*(h/2-18);if(!st){ctx.moveTo(x,y);st=true;}else ctx.lineTo(x,y);}ctx.stroke();};"
"plotS(histE,'#f43f5e');plotS(histP,'#38bdf8');plotS(histI,'#22c55e');plotS(histD,'#c084fc');"
"const lv=a=>a.length&&a[a.length-1]!==null?a[a.length-1].toFixed(2):'--';"
"ctx.font='11px sans-serif';"
"ctx.fillStyle='#f43f5e';ctx.fillText('Err '+lv(histE)+'cm',8,14);"
"ctx.fillStyle='#38bdf8';ctx.fillText('P '+lv(histP),98,14);"
"ctx.fillStyle='#22c55e';ctx.fillText('I '+lv(histI),165,14);"
"ctx.fillStyle='#c084fc';ctx.fillText('D '+lv(histD),232,14);"
"ctx.fillStyle='#64748b';ctx.textAlign='right';ctx.fillText('+'+maxA,w-6,14);ctx.fillText('0',w-6,h/2-3);ctx.fillText('-'+maxA,w-6,h-5);ctx.textAlign='left';"
"}"
"async function poll(){"
"try{const r=await fetch('/api/status');const d=await r.json();"
"vDuty.textContent=d.duty_pct.toFixed(1)+'%';"
"vRpm.textContent=Math.round(d.rpm)+' RPM';"
"vHeight.textContent=d.valid?(d.height_cm.toFixed(2)+' cm'):'TIMEOUT';"
"vDist.textContent=d.valid?(d.dist_cm.toFixed(2)+' cm'):'TIMEOUT';"
"vFs.textContent=d.fs_hz.toFixed(1)+' Hz (cfg '+(1000/d.sample_period_ms).toFixed(1)+' Hz)';"
"modeBadge.textContent=d.mode;"
"modeBadge.className='badge'+(d.mode==='PROD'?' prod':(d.mode!=='CAL'?' run':''));"
"const isCal=(d.mode==='CAL');"
"btnStep.disabled=!isCal;btnSweep.disabled=!isCal;rngDuty.disabled=!isCal;"
"document.querySelectorAll('.calOnly').forEach(b=>b.disabled=!isCal);"
"btnCsv.disabled=(d.csv_len===0);btnCsv.textContent='Download CSV ('+d.csv_len+' B)';"
"if(!initDone){inTube.value=d.tube_height_cm;rngTarget.max=d.tube_height_cm;inPeriod.value=d.sample_period_ms;syncDutySlider(d.duty_pct.toFixed(1));rngDuty.value=d.duty_pct;syncTargetSlider(d.target_cm.toFixed(1));rngTarget.value=d.target_cm;inKp.value=d.kp;inKi.value=d.ki;inKd.value=d.kd;initDone=true;}"
"histH.push(d.valid?d.height_cm:null);histU.push(d.duty_pct);histSP.push(d.mode==='PROD'?d.target_cm:null);"
"const inP=(d.mode==='PROD');"
"histE.push(inP?d.err_cm:null);histP.push(inP?d.p_term:null);histI.push(inP?d.i_term:null);histD.push(inP?d.d_term:null);"
"if(histH.length>MAXP){histH.shift();histU.shift();histSP.shift();histE.shift();histP.shift();histI.shift();histD.shift();}"
"drawChart(d.tube_height_cm,inP);drawPidChart();"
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
        case CAL_MODE_PROD:  return "PROD";
        case CAL_MODE_STEP:  return "STEP";
        case CAL_MODE_SWEEP: return "SWEEP";
        default:             return "CAL";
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
    char json[560];
    int len = snprintf(
        json, sizeof(json),
        "{\"duty_pct\":%.2f,\"rpm\":%.1f,\"fs_hz\":%.1f,\"tube_height_cm\":%.2f,\"sample_period_ms\":%" PRIu32
        ",\"streaming\":%s,\"mode\":\"%s\",\"target_cm\":%.2f,\"kp\":%.4f,\"ki\":%.4f,\"kd\":%.4f"
        ",\"err_cm\":%.2f,\"ff_term\":%.2f,\"p_term\":%.2f,\"i_term\":%.2f,\"d_term\":%.2f"
        ",\"valid\":%s,\"echo_us\":%" PRId64
        ",\"dist_cm\":%.2f,\"height_cm\":%.2f,\"csv_len\":%u,\"csv_truncated\":%s}",
        st.duty_pct,
        st.fan_rpm,
        st.actual_fs_hz,
        st.tube_height_cm,
        st.sample_period_ms,
        st.streaming ? "true" : "false",
        mode_to_str(st.mode),
        st.pid.target_height_cm,
        st.pid.kp,
        st.pid.ki,
        st.pid.kd,
        st.pid_telem.error_cm,
        st.pid_telem.ff_term,
        st.pid_telem.p_term,
        st.pid_telem.i_term,
        st.pid_telem.d_term,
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
    char query[256] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing query parameters");
        return ESP_OK;
    }

    char sval[16] = {0};
    float fval = 0.0f;
    uint32_t uval = 0;
    bool updated = false;

    if (httpd_query_key_value(query, "mode", sval, sizeof(sval)) == ESP_OK) {
        if (strcmp(sval, "prod") == 0) {
            if (!cal_enter_prod_mode()) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Busy: abort step/sweep first");
                return ESP_OK;
            }
            updated = true;
        } else if (strcmp(sval, "cal") == 0) {
            if (!cal_enter_cal_mode()) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Busy: calibration run active");
                return ESP_OK;
            }
            updated = true;
        } else {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid mode (prod|cal)");
            return ESP_OK;
        }
    }

    if (query_get_float(query, "target", &fval)) {
        if (!cal_set_target_height_cm(fval)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid target height (0..tube_height)");
            return ESP_OK;
        }
        updated = true;
    }

    pid_config_t pid = cal_get_pid_config();
    bool pid_changed = false;
    if (query_get_float(query, "kp", &fval)) { pid.kp = fval; pid_changed = true; }
    if (query_get_float(query, "ki", &fval)) { pid.ki = fval; pid_changed = true; }
    if (query_get_float(query, "kd", &fval)) { pid.kd = fval; pid_changed = true; }
    if (pid_changed) {
        if (!cal_set_pid_gains(pid.kp, pid.ki, pid.kd)) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid PID gains (must be >= 0)");
            return ESP_OK;
        }
        updated = true;
    }

    if (query_get_u32(query, "reset_pid", &uval) && uval != 0U) {
        cal_reset_pid();
        updated = true;
    }

    if (query_get_float(query, "duty", &fval)) {
        if (cal_get_mode() == CAL_MODE_PROD) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Switch to CAL mode for manual PWM");
            return ESP_OK;
        }
        cal_set_duty_pct(fval);
        updated = true;
    }
    if (query_get_float(query, "height", &fval)) {
        if (cal_get_mode() == CAL_MODE_PROD) {
            if (!cal_set_target_height_cm(fval)) {
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid target height");
                return ESP_OK;
            }
        } else {
            cal_set_duty_pct(cal_interp_duty_for_height(fval));
        }
        updated = true;
    }
    if (query_get_float(query, "dist", &fval)) {
        if (cal_get_mode() == CAL_MODE_PROD) {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Switch to CAL mode for open-loop dist");
            return ESP_OK;
        }
        cal_set_duty_pct(cal_interp_duty_for_dist(fval));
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
