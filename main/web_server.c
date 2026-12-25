/**
 * @file web_server.c
 * @brief WiFi AP + HTTP 服务器：状态/控制/调参/日志 + 内置 Web UI
 *
 *   GET  /           内置 Web UI 页面
 *   GET  /status     状态 JSON（轮询 500ms）
 *   POST /cmd?action=start|pause|stop|calib|estop
 *   POST /param?key=value   参数调节（单键值）
 *   POST /save        保存参数到 NVS
 *   GET  /log         最近日志（文本）
 */
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "web_server.h"
#include "state_machine.h"
#include "motor.h"
#include "sensor.h"
#include "adc.h"
#include "line_follower.h"
#include "nvs_config.h"
#include "config.h"

static const char *TAG = "web";

/* ---------------- 内置 Web UI ---------------- */
static const char *s_ui_html =
"<!DOCTYPE html><html><head><meta charset='utf-8'>"
"<meta name='viewport' content='width=device-width,initial-scale=1'>"
"<title>SmartCar 控制台</title><style>"
"body{font-family:sans-serif;max-width:640px;margin:auto;padding:12px;background:#111;color:#eee}"
".card{background:#1c1c1c;border-radius:10px;padding:14px;margin:10px 0}"
"h2{margin:0 0 10px;font-size:16px}.big{font-size:20px;font-weight:bold}"
"button{padding:12px 16px;margin:4px;border:none;border-radius:8px;font-size:15px;cursor:pointer;color:#fff}"
".g{background:#1a7f37}.r{background:#b42318}.y{background:#b57f00}.b{background:#1f6feb}"
".grid{display:flex;flex-wrap:wrap;gap:6px}"
"label{display:block;margin:8px 0 2px;font-size:13px;color:#aaa}"
"input[type=range]{width:100%}.row{display:flex;align-items:center;gap:8px}"
".row span{min-width:70px;font-size:13px}.row b{min-width:60px;text-align:right;font-size:13px}"
".sensors{display:flex;gap:6px;justify-content:center;margin:8px 0}"
".dot{width:34px;height:34px;border-radius:50%;background:#333;border:2px solid #555}"
".dot.on{background:#e33;border-color:#e33}"
"#log{background:#000;color:#7f7;font:12px monospace;height:140px;overflow:auto;padding:8px;border-radius:6px}"
"</style></head><body>"
"<h2>SmartCarcode 智能沙盘小车</h2>"
"<div class='card'><div id='st' class='big'>--</div>"
"<div class='sensors' id='sens'></div><div id='meta' style='font-size:13px;color:#aaa'></div></div>"
"<div class='card'><h2>控制</h2><div class='grid'>"
"<button class='g' onclick=\"cmd('start')\">▶ 启动</button>"
"<button class='y' onclick=\"cmd('pause')\">⏸ 暂停</button>"
"<button class='r' onclick=\"cmd('stop')\">⏹ 停止</button>"
"<button class='b' onclick=\"cmd('calib')\">🎯 校准</button>"
"<button class='r' onclick=\"cmd('estop')\">🛑 急停</button>"
"</div></div>"
"<div class='card'><h2>参数调节（拖动即生效，点保存存 NVS）</h2><div id='params'></div>"
"<button class='g' onclick='save()'>💾 保存参数</button>"
"<button class='y' onclick='reset()'>↺ 恢复默认</button></div>"
"<div class='card'><h2>单动作调试（待命时执行）</h2>"
"<div class='row'><span>直行 mm</span><input type='number' id='dbg_mm' value='100' style='width:80px'><button class='b' onclick=\"act('straight',document.getElementById('dbg_mm').value)\">直行</button></div>"
"<div class='grid'>"
"<button class='b' onclick=\"act('turn90',0)\">右转90°</button>"
"<button class='b' onclick=\"act('turn180',0)\">掉头180°</button>"
"<button class='b' onclick=\"act('arc_right',0)\">差动右转(圆弧)</button>"
"<button class='y' onclick=\"act('servo_down',0)\">舵机降</button>"
"<button class='y' onclick=\"act('servo_up',0)\">舵机抬</button>"
"<button class='b' onclick=\"act('exit',0)\">出站(全黑+圆弧)</button>"
"</div></div>"
"<div class='card'><h2>日志</h2><div id='log'></div></div>"
"<script>"
"/* [label,key,min,max,step,default] —— default 与 nvs_config.c fill_defaults 保持一致 */"
"const P=["
"['kp','kp',0,20,0.1,7.4],['ki','ki',0,1,0.01,0],['kd','kd',0,5,0.01,0],"
"['巡航速度','cruise',500,6000,100,3200],['校准速度','calib_speed',100,3000,100,500],['定位速度','park',100,2000,50,300],['加速度','accel',50,2000,50,400],"
"['圆弧快轮mm/s','arc',20,200,2,92],"
"['取货进入mm','bp_mm',0,600,5,200],['入站距离mm','bd_mm',0,600,5,200],['叉货偏移mm','po_mm',0,300,5,66],['卸货前进mm','df_mm',0,300,5,66],['叉回后退mm','pr_mm',0,300,5,66],['归位放回mm','rg_mm',0,300,5,66],"
"['转向90°','turn90',500,5000,50,1790],['转向180°','turn180',1000,10000,50,3581],['路口补偿','comp',500,3000,50,1520],"
"['放下角度','sp',0,180,5,0],['抬起角度','sd',0,180,5,180],"
"['卸货等待ms','dw',0,10000,100,2000],['圈间等待ms','lw',0,10000,100,2000]];"
"async function cmd(a){await fetch('/cmd?action='+a,{method:'POST'});}"
"async function act(n,p){await fetch('/cmd?action=act&name='+n+'&param='+p,{method:'POST'});}"
"async function setParam(k,v){await fetch('/param?'+k+'='+v,{method:'POST'});}"
"async function save(){await fetch('/save',{method:'POST'});}"
"async function reset(){for(const p of P)await setParam(p[1],p[5]);await save();}"   /* 用真实默认值，而非步进值 */
"const box=document.getElementById('params');"
"for(const p of P){box.insertAdjacentHTML('beforeend',"
"'<div class=\"row\"><span>'+p[0]+'</span><input type=\"range\" id=\"i_'+p[1]+'\" min=\"'+p[2]+'\" max=\"'+p[3]+'\" step=\"'+p[4]+'\" style=\"flex:1\"><input type=\"number\" id=\"n_'+p[1]+'\" step=\"'+p[4]+'\" style=\"width:72px\"></div>');"
"(function(p){const e=document.getElementById('i_'+p[1]),n=document.getElementById('n_'+p[1]);"
"e.oninput=()=>{n.value=e.value;setParam(p[1],e.value);};"
"e.onchange=()=>{setParam(p[1],e.value);save();};"
"n.onchange=()=>{e.value=n.value;setParam(p[1],n.value);save();};"
"e.value=p[5];n.value=p[5];})(p);}"
"async function loadParams(){try{const r=await fetch('/param');const j=await r.json();"
"for(const p of P){const e=document.getElementById('i_'+p[1]),n=document.getElementById('n_'+p[1]);"
"if(e&&j[p[1]]!==undefined){e.value=j[p[1]];n.value=j[p[1]];}}}"
"catch(err){setTimeout(loadParams,500);}}"   /* 刷新瞬间 httpd 忙则 500ms 重试，保证回读 */
"async function refresh(){const r=await fetch('/status');const j=await r.json();"
"document.getElementById('st').textContent=j.state+' · '+j.action;"
"document.getElementById('meta').textContent='速度 '+j.speed+'Hz | 位置 '+j.pos+' | 圈数 '+j.lap+' | 电量 '+j.batt+'格';"
"document.getElementById('sens').innerHTML=j.sensors.map(v=>'<div class=\"dot'+(v?' on':'')+'\"></div>').join('');"
"if(j.event&&j.event!==lastEv){lastEv=j.event;toast(j.event);}}"
"let lastEv='';"
"function toast(m){const d=document.createElement('div');"
"d.style.cssText='position:fixed;top:14px;left:50%;transform:translateX(-50%);background:#1a7f37;color:#fff;padding:10px 18px;border-radius:8px;z-index:99;font-size:14px;box-shadow:0 2px 10px rgba(0,0,0,.4)';"
"d.textContent=m;document.body.appendChild(d);setTimeout(()=>d.remove(),3500);}"
"setInterval(async()=>{refresh();const r=await fetch('/log');"
"document.getElementById('log').textContent=r.text();},500);"
"loadParams();refresh();"
"</script></body></html>";

/* ---------------- 状态快照 ---------------- */
typedef struct {
    char state[16];
    char action[16];
    uint32_t speed;
    int32_t pos;
    uint32_t lap;
    uint8_t batt;
    uint8_t sensors[5];
    char event[64];      /* 最近一次用户可见事件（Web 弹窗） */
} status_snap_t;

static status_snap_t s_status;
static httpd_handle_t s_srv = NULL;

/* s_status / s_log 由 display_task（写）与 httpd 任务（读）并发访问，用临界区保护 */
static portMUX_TYPE s_web_mux = portMUX_INITIALIZER_UNLOCKED;

/* ---------------- 日志环形缓冲 ---------------- */
#define LOG_BUF_LEN 50
#define LOG_LINE_LEN 128
static char s_log[LOG_BUF_LEN][LOG_LINE_LEN];
static int s_log_idx = 0;

void web_server_log(const char *fmt, ...)
{
    /* vsnprintf 在临界区外做（重函数；临界区会关本核中断，过长会延迟 RMT 续传 ISR），
       临界区内只做一次 memcpy 入环 */
    char line[LOG_LINE_LEN];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);

    portENTER_CRITICAL(&s_web_mux);
    memcpy(s_log[s_log_idx], line, LOG_LINE_LEN);
    s_log_idx = (s_log_idx + 1) % LOG_BUF_LEN;
    portEXIT_CRITICAL(&s_web_mux);
}

void web_server_update_status(const char *state_str, const char *action_str,
                              uint32_t speed_hz, int32_t pos_pulses,
                              uint32_t lap, uint8_t batt_level,
                              const bool sensor_states[5])
{
    portENTER_CRITICAL(&s_web_mux);
    snprintf(s_status.state, sizeof(s_status.state), "%s", state_str);   /* 保证 null 终止 */
    snprintf(s_status.action, sizeof(s_status.action), "%s", action_str);
    s_status.speed = speed_hz;
    s_status.pos = pos_pulses;
    s_status.lap = lap;
    s_status.batt = batt_level;
    for (int i = 0; i < 5; i++) s_status.sensors[i] = sensor_states[i] ? 1 : 0;
    portEXIT_CRITICAL(&s_web_mux);
}

void web_server_notify_event(const char *msg)
{
    if (!msg) return;
    portENTER_CRITICAL(&s_web_mux);
    snprintf(s_status.event, sizeof(s_status.event), "%s", msg);
    portEXIT_CRITICAL(&s_web_mux);
    ESP_LOGI(TAG, "EVENT: %s", msg);
}

runtime_params_t *web_server_get_params(void)
{
    return &g_params;
}

/* ---------------- HTTP handlers ---------------- */

static esp_err_t root_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_sendstr(req, s_ui_html);
    return ESP_OK;
}

static esp_err_t status_handler(httpd_req_t *req)
{
    char buf[256];
    status_snap_t snap;
    portENTER_CRITICAL(&s_web_mux);
    snap = s_status;   /* 快照复制，临界区内不做网络 IO */
    portEXIT_CRITICAL(&s_web_mux);
    httpd_resp_set_type(req, "application/json");
    snprintf(buf, sizeof(buf),
             "{\"state\":\"%s\",\"action\":\"%s\",\"speed\":%lu,\"pos\":%d,"
             "\"lap\":%lu,\"batt\":%u,\"sensors\":[%d,%d,%d,%d,%d],\"event\":\"%s\"}",
             snap.state, snap.action, (unsigned long)snap.speed, (int)snap.pos,
             (unsigned long)snap.lap, snap.batt,
             snap.sensors[0], snap.sensors[1], snap.sensors[2],
             snap.sensors[3], snap.sensors[4], snap.event);
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

static esp_err_t cmd_handler(httpd_req_t *req)
{
    char buf[64] = {0};
    char action[16] = {0};
    if (httpd_req_get_url_query_str(req, buf, sizeof(buf)) == ESP_OK) {
        httpd_query_key_value(buf, "action", action, sizeof(action));
    }
    if (!strcmp(action, "start"))  { state_machine_post_event(SM_EVENT_START);  web_server_log("CMD: start"); }
    else if (!strcmp(action, "pause")) { state_machine_post_event(SM_EVENT_PAUSE); web_server_log("CMD: pause"); }
    else if (!strcmp(action, "stop"))  { state_machine_post_event(SM_EVENT_STOP);   web_server_log("CMD: stop"); }
    else if (!strcmp(action, "calib")) { state_machine_post_event(SM_EVENT_CALIB);  web_server_log("CMD: calib"); }
    else if (!strcmp(action, "estop")) { state_machine_post_event(SM_EVENT_ESTOP);  web_server_log("CMD: estop"); }
    else if (!strcmp(action, "act")) {
        /* 单动作调试：/cmd?action=act&name=straight&param=100（param 单位 mm） */
        char name[16] = {0};
        char pv[16] = {0};
        httpd_query_key_value(buf, "name", name, sizeof(name));
        httpd_query_key_value(buf, "param", pv, sizeof(pv));
        if (name[0]) {
            state_machine_queue_action(name, (int32_t)atoi(pv));
            web_server_log("CMD: act %s=%s", name, pv);
        }
    }
    else { web_server_log("CMD: unknown [%s]", action); }
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

static esp_err_t param_handler(httpd_req_t *req)
{
    char q[80] = {0};
    if (httpd_req_get_url_query_str(req, q, sizeof(q)) != ESP_OK) {
        httpd_resp_sendstr(req, "err");
        return ESP_OK;
    }
    /* q 形如 "key=value" */
    char key[24] = {0};
    char val[32] = {0};
    if (sscanf(q, "%23[^=]=%31s", key, val) != 2) {
        httpd_resp_sendstr(req, "err");
        return ESP_OK;
    }

    /* 快照-修改-写回：避免逐字段写 g_params 造成跨字段组合撕裂（#6） */
    runtime_params_t p = g_params;
    bool ok = true;
    if      (!strcmp(key, "kp"))     { p.pid_kp = (float)atof(val); }
    else if (!strcmp(key, "ki"))     { p.pid_ki = (float)atof(val); }
    else if (!strcmp(key, "kd"))     { p.pid_kd = (float)atof(val); }
    else if (!strcmp(key, "cruise")) { p.cruise_speed = (uint32_t)atoi(val); }
    else if (!strcmp(key, "calib_speed")) { p.calib_speed = (uint32_t)atoi(val); }
    else if (!strcmp(key, "park"))   { p.park_speed = (uint32_t)atoi(val); }
    else if (!strcmp(key, "accel"))  { p.accel_rate = (uint32_t)atoi(val); }
    else if (!strcmp(key, "arc"))    { p.arc_speed_mms = (uint16_t)atoi(val); }
    else if (!strcmp(key, "bp_mm"))  { p.branch_pickup_mm = (int32_t)atoi(val); }
    else if (!strcmp(key, "bd_mm"))  { p.branch_dropoff_mm = (int32_t)atoi(val); }
    else if (!strcmp(key, "po_mm"))  { p.pickup_offset_mm = (int32_t)atoi(val); }
    else if (!strcmp(key, "df_mm"))  { p.dropoff_forward_mm = (int32_t)atoi(val); }
    else if (!strcmp(key, "pr_mm"))  { p.pickup_return_mm = (int32_t)atoi(val); }
    else if (!strcmp(key, "rg_mm"))  { p.return_goods_mm = (int32_t)atoi(val); }
    else if (!strcmp(key, "turn90")) { p.turn_90 = (int32_t)atoi(val); }
    else if (!strcmp(key, "turn180")){ p.turn_180 = (int32_t)atoi(val); }
    else if (!strcmp(key, "comp"))   { p.sensor_axle_comp = (int32_t)atoi(val); }
    else if (!strcmp(key, "sp"))     { p.servo_pickup = (int16_t)atoi(val); }
    else if (!strcmp(key, "sd"))     { p.servo_putdown = (int16_t)atoi(val); }
    else if (!strcmp(key, "dw"))     { p.dropoff_wait_ms = (uint16_t)atoi(val); }
    else if (!strcmp(key, "lw"))     { p.loop_wait_ms = (uint16_t)atoi(val); }
    else { ok = false; }

    if (ok) {
        g_params = p;   /* 一次性写回 */
        line_follower_set_pid(g_params.pid_kp, g_params.pid_ki, g_params.pid_kd);
        web_server_log("PARAM %s=%s", key, val);
    }
    httpd_resp_sendstr(req, ok ? "ok" : "err");
    return ESP_OK;
}

/** GET /param：返回全部运行时参数 JSON（Web 页面加载时回填滑块） */
static esp_err_t param_get_handler(httpd_req_t *req)
{
    char buf[512];
    httpd_resp_set_type(req, "application/json");
    snprintf(buf, sizeof(buf),
             "{\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,"
             "\"cruise\":%lu,\"calib_speed\":%lu,\"park\":%lu,\"accel\":%lu,\"arc\":%u,"
             "\"bp_mm\":%ld,\"bd_mm\":%ld,\"po_mm\":%ld,\"df_mm\":%ld,\"pr_mm\":%ld,\"rg_mm\":%ld,"
             "\"turn90\":%ld,\"turn180\":%ld,\"comp\":%ld,"
             "\"sp\":%d,\"sd\":%d,\"dw\":%u,\"lw\":%u}",
             (double)g_params.pid_kp, (double)g_params.pid_ki, (double)g_params.pid_kd,
             (unsigned long)g_params.cruise_speed, (unsigned long)g_params.calib_speed,
             (unsigned long)g_params.park_speed, (unsigned long)g_params.accel_rate,
             (unsigned)g_params.arc_speed_mms,
             (long)g_params.branch_pickup_mm, (long)g_params.branch_dropoff_mm,
             (long)g_params.pickup_offset_mm, (long)g_params.dropoff_forward_mm,
             (long)g_params.pickup_return_mm, (long)g_params.return_goods_mm,
             (long)g_params.turn_90, (long)g_params.turn_180, (long)g_params.sensor_axle_comp,
             (int)g_params.servo_pickup, (int)g_params.servo_putdown,
             (unsigned)g_params.dropoff_wait_ms, (unsigned)g_params.loop_wait_ms);
    httpd_resp_sendstr(req, buf);
    return ESP_OK;
}

static esp_err_t save_handler(httpd_req_t *req)
{
    nvs_config_save(&g_params);
    web_server_log("PARAM saved to NVS");
    httpd_resp_sendstr(req, "ok");
    return ESP_OK;
}

static esp_err_t log_handler(httpd_req_t *req)
{
    /* 日志缓冲较大（约6.5KB），放堆上而非 httpd 栈（栈仅 8KB，防溢出重启） */
    char *out = malloc(LOG_BUF_LEN * (LOG_LINE_LEN + 1));
    if (!out) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no mem");
        return ESP_OK;
    }
    size_t used = 0;
    int head;
    portENTER_CRITICAL(&s_web_mux);
    head = s_log_idx;   /* 临界区内做快照拼接，保证环形缓冲一致 */
    for (int i = 0; i < LOG_BUF_LEN; i++) {
        int idx = (head + i) % LOG_BUF_LEN;
        if (s_log[idx][0] == 0) continue;
        used += (size_t)snprintf(out + used, LOG_BUF_LEN * (LOG_LINE_LEN + 1) - used, "%s\n", s_log[idx]);
        if (used >= LOG_BUF_LEN * (LOG_LINE_LEN + 1) - LOG_LINE_LEN) break;
    }
    portEXIT_CRITICAL(&s_web_mux);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_sendstr(req, out);
    free(out);
    return ESP_OK;
}

/* ---------------- WiFi AP ---------------- */

static void wifi_ap_init(void)
{
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t wc = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wc));

    wifi_config_t cfg = {
        .ap = {
            .ssid = WIFI_SSID,
            .ssid_len = strlen(WIFI_SSID),
            .password = WIFI_PASS,
            .max_connection = 4,
            .authmode = WIFI_AUTH_WPA2_PSK,
            .channel = 1,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "WiFi AP: %s / %s", WIFI_SSID, WIFI_PASS);
}

void web_server_start(void)
{
    if (s_srv) return;

    wifi_ap_init();

    httpd_config_t hc = HTTPD_DEFAULT_CONFIG();
    hc.stack_size = 8192;
    hc.uri_match_fn = httpd_uri_match_wildcard;
    if (httpd_start(&s_srv, &hc) != ESP_OK) {
        ESP_LOGE(TAG, "httpd start fail");
        return;
    }

    httpd_uri_t u_root   = { .uri = "/",        .method = HTTP_GET,  .handler = root_handler,   .user_ctx = NULL };
    httpd_uri_t u_status = { .uri = "/status",  .method = HTTP_GET,  .handler = status_handler, .user_ctx = NULL };
    httpd_uri_t u_cmd    = { .uri = "/cmd",     .method = HTTP_POST, .handler = cmd_handler,    .user_ctx = NULL };
    httpd_uri_t u_param  = { .uri = "/param",   .method = HTTP_POST, .handler = param_handler,  .user_ctx = NULL };
    httpd_uri_t u_param_g = { .uri = "/param",  .method = HTTP_GET,  .handler = param_get_handler, .user_ctx = NULL };
    httpd_uri_t u_save   = { .uri = "/save",    .method = HTTP_POST, .handler = save_handler,   .user_ctx = NULL };
    httpd_uri_t u_log    = { .uri = "/log",     .method = HTTP_GET,  .handler = log_handler,    .user_ctx = NULL };

    httpd_register_uri_handler(s_srv, &u_root);
    httpd_register_uri_handler(s_srv, &u_status);
    httpd_register_uri_handler(s_srv, &u_cmd);
    httpd_register_uri_handler(s_srv, &u_param);
    httpd_register_uri_handler(s_srv, &u_param_g);
    httpd_register_uri_handler(s_srv, &u_save);
    httpd_register_uri_handler(s_srv, &u_log);

    ESP_LOGI(TAG, "HTTP server ready (http://192.168.4.1)");
}

void web_server_stop(void)
{
    if (s_srv) {
        httpd_stop(s_srv);
        s_srv = NULL;
    }
}
