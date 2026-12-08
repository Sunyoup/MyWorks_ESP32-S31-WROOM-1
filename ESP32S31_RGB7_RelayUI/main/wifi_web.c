// Wi-Fi STA (SSID·비밀번호는 NVS 저장) + 웹서버 (index.html + WebSocket 실시간 상태)
//
// - LVGL 은 건드리지 않음. 화면은 wifi_state()/wifi_ip_str() 등을 LVGL 타이머에서 읽어 감
// - 웹 ↔ 보드: WebSocket "/ws"
//     보드 → 브라우저: {"r":릴레이,"i":입력,"on":true/false,"ok":n,"err":n}  (상태가 바뀔 때마다, 접속 직후 1번)
//     브라우저 → 보드: "S<1~4>=<0|1>" 릴레이 하나,  "A=<0|1>" 모두
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs.h"
#include "esp_http_server.h"
#include "app_shared.h"

static const char *TAG = "wifi_web";

#define NVS_NS          "wifi_cfg"
#define MAX_RETRY       8           // 연속 실패 후 FAILED, RETRY_LATER_MS 뒤 다시
#define RETRY_LATER_MS  15000
#define SCAN_MAX        20

static volatile wifi_st_t s_state = WIFI_ST_NONE;
static char s_ssid[33], s_pass[65], s_ip[16];
static int s_retries;
static bool s_auto = true;          // false = 사용자가 Disconnect (NVS "auto" 에 저장)
static volatile bool s_paused;      // 스캔·설정 바꾸는 동안 자동 재연결 멈춤
static esp_timer_handle_t s_retry_timer;
static esp_netif_t *s_netif;
static httpd_handle_t s_server;

static volatile int s_scan_state;   // 0 없음, 1 스캔 중, 2 끝(결과 대기)
static char s_scan_ssid[SCAN_MAX][33];
static int8_t s_scan_rssi[SCAN_MAX];
static int s_scan_count;

/* ---------------- NVS ---------------- */
static void nvs_load(void)
{
    nvs_handle_t h;
    s_ssid[0] = s_pass[0] = 0;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) return;
    size_t n = sizeof(s_ssid);
    nvs_get_str(h, "ssid", s_ssid, &n);
    n = sizeof(s_pass);
    nvs_get_str(h, "pass", s_pass, &n);
    uint8_t a = 1;
    nvs_get_u8(h, "auto", &a);
    s_auto = a;
    nvs_close(h);
}

static void nvs_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_str(h, "ssid", s_ssid);
    nvs_set_str(h, "pass", s_pass);
    nvs_set_u8(h, "auto", s_auto);
    nvs_commit(h);
    nvs_close(h);
}

/* ---------------- 웹서버 ---------------- */
extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

static esp_err_t root_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, index_html_start, index_html_end - index_html_start);
}

// JSON 문자열 안에 넣을 수 있게 " 와 \ 를 이스케이프, 제어 문자는 뺌
static void json_str(char *out, int n, const char *in)
{
    int k = 0;
    for (; *in && k < n - 3; in++) {
        if (*in == '"' || *in == '\\') out[k++] = '\\';
        if ((unsigned char)*in >= 0x20) out[k++] = *in;
    }
    out[k] = 0;
}

static int state_json(char *buf, int n)
{
    char nm[4][40];
    for (int i = 0; i < 4; i++) json_str(nm[i], sizeof(nm[i]), app_name(i));
    return snprintf(buf, n, "{\"r\":%u,\"i\":%u,\"on\":%s,\"ok\":%lu,\"err\":%lu,"
                    "\"n\":[\"%s\",\"%s\",\"%s\",\"%s\"]}",
                    app_relays(), app_inputs(), app_online() ? "true" : "false",
                    (unsigned long)app_ok_count(), (unsigned long)app_err_count(),
                    nm[0], nm[1], nm[2], nm[3]);
}

static void ws_send_fd(int fd)
{
    char buf[320];
    httpd_ws_frame_t f = {.type = HTTPD_WS_TYPE_TEXT, .payload = (uint8_t *)buf};
    f.len = state_json(buf, sizeof(buf));
    httpd_ws_send_frame_async(s_server, fd, &f);
}

// 웹서버 태스크 안에서 실행됨 (httpd_queue_work)
static void broadcast_work(void *arg)
{
    size_t n = 16;
    int fds[16];
    if (httpd_get_client_list(s_server, &n, fds) != ESP_OK) return;
    for (int i = 0; i < (int)n; i++) {
        if (httpd_ws_get_fd_info(s_server, fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) ws_send_fd(fds[i]);
    }
}

static void send_one_work(void *arg)
{
    ws_send_fd((int)(intptr_t)arg);
}

void web_notify(void)
{
    if (s_server) httpd_queue_work(s_server, broadcast_work, NULL);
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    // IDF v6.1 은 핸드셰이크를 서버가 처리해서 여기로 GET 이 오지 않음 → 브라우저가 접속 직후 "?" 로 상태 요청
    if (req->method == HTTP_GET) {
        ESP_LOGI(TAG, "웹 클라이언트 접속 (fd %d)", httpd_req_to_sockfd(req));
        httpd_queue_work(req->handle, send_one_work, (void *)(intptr_t)httpd_req_to_sockfd(req));
        return ESP_OK;
    }
    uint8_t buf[33];
    httpd_ws_frame_t f = {.type = HTTPD_WS_TYPE_TEXT, .payload = buf};
    esp_err_t err = httpd_ws_recv_frame(req, &f, 0);        // 길이만 먼저
    if (err != ESP_OK) return err;
    if (f.len == 0 || f.len >= sizeof(buf)) return ESP_OK;
    err = httpd_ws_recv_frame(req, &f, f.len);
    if (err != ESP_OK) return err;
    buf[f.len] = 0;
    int ch, on;
    if (sscanf((char *)buf, "S%d=%d", &ch, &on) == 2 && ch >= 1 && ch <= 4) {
        ESP_LOGI(TAG, "웹: 릴레이 %d %s", ch, on ? "ON" : "OFF");
        app_cmd_set(ch - 1, on);
    } else if (sscanf((char *)buf, "A=%d", &on) == 1) {
        ESP_LOGI(TAG, "웹: 모두 %s", on ? "ON" : "OFF");
        app_cmd_all(on);
    } else if (buf[0] == '?') {
        ws_send_fd(httpd_req_to_sockfd(req));
    }
    return ESP_OK;
}

static void web_start(void)
{
    if (s_server) return;
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.lru_purge_enable = true;        // 오래된 연결을 정리해 새 브라우저 접속 허용
    if (httpd_start(&s_server, &cfg) != ESP_OK) {
        ESP_LOGE(TAG, "웹서버 시작 실패");
        s_server = NULL;
        return;
    }
    httpd_uri_t root = {.uri = "/", .method = HTTP_GET, .handler = root_get};
    httpd_uri_t ws = {.uri = "/ws", .method = HTTP_GET, .handler = ws_handler, .is_websocket = true};
    httpd_register_uri_handler(s_server, &root);
    httpd_register_uri_handler(s_server, &ws);
    ESP_LOGI(TAG, "웹서버 시작: http://%s/", s_ip);
}

/* ---------------- Wi-Fi ---------------- */
static void do_connect(void)
{
    s_state = WIFI_ST_CONNECTING;
    esp_wifi_connect();
}

static void retry_later_cb(void *arg)
{
    if (s_state == WIFI_ST_FAILED && !s_paused && s_ssid[0]) {
        s_retries = 0;
        ESP_LOGI(TAG, "다시 연결 시도: %s", s_ssid);
        do_connect();
    }
}

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        if (s_ssid[0] && s_auto) do_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = data;
        s_ip[0] = 0;
        if (!s_auto) {                          // 사용자가 끊음
            s_state = WIFI_ST_OFF;
            return;
        }
        if (s_paused || !s_ssid[0]) {
            if (s_state != WIFI_ST_NONE) s_state = s_ssid[0] ? WIFI_ST_CONNECTING : WIFI_ST_NONE;
            return;
        }
        if (s_retries < MAX_RETRY) {
            s_retries++;
            ESP_LOGW(TAG, "연결 끊김/실패 (이유 %d), 재시도 %d/%d", d->reason, s_retries, MAX_RETRY);
            do_connect();
        } else {
            s_state = WIFI_ST_FAILED;
            ESP_LOGW(TAG, "연결 실패 → %d초 뒤 다시", RETRY_LATER_MS / 1000);
            esp_timer_start_once(s_retry_timer, RETRY_LATER_MS * 1000ULL);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&e->ip_info.ip));
        s_retries = 0;
        s_state = WIFI_ST_CONNECTED;
        ESP_LOGI(TAG, "IP 받음: %s (SSID %s)", s_ip, s_ssid);
        web_start();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_SCAN_DONE) {
        static wifi_ap_record_t recs[SCAN_MAX];
        uint16_t n = SCAN_MAX;
        esp_wifi_scan_get_ap_records(&n, recs);
        int cnt = 0;
        for (int i = 0; i < n && cnt < SCAN_MAX; i++) {
            if (!recs[i].ssid[0]) continue;                 // 숨김 SSID 제외
            bool dup = false;
            for (int k = 0; k < cnt; k++) dup |= !strcmp(s_scan_ssid[k], (char *)recs[i].ssid);
            if (dup) continue;                              // 같은 이름(여러 AP) 하나만
            strlcpy(s_scan_ssid[cnt], (char *)recs[i].ssid, 33);
            s_scan_rssi[cnt] = recs[i].rssi;
            cnt++;
        }
        s_scan_count = cnt;
        s_scan_state = 2;
        ESP_LOGI(TAG, "스캔 끝: %d 개", cnt);
    }
}

void wifi_web_init(void)
{
    nvs_load();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    s_netif = esp_netif_create_default_wifi_sta();
    esp_netif_set_hostname(s_netif, "s31-relay");
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL));
    const esp_timer_create_args_t targs = {.callback = retry_later_cb, .name = "wifi_retry"};
    ESP_ERROR_CHECK(esp_timer_create(&targs, &s_retry_timer));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));   // 설정은 우리 NVS 영역에만 저장
    if (s_ssid[0]) {
        wifi_config_t wc = {0};
        strlcpy((char *)wc.sta.ssid, s_ssid, sizeof(wc.sta.ssid));
        strlcpy((char *)wc.sta.password, s_pass, sizeof(wc.sta.password));
        esp_wifi_set_config(WIFI_IF_STA, &wc);
        if (s_auto) {
            s_state = WIFI_ST_CONNECTING;
            ESP_LOGI(TAG, "저장된 SSID 로 연결: %s", s_ssid);
        } else {
            s_state = WIFI_ST_OFF;
            ESP_LOGI(TAG, "Wi-Fi 꺼짐 (사용자가 Disconnect, SSID %s 저장됨)", s_ssid);
        }
    } else {
        s_state = WIFI_ST_NONE;
        ESP_LOGI(TAG, "저장된 SSID 없음 → 화면의 Wi-Fi 버튼으로 설정");
    }
    ESP_ERROR_CHECK(esp_wifi_start());
}

void wifi_connect_new(const char *ssid, const char *pass)
{
    strlcpy(s_ssid, ssid, sizeof(s_ssid));
    strlcpy(s_pass, pass, sizeof(s_pass));
    s_auto = true;
    nvs_save();
    s_paused = true;                    // 바꾸는 동안 이벤트 처리기가 옛 설정으로 재연결하지 않게
    esp_timer_stop(s_retry_timer);
    esp_wifi_disconnect();
    wifi_config_t wc = {0};
    strlcpy((char *)wc.sta.ssid, s_ssid, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, s_pass, sizeof(wc.sta.password));
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wc);
    ESP_LOGI(TAG, "새 SSID 저장·연결: %s (%s)", s_ssid, esp_err_to_name(err));
    s_retries = 0;
    s_paused = false;
    do_connect();
}

void wifi_disconnect_user(void)
{
    s_auto = false;
    nvs_save();
    s_paused = false;
    esp_timer_stop(s_retry_timer);
    esp_wifi_disconnect();
    s_ip[0] = 0;
    s_state = WIFI_ST_OFF;
    ESP_LOGI(TAG, "사용자가 Disconnect (자동 재연결 멈춤, 재부팅해도 유지)");
}

void wifi_resume(void)
{
    if (s_paused) {
        s_paused = false;
        if (s_auto && s_ssid[0] && s_state != WIFI_ST_CONNECTED) {
            s_retries = 0;
            do_connect();
        }
    }
}

void wifi_scan_async(void)
{
    s_scan_state = 1;
    if (s_state != WIFI_ST_CONNECTED) {         // 연결 시도 중엔 스캔이 거부되므로 잠시 멈춤
        s_paused = true;
        esp_timer_stop(s_retry_timer);
        esp_wifi_disconnect();
        vTaskDelay(pdMS_TO_TICKS(150));
    }
    esp_err_t err = esp_wifi_scan_start(NULL, false);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "스캔 시작 실패 (%s)", esp_err_to_name(err));
        s_scan_count = 0;
        s_scan_state = 2;
    }
}

int wifi_scan_results(char ssids[][33], int8_t *rssi, int max)
{
    if (s_scan_state != 2) return -1;
    int n = s_scan_count < max ? s_scan_count : max;
    for (int i = 0; i < n; i++) {
        strlcpy(ssids[i], s_scan_ssid[i], 33);
        rssi[i] = s_scan_rssi[i];
    }
    s_scan_state = 0;
    return n;
}

wifi_st_t wifi_state(void) { return s_state; }
void wifi_saved_ssid(char *out, int n) { strlcpy(out, s_ssid, n); }
void wifi_saved_pass(char *out, int n) { strlcpy(out, s_pass, n); }
void wifi_ip_str(char *out, int n) { strlcpy(out, s_ip, n); }
