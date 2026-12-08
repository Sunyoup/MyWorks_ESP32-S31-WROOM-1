/*
 * Modbus RTU 4채널 릴레이를 LVGL 터치 화면으로 제어
 * 보드: Waveshare ESP32-S3-Touch-LCD-7 (모듈을 S31 로 교체), 800x480 RGB LCD + GT911
 *
 * - LCD·LVGL·터치 연결은 ESP32S31_RGB7_LVGL 과 같음 (PCLK 20MHz, double FB DIRECT, 코어 1)
 * - RS485: UART1 TX GPIO1 / RX GPIO0 (보드 자동 송수신 전환), 9600 8N1, 릴레이 주소 1
 * - 릴레이 모듈 (Note.txt 46절): 쓰기 0x05 코일 0~3 FF00/0000, 읽기 0x01·0x02 는 반드시 8개 단위
 * - Modbus 태스크(코어 0): 300ms 마다 릴레이·입력 상태 읽기 + 버튼 명령 처리 (LVGL 은 건드리지 않음)
 * - LVGL 타이머(100ms): 읽어 온 상태를 버튼·표시등에 반영 → 버튼 색은 "실제로 읽은" 릴레이 상태
 * - Wi-Fi STA + 웹서버 (wifi_web.c, index.html): 화면 오른쪽 위 Wi-Fi 버튼 → 설정 화면(스캔 목록, LVGL 터치 키보드),
 *   SSID·비밀번호는 NVS 저장. IP 를 받으면 웹서버 시작, 화면 오른쪽 아래에 접속 주소 표시.
 *   웹 ↔ 보드는 WebSocket: Modbus 로 읽은 상태가 바뀌면 모든 브라우저에 바로 전송 (화면·웹 어디서 바꾸든 양쪽 실시간 반영)
 * - 릴레이 이름: Rename 버튼 또는 릴레이 버튼 길게 누르기 → 이름 화면(터치 키보드), NVS 저장, 웹에도 바로 반영
 */
#include <stdio.h>
#include <sys/lock.h>
#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_touch_gt911.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "lvgl.h"
#include "driver/uart.h"
#include "freertos/queue.h"
#include <string.h>
#include "nvs_flash.h"
#include "nvs.h"
#include "app_shared.h"


static const char *TAG = "relay_ui";

#define LCD_W           800
#define LCD_H           480
#define LCD_PCLK_HZ     (20 * 1000 * 1000)  // 주사율 ≈ 49Hz (16MHz 는 39Hz, Waveshare 기본값)
#define BOUNCE_LINES    10
#define LVGL_TICK_MS    2

/* ---------------- CH422G (백라이트·LCD 리셋) ---------------- */
#define CH422G_OUT_VAL  0x1E    // EXIO1~4 High (터치 리셋 해제, 백라이트, LCD 리셋 해제, SD CS), EXIO5 Low (USB 쪽)
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t ch422g_out;

static void ch422g_write(uint8_t v)
{
    ESP_ERROR_CHECK(i2c_master_transmit(ch422g_out, &v, 1, 100));
}

static void ch422g_init(void)
{
    i2c_master_bus_handle_t bus;
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1, .sda_io_num = 35, .scl_io_num = 22,     // (S3 IO8, IO9)
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
    i2c_bus = bus;
    i2c_master_dev_handle_t sys, out;
    i2c_device_config_t dev_cfg = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .scl_speed_hz = 400000};
    dev_cfg.device_address = 0x24;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &sys));
    dev_cfg.device_address = 0x38;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &out));
    uint8_t v = 0x01;
    ESP_ERROR_CHECK(i2c_master_transmit(sys, &v, 1, 100));
    ch422g_out = out;
    ch422g_write(CH422G_OUT_VAL);
}

/* ---------------- GT911 터치 ---------------- */
#define PIN_TP_INT      2       // (S3 IO4). 리셋 때 Low → I2C 주소 0x5D

static esp_lcd_touch_handle_t touch_init(void)
{
    gpio_config_t io = {.pin_bit_mask = 1ULL << PIN_TP_INT, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&io);
    gpio_set_level(PIN_TP_INT, 0);
    ch422g_write(CH422G_OUT_VAL & ~0x02);   // EXIO1(터치 리셋) Low
    vTaskDelay(pdMS_TO_TICKS(20));
    ch422g_write(CH422G_OUT_VAL);           // 리셋 해제 (INT Low 유지 → 0x5D)
    vTaskDelay(pdMS_TO_TICKS(100));
    io.mode = GPIO_MODE_INPUT;
    gpio_config(&io);

    esp_lcd_panel_io_handle_t tp_io;
    esp_lcd_panel_io_i2c_config_t io_cfg = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    io_cfg.scl_speed_hz = 400000;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus, &io_cfg, &tp_io));
    esp_lcd_touch_config_t tp_cfg = {
        .x_max = 800, .y_max = 480,
        .rst_gpio_num = GPIO_NUM_NC, .int_gpio_num = GPIO_NUM_NC,
    };
    esp_lcd_touch_handle_t tp = NULL;
    esp_err_t err = esp_lcd_touch_new_i2c_gt911(tp_io, &tp_cfg, &tp);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GT911 초기화 실패 (%s) → 터치 없이 진행", esp_err_to_name(err));
        return NULL;
    }
    ESP_LOGI(TAG, "GT911 터치 OK");
    return tp;
}

static void touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    esp_lcd_touch_handle_t tp = lv_indev_get_user_data(indev);
    esp_lcd_touch_point_data_t pt;
    uint8_t cnt = 0;
    if (esp_lcd_touch_read_data(tp) == ESP_OK) {
        esp_lcd_touch_get_data(tp, &pt, &cnt, 1);
    }
    if (cnt > 0) {
        data->point.x = pt.x;
        data->point.y = pt.y;
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

/* ---------------- RGB 패널 ---------------- */
static const int data_pins[16] = {
    37, 45, 7, 6, 23,           // B3~B7  (S3 14, 38, 18, 17, 10)
    46, 61, 60, 40, 39, 38,     // G2~G7  (S3 39, 0, 45, 48, 47, 21)
    57, 56, 55, 54, 47,         // R3~R7  (S3 1, 2, 42, 41, 40)
};

static esp_lcd_panel_handle_t lcd_init(void)
{
    esp_lcd_rgb_panel_config_t cfg = {
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .timings = {
            .pclk_hz = LCD_PCLK_HZ, .h_res = LCD_W, .v_res = LCD_H,
            .hsync_pulse_width = 4, .hsync_back_porch = 8, .hsync_front_porch = 8,
            .vsync_pulse_width = 4, .vsync_back_porch = 8, .vsync_front_porch = 8,
            .flags.pclk_active_neg = 1,
        },
        .data_width = 16,
        .num_fbs = 2,
        .bounce_buffer_size_px = LCD_W * BOUNCE_LINES,
        .dma_burst_size = 64,
        .hsync_gpio_num = 21, .vsync_gpio_num = 20, .de_gpio_num = 3, .pclk_gpio_num = 5,
        .disp_gpio_num = -1,
        .flags.fb_in_psram = 1,
    };
    for (int i = 0; i < 16; i++) cfg.data_gpio_nums[i] = data_pins[i];
    esp_lcd_panel_handle_t panel = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&cfg, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    return panel;
}

/* ---------------- LVGL 연결 (IDF rgb_panel 예제의 double FB 방식) ---------------- */
static _lock_t lvgl_lock;
static TaskHandle_t lvgl_task;

static bool on_frame_buf_complete(esp_lcd_panel_handle_t panel, const esp_lcd_rgb_panel_event_data_t *ed, void *ctx)
{
    BaseType_t woken = pdFALSE;
    if (lvgl_task) vTaskNotifyGiveFromISR(lvgl_task, &woken);
    return woken == pdTRUE;
}

static void flush_wait_cb(lv_display_t *disp)
{
    // 패널이 이전 프레임버퍼를 더 이상 읽지 않을 때까지 대기한 뒤 그 버퍼에 다시 그림
    if (lv_display_flush_is_last(disp)) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
    lv_display_flush_ready(disp);
}

static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    if (!lv_display_flush_is_last(disp)) {
        lv_display_flush_ready(disp);
        return;
    }
    esp_lcd_panel_handle_t panel = lv_display_get_user_data(disp);
    ulTaskNotifyTake(pdTRUE, 0);
    // 드라이버 프레임버퍼 주소를 넘기면 복사 없이 교체됨
    esp_lcd_panel_draw_bitmap(panel, 0, 0, LCD_W, LCD_H, px_map);
}

static void tick_cb(void *arg)
{
    lv_tick_inc(LVGL_TICK_MS);
}

static void lvgl_task_fn(void *arg)
{
    ESP_LOGI(TAG, "LVGL 태스크 시작 (코어 %d)", xPortGetCoreID());
    while (1) {
        _lock_acquire(&lvgl_lock);
        uint32_t next = lv_timer_handler();
        _lock_release(&lvgl_lock);
        next = MAX(next, 1);
        next = MIN(next, 500);
        vTaskDelay(pdMS_TO_TICKS(next));
    }
}

/* ---------------- Modbus RTU 마스터 (RS485) ---------------- */
#define RS485_UART      UART_NUM_1
#define PIN_RS485_TX    1       // (S3 IO16)
#define PIN_RS485_RX    0       // (S3 IO15)
#define MB_BAUD         9600
#define MB_ADDR         1
#define MB_POLL_MS      300

typedef enum { CMD_SET, CMD_ALL } cmd_type_t;
typedef struct { cmd_type_t type; uint8_t ch; bool on; } relay_cmd_t;

static QueueHandle_t cmd_q;
// Modbus 태스크가 쓰고 LVGL 타이머가 읽는 공유 상태
static volatile uint8_t g_relays = 0, g_inputs = 0;
static volatile bool g_online = false;
static volatile uint32_t g_ok = 0, g_err = 0;

static uint16_t mb_crc(const uint8_t *d, int n)
{
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

// 요청을 보내고 응답을 받음. 기대 길이·CRC·주소·기능코드가 맞으면 true
static bool mb_request(uint8_t fc, uint16_t reg, uint16_t val, uint8_t *rsp, int expect)
{
    uint8_t req[8] = {MB_ADDR, fc, reg >> 8, reg & 0xFF, val >> 8, val & 0xFF};
    uint16_t crc = mb_crc(req, 6);
    req[6] = crc & 0xFF;
    req[7] = crc >> 8;
    uart_flush_input(RS485_UART);
    uart_write_bytes(RS485_UART, req, 8);
    uart_wait_tx_done(RS485_UART, pdMS_TO_TICKS(50));
    int n = uart_read_bytes(RS485_UART, rsp, expect, pdMS_TO_TICKS(100));
    bool ok = n == expect && rsp[0] == MB_ADDR && rsp[1] == fc &&
              mb_crc(rsp, n - 2) == (rsp[n - 2] | (rsp[n - 1] << 8));
    if (ok) g_ok++; else g_err++;
    return ok;
}

static bool relay_write(uint8_t ch, bool on)
{
    uint8_t rsp[8];
    return mb_request(0x05, ch, on ? 0xFF00 : 0x0000, rsp, 8);     // 정상 응답 = 같은 프레임
}

// 8개 단위로 읽음 (4개로 읽으면 이 모듈은 데이터 바이트가 빠진 응답을 보냄)
static bool read_bits(uint8_t fc, uint8_t *out)
{
    uint8_t rsp[6];
    if (!mb_request(fc, 0x0000, 8, rsp, 6) || rsp[2] != 1) return false;
    *out = rsp[3] & 0x0F;
    return true;
}

static void modbus_task(void *arg)
{
    uart_config_t cfg = {
        .baud_rate = MB_BAUD, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(RS485_UART, 512, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RS485_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(RS485_UART, PIN_RS485_TX, PIN_RS485_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "Modbus 시작: %d bps, 주소 %d (코어 %d)", MB_BAUD, MB_ADDR, xPortGetCoreID());

    int fails = 0;
    uint8_t prev_r = 0xFF, prev_in = 0xFF;
    while (1) {
        relay_cmd_t c;
        // 명령이 있으면 바로 처리, 없으면 MB_POLL_MS 뒤 상태 읽기
        while (xQueueReceive(cmd_q, &c, pdMS_TO_TICKS(MB_POLL_MS)) == pdTRUE) {
            if (c.type == CMD_SET) {
                bool ok = relay_write(c.ch, c.on);
                ESP_LOGI(TAG, "릴레이 %d %s %s", c.ch + 1, c.on ? "ON" : "OFF", ok ? "OK" : "실패");
            } else {
                for (int i = 0; i < 4; i++) relay_write(i, c.on);
                ESP_LOGI(TAG, "모두 %s", c.on ? "ON" : "OFF");
            }
            if (uxQueueMessagesWaiting(cmd_q) == 0) break;  // 명령을 다 처리하면 곧바로 상태 읽기
        }
        uint8_t r, in;
        bool ok1 = read_bits(0x01, &r);
        vTaskDelay(pdMS_TO_TICKS(5));
        bool ok2 = read_bits(0x02, &in);
        if (ok1) g_relays = r;
        if (ok2) g_inputs = in;
        fails = (ok1 && ok2) ? 0 : fails + 1;
        bool online = fails < 3;                            // 세 번 연속 실패하면 오프라인
        if (online != g_online) ESP_LOGW(TAG, "Modbus %s", online ? "연결됨" : "응답 없음");
        bool changed = online != g_online || (ok1 && r != prev_r) || (ok2 && in != prev_in);
        g_online = online;
        if (ok1) prev_r = r;
        if (ok2) prev_in = in;
        if (changed) web_notify();                          // 바뀐 상태를 모든 웹 브라우저에 바로 전송
    }
}

static void send_cmd(cmd_type_t type, uint8_t ch, bool on)
{
    relay_cmd_t c = {.type = type, .ch = ch, .on = on};
    xQueueSend(cmd_q, &c, 0);
}

// 웹 모듈(wifi_web.c)용
uint8_t  app_relays(void)     { return g_relays; }
uint8_t  app_inputs(void)     { return g_inputs; }
bool     app_online(void)     { return g_online; }
uint32_t app_ok_count(void)   { return g_ok; }
uint32_t app_err_count(void)  { return g_err; }
void     app_cmd_set(int ch, bool on) { if (ch >= 0 && ch < 4) send_cmd(CMD_SET, ch, on); }
void     app_cmd_all(bool on) { send_cmd(CMD_ALL, 0, on); }

/* ---- 릴레이 이름 (NVS "relay" 네임스페이스 n1~n4) ---- */
#define RELAY_NAME_MAX 16
static char g_names[4][RELAY_NAME_MAX + 1];

const char *app_name(int ch) { return (ch >= 0 && ch < 4) ? g_names[ch] : ""; }

static void names_load(void)
{
    nvs_handle_t h;
    bool opened = nvs_open("relay", NVS_READONLY, &h) == ESP_OK;
    for (int i = 0; i < 4; i++) {
        size_t n = sizeof(g_names[i]);
        char key[4] = {'n', (char)('1' + i), 0};
        if (!opened || nvs_get_str(h, key, g_names[i], &n) != ESP_OK || !g_names[i][0])
            snprintf(g_names[i], sizeof(g_names[i]), "RELAY %d", i + 1);
    }
    if (opened) nvs_close(h);
}

static void names_save(void)
{
    nvs_handle_t h;
    if (nvs_open("relay", NVS_READWRITE, &h) != ESP_OK) return;
    for (int i = 0; i < 4; i++) {
        char key[4] = {'n', (char)('1' + i), 0};
        nvs_set_str(h, key, g_names[i]);
    }
    nvs_commit(h);
    nvs_close(h);
}

/* ---------------- 화면 (LVGL) ---------------- */
static lv_obj_t *btn_relay[4], *lbl_relay[4], *led_in[4], *lbl_status, *lbl_url;
static lv_obj_t *scr_main, *scr_wifi;

static void relay_btn_cb(lv_event_t *e)
{
    int ch = (int)(intptr_t)lv_event_get_user_data(e);
    bool now_on = (g_relays >> ch) & 1;
    send_cmd(CMD_SET, ch, !now_on);         // 현재 읽은 상태의 반대로
}

static void all_btn_cb(lv_event_t *e)
{
    send_cmd(CMD_ALL, 0, (bool)(intptr_t)lv_event_get_user_data(e));
}

static lv_obj_t *make_btn(lv_obj_t *parent, int x, int y, int w, int h, const char *txt, lv_color_t col,
                          lv_event_cb_t cb, void *ud, lv_obj_t **lbl_out)
{
    lv_obj_t *b = lv_button_create(parent);
    lv_obj_set_pos(b, x, y);
    lv_obj_set_size(b, w, h);
    lv_obj_set_style_bg_color(b, col, 0);
    lv_obj_set_style_radius(b, 16, 0);
    if (cb) lv_obj_add_event_cb(b, cb, LV_EVENT_CLICKED, ud);
    lv_obj_t *l = lv_label_create(b);
    lv_label_set_text(l, txt);
    lv_obj_set_style_text_align(l, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(l);
    if (lbl_out) *lbl_out = l;
    return b;
}

static void ui_update_cb(lv_timer_t *t)
{
    uint8_t r = g_relays, in = g_inputs;
    bool online = g_online;
    for (int i = 0; i < 4; i++) {
        bool on = (r >> i) & 1;
        lv_obj_set_style_bg_color(btn_relay[i], !online ? lv_color_hex(0x7a3a3a)
                                              : on ? lv_color_hex(0x22a045) : lv_color_hex(0x55595f), 0);
        lv_label_set_text_fmt(lbl_relay[i], "%s\n%s", g_names[i], !online ? "--" : on ? "ON" : "OFF");
        lv_obj_set_style_text_font(lbl_relay[i], strlen(g_names[i]) > 9 ? &lv_font_montserrat_24 : &lv_font_montserrat_32, 0);
        if ((in >> i) & 1) lv_led_on(led_in[i]); else lv_led_off(led_in[i]);
    }
    lv_label_set_text_fmt(lbl_status, "%s   addr %d, %d bps   relays 0x%X  inputs 0x%X   ok %lu  err %lu",
                          online ? LV_SYMBOL_OK " Modbus OK" : LV_SYMBOL_WARNING " No response",
                          MB_ADDR, MB_BAUD, r, in, (unsigned long)g_ok, (unsigned long)g_err);
    lv_obj_set_style_text_color(lbl_status, online ? lv_color_hex(0x7CFC9A) : lv_color_hex(0xFF7070), 0);

    // 설정 화면 위쪽: 현재 연결 상태
    extern lv_obj_t *lbl_wifi_now;
    if (lbl_wifi_now) {
        char ip2[16], ss2[33];
        wifi_ip_str(ip2, sizeof(ip2));
        wifi_saved_ssid(ss2, sizeof(ss2));
        wifi_st_t w = wifi_state();
        if (w == WIFI_ST_CONNECTED)       lv_label_set_text_fmt(lbl_wifi_now, "Now: %.32s  %s", ss2, ip2);
        else if (w == WIFI_ST_CONNECTING) lv_label_set_text_fmt(lbl_wifi_now, "Now: connecting %.32s", ss2);
        else if (w == WIFI_ST_FAILED)     lv_label_set_text(lbl_wifi_now, "Now: failed (retrying)");
        else if (w == WIFI_ST_OFF)        lv_label_set_text(lbl_wifi_now, "Now: disconnected");
        else                              lv_label_set_text(lbl_wifi_now, "Now: not set");
    }

    // 오른쪽 아래: Wi-Fi 상태 / 접속 주소
    char ip[16], ssid[33];
    wifi_ip_str(ip, sizeof(ip));
    wifi_saved_ssid(ssid, sizeof(ssid));
    switch (wifi_state()) {
    case WIFI_ST_CONNECTED:
        lv_label_set_text_fmt(lbl_url, LV_SYMBOL_WIFI "  http://%s/", ip);
        lv_obj_set_style_text_color(lbl_url, lv_color_hex(0x7CFC9A), 0);
        break;
    case WIFI_ST_CONNECTING:
        lv_label_set_text_fmt(lbl_url, LV_SYMBOL_REFRESH "  Wi-Fi: connecting to %s ...", ssid);
        lv_obj_set_style_text_color(lbl_url, lv_color_hex(0xFFD060), 0);
        break;
    case WIFI_ST_FAILED:
        lv_label_set_text_fmt(lbl_url, LV_SYMBOL_WARNING "  Wi-Fi: %s failed (retrying)", ssid);
        lv_obj_set_style_text_color(lbl_url, lv_color_hex(0xFF7070), 0);
        break;
    case WIFI_ST_OFF:
        lv_label_set_text(lbl_url, LV_SYMBOL_CLOSE "  Wi-Fi: off (tap Wi-Fi)");
        lv_obj_set_style_text_color(lbl_url, lv_color_hex(0xc8c8c8), 0);
        break;
    default:
        lv_label_set_text(lbl_url, LV_SYMBOL_WIFI "  Wi-Fi: not set (tap Wi-Fi)");
        lv_obj_set_style_text_color(lbl_url, lv_color_hex(0xc8c8c8), 0);
    }
}

/* ---------------- Wi-Fi 설정 화면 (LVGL 터치 키보드) ---------------- */
#define WSCAN_MAX 20
static lv_obj_t *ta_ssid, *ta_pass, *kb, *dd_scan, *btn_scan_lbl;
lv_obj_t *lbl_wifi_now;
static char scan_ssid[WSCAN_MAX][33];
static int8_t scan_rssi[WSCAN_MAX];
static int scan_n;
static lv_timer_t *scan_timer;

static void ta_focus_cb(lv_event_t *e)
{
    lv_keyboard_set_textarea(kb, lv_event_get_target(e));      // 누른 칸에 키보드 연결
}

static void scan_poll_cb(lv_timer_t *t)
{
    int n = wifi_scan_results(scan_ssid, scan_rssi, WSCAN_MAX);
    if (n < 0) return;                                           // 아직 스캔 중
    lv_timer_delete(scan_timer);
    scan_timer = NULL;
    scan_n = n;
    static char opts[WSCAN_MAX * 64];
    opts[0] = 0;
    for (int i = 0; i < n; i++) {
        char line[64];
        snprintf(line, sizeof(line), "%s%.32s  (%d)", i ? "\n" : "", scan_ssid[i], (int)scan_rssi[i]);
        strlcat(opts, line, sizeof(opts));
    }
    lv_dropdown_set_options(dd_scan, n ? opts : "(no AP found)");
    lv_dropdown_set_text(dd_scan, NULL);
    lv_label_set_text(btn_scan_lbl, LV_SYMBOL_REFRESH " Scan");
    if (n) lv_dropdown_open(dd_scan);
}

static void scan_btn_cb(lv_event_t *e)
{
    if (scan_timer) return;
    lv_label_set_text(btn_scan_lbl, "Scanning...");
    lv_dropdown_set_text(dd_scan, "Scanning...");
    wifi_scan_async();
    scan_timer = lv_timer_create(scan_poll_cb, 200, NULL);
}

static void dd_select_cb(lv_event_t *e)
{
    int i = lv_dropdown_get_selected(dd_scan);
    if (i >= 0 && i < scan_n) {
        lv_textarea_set_text(ta_ssid, scan_ssid[i]);
        lv_dropdown_set_text(dd_scan, scan_ssid[i]);
        lv_obj_add_state(ta_pass, LV_STATE_FOCUSED);
        lv_obj_remove_state(ta_ssid, LV_STATE_FOCUSED);
        lv_keyboard_set_textarea(kb, ta_pass);                  // 다음은 비밀번호 입력
    }
}

static void show_pw_cb(lv_event_t *e)
{
    lv_textarea_set_password_mode(ta_pass, !lv_obj_has_state(lv_event_get_target(e), LV_STATE_CHECKED));
}

static void connect_btn_cb(lv_event_t *e)
{
    const char *ssid = lv_textarea_get_text(ta_ssid);
    if (!ssid[0]) return;
    wifi_connect_new(ssid, lv_textarea_get_text(ta_pass));
    lv_screen_load(scr_main);
}

static void disconnect_btn_cb(lv_event_t *e)
{
    wifi_disconnect_user();
    lv_screen_load(scr_main);
}

static void back_btn_cb(lv_event_t *e)
{
    wifi_resume();                                               // 스캔 때문에 멈춘 재연결을 다시
    lv_screen_load(scr_main);
}

static void wifi_btn_cb(lv_event_t *e)
{
    char buf[65];
    wifi_saved_ssid(buf, sizeof(buf));
    lv_textarea_set_text(ta_ssid, buf);
    wifi_saved_pass(buf, sizeof(buf));
    lv_textarea_set_text(ta_pass, buf);
    lv_keyboard_set_textarea(kb, ta_ssid);
    lv_screen_load(scr_wifi);
}

static lv_obj_t *small_btn(lv_obj_t *parent, int x, int y, int w, int h, const char *txt, lv_color_t col,
                           lv_event_cb_t cb, lv_obj_t **lbl_out)
{
    lv_obj_t *l;
    lv_obj_t *b = make_btn(parent, x, y, w, h, txt, col, cb, NULL, &l);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    if (lbl_out) *lbl_out = l;
    return b;
}

static void wifi_screen_create(void)
{
    scr_wifi = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_wifi, lv_color_hex(0x15181d), 0);
    lv_obj_clear_flag(scr_wifi, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *t = lv_label_create(scr_wifi);
    lv_label_set_text(t, LV_SYMBOL_WIFI "  Wi-Fi Setup (STA)");
    lv_obj_set_style_text_font(t, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(t, lv_color_white(), 0);
    lv_obj_set_pos(t, 16, 14);
    lbl_wifi_now = lv_label_create(scr_wifi);              // 현재 상태 (메인 화면 타이머가 갱신)
    lv_obj_set_style_text_font(lbl_wifi_now, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(lbl_wifi_now, lv_color_hex(0x7CFC9A), 0);
    lv_obj_set_pos(lbl_wifi_now, 290, 18);
    lv_label_set_text(lbl_wifi_now, "");
    small_btn(scr_wifi, 670, 8, 114, 44, LV_SYMBOL_LEFT " Back", lv_color_hex(0x55595f), back_btn_cb, NULL);

    // 스캔 목록
    dd_scan = lv_dropdown_create(scr_wifi);
    lv_obj_set_pos(dd_scan, 16, 62);
    lv_obj_set_size(dd_scan, 600, 44);
    lv_obj_set_style_text_font(dd_scan, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_font(lv_dropdown_get_list(dd_scan), &lv_font_montserrat_20, 0);
    lv_dropdown_set_options(dd_scan, "(press Scan)");
    lv_dropdown_set_text(dd_scan, "Select AP (press Scan)");
    lv_obj_add_event_cb(dd_scan, dd_select_cb, LV_EVENT_VALUE_CHANGED, NULL);
    small_btn(scr_wifi, 630, 62, 154, 44, LV_SYMBOL_REFRESH " Scan", lv_color_hex(0x1f6fb5), scan_btn_cb, &btn_scan_lbl);

    // SSID / 비밀번호
    lv_obj_t *l1 = lv_label_create(scr_wifi);
    lv_label_set_text(l1, "SSID");
    lv_obj_set_style_text_color(l1, lv_color_hex(0xc8c8c8), 0);
    lv_obj_set_style_text_font(l1, &lv_font_montserrat_20, 0);
    lv_obj_set_pos(l1, 16, 124);
    ta_ssid = lv_textarea_create(scr_wifi);
    lv_textarea_set_one_line(ta_ssid, true);
    lv_textarea_set_max_length(ta_ssid, 32);
    lv_obj_set_pos(ta_ssid, 100, 114);
    lv_obj_set_size(ta_ssid, 516, 44);
    lv_obj_set_style_text_font(ta_ssid, &lv_font_montserrat_20, 0);
    lv_obj_add_event_cb(ta_ssid, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    lv_obj_t *l2 = lv_label_create(scr_wifi);
    lv_label_set_text(l2, "Pass");
    lv_obj_set_style_text_color(l2, lv_color_hex(0xc8c8c8), 0);
    lv_obj_set_style_text_font(l2, &lv_font_montserrat_20, 0);
    lv_obj_set_pos(l2, 16, 176);
    ta_pass = lv_textarea_create(scr_wifi);
    lv_textarea_set_one_line(ta_pass, true);
    lv_textarea_set_password_mode(ta_pass, true);
    lv_textarea_set_max_length(ta_pass, 64);
    lv_obj_set_pos(ta_pass, 100, 166);
    lv_obj_set_size(ta_pass, 400, 44);
    lv_obj_set_style_text_font(ta_pass, &lv_font_montserrat_20, 0);
    lv_obj_add_event_cb(ta_pass, ta_focus_cb, LV_EVENT_FOCUSED, NULL);

    lv_obj_t *cb = lv_checkbox_create(scr_wifi);
    lv_checkbox_set_text(cb, "Show");
    lv_obj_set_style_text_color(cb, lv_color_hex(0xc8c8c8), 0);
    lv_obj_set_style_text_font(cb, &lv_font_montserrat_20, 0);
    lv_obj_set_pos(cb, 512, 176);
    lv_obj_add_event_cb(cb, show_pw_cb, LV_EVENT_VALUE_CHANGED, NULL);
    small_btn(scr_wifi, 630, 114, 154, 44, LV_SYMBOL_OK " Connect", lv_color_hex(0x22a045), connect_btn_cb, NULL);
    small_btn(scr_wifi, 630, 166, 154, 44, LV_SYMBOL_CLOSE " Disconnect", lv_color_hex(0x8a3b3b), disconnect_btn_cb, NULL);

    // 터치 키보드 (위젯 데모와 같은 lv_keyboard)
    kb = lv_keyboard_create(scr_wifi);
    lv_obj_set_size(kb, LCD_W, 250);
    lv_obj_align(kb, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_text_font(kb, &lv_font_montserrat_20, 0);
    lv_keyboard_set_textarea(kb, ta_ssid);
}

/* ---------------- 릴레이 이름 화면 (터치 키보드) ---------------- */
static lv_obj_t *scr_name, *ta_name[4], *kb_name;

static void name_focus_cb(lv_event_t *e)
{
    lv_keyboard_set_textarea(kb_name, lv_event_get_target(e));
}

static void name_open(int focus)
{
    for (int i = 0; i < 4; i++) {
        lv_textarea_set_text(ta_name[i], g_names[i]);
        lv_obj_remove_state(ta_name[i], LV_STATE_FOCUSED);
    }
    lv_obj_add_state(ta_name[focus], LV_STATE_FOCUSED);
    lv_keyboard_set_textarea(kb_name, ta_name[focus]);
    lv_screen_load(scr_name);
}

static void rename_btn_cb(lv_event_t *e) { name_open(0); }

static void rename_long_cb(lv_event_t *e)
{
    name_open((int)(intptr_t)lv_event_get_user_data(e));     // 길게 누른 릴레이 칸부터
}

static void name_save_cb(lv_event_t *e)
{
    for (int i = 0; i < 4; i++) {
        const char *t = lv_textarea_get_text(ta_name[i]);
        while (*t == ' ') t++;                                  // 앞 공백 무시
        if (*t) strlcpy(g_names[i], t, sizeof(g_names[i]));
        else    snprintf(g_names[i], sizeof(g_names[i]), "RELAY %d", i + 1);   // 비우면 기본 이름
    }
    names_save();
    ESP_LOGI(TAG, "이름 저장: %s | %s | %s | %s", g_names[0], g_names[1], g_names[2], g_names[3]);
    web_notify();                                               // 웹에도 바로 새 이름
    lv_screen_load(scr_main);
}

static void name_back_cb(lv_event_t *e) { lv_screen_load(scr_main); }

static void name_screen_create(void)
{
    scr_name = lv_obj_create(NULL);
    lv_obj_set_style_bg_color(scr_name, lv_color_hex(0x15181d), 0);
    lv_obj_clear_flag(scr_name, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *t = lv_label_create(scr_name);
    lv_label_set_text(t, LV_SYMBOL_EDIT "  Relay Names (max 16)");
    lv_obj_set_style_text_font(t, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(t, lv_color_white(), 0);
    lv_obj_set_pos(t, 16, 14);
    small_btn(scr_name, 506, 8, 154, 44, LV_SYMBOL_SAVE " Save", lv_color_hex(0x22a045), name_save_cb, NULL);
    small_btn(scr_name, 670, 8, 114, 44, LV_SYMBOL_LEFT " Back", lv_color_hex(0x55595f), name_back_cb, NULL);
    for (int i = 0; i < 4; i++) {
        int x = (i % 2) ? 410 : 16, y = (i / 2) ? 128 : 70;
        lv_obj_t *l = lv_label_create(scr_name);
        lv_label_set_text_fmt(l, "%d", i + 1);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_24, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xc8c8c8), 0);
        lv_obj_set_pos(l, x, y + 10);
        ta_name[i] = lv_textarea_create(scr_name);
        lv_textarea_set_one_line(ta_name[i], true);
        lv_textarea_set_max_length(ta_name[i], RELAY_NAME_MAX);
        lv_obj_set_pos(ta_name[i], x + 28, y);
        lv_obj_set_size(ta_name[i], 346, 48);
        lv_obj_set_style_text_font(ta_name[i], &lv_font_montserrat_24, 0);
        lv_obj_add_event_cb(ta_name[i], name_focus_cb, LV_EVENT_FOCUSED, NULL);
    }
    kb_name = lv_keyboard_create(scr_name);
    lv_obj_set_size(kb_name, LCD_W, 250);
    lv_obj_align(kb_name, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_text_font(kb_name, &lv_font_montserrat_20, 0);
}

static void ui_create(void)
{
    lv_obj_t *scr = lv_screen_active();
    scr_main = scr;
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x15181d), 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "ESP32-S31  Modbus RTU Relay");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_32, 0);
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 20, 18);

    // 릴레이 버튼 4개 (180 x 190)
    for (int i = 0; i < 4; i++) {
        btn_relay[i] = make_btn(scr, 20 + i * 195, 80, 180, 190, "", lv_color_hex(0x55595f),
                                NULL, NULL, &lbl_relay[i]);
        // 짧게 누르면 토글, 길게 누르면 이름 바꾸기 (CLICKED 는 길게 눌러도 발생하므로 SHORT_CLICKED 사용)
        lv_obj_add_event_cb(btn_relay[i], relay_btn_cb, LV_EVENT_SHORT_CLICKED, (void *)(intptr_t)i);
        lv_obj_set_style_text_font(lbl_relay[i], &lv_font_montserrat_32, 0);
        lv_label_set_long_mode(lbl_relay[i], LV_LABEL_LONG_WRAP);   // 긴 이름은 줄바꿈
        lv_obj_set_width(lbl_relay[i], 166);
        lv_obj_center(lbl_relay[i]);
        lv_obj_add_event_cb(btn_relay[i], rename_long_cb, LV_EVENT_LONG_PRESSED, (void *)(intptr_t)i);
    }

    // 입력 표시등 IN1~IN4
    lv_obj_t *lin = lv_label_create(scr);
    lv_label_set_text(lin, "INPUT");
    lv_obj_set_style_text_font(lin, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(lin, lv_color_hex(0xc8c8c8), 0);
    lv_obj_set_pos(lin, 24, 312);
    for (int i = 0; i < 4; i++) {
        led_in[i] = lv_led_create(scr);
        lv_obj_set_size(led_in[i], 32, 32);
        lv_obj_set_pos(led_in[i], 130 + i * 80, 308);
        lv_led_set_color(led_in[i], lv_color_hex(0xffb020));
        lv_led_off(led_in[i]);
        lv_obj_t *l = lv_label_create(scr);
        lv_label_set_text_fmt(l, "IN%d", i + 1);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(l, lv_color_hex(0xc8c8c8), 0);
        lv_obj_set_pos(l, 130 + i * 80, 346);
    }

    // 모두 켜기 / 끄기
    lv_obj_t *l;
    make_btn(scr, 470, 296, 150, 80, "ALL ON", lv_color_hex(0x1f6fb5), all_btn_cb, (void *)(intptr_t)1, &l);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_24, 0);
    make_btn(scr, 630, 296, 150, 80, "ALL OFF", lv_color_hex(0x8a3b3b), all_btn_cb, (void *)(intptr_t)0, &l);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_24, 0);

    // 상태 줄
    lbl_status = lv_label_create(scr);
    lv_obj_set_style_text_font(lbl_status, &lv_font_montserrat_20, 0);
    lv_obj_set_width(lbl_status, 760);
    lv_obj_set_pos(lbl_status, 20, 404);
    lv_label_set_text(lbl_status, "Connecting...");

    // 오른쪽 위 Wi-Fi 버튼, 오른쪽 아래 접속 주소
    small_btn(scr, 676, 12, 110, 48, LV_SYMBOL_WIFI " Wi-Fi", lv_color_hex(0x3a4b63), wifi_btn_cb, NULL);
    small_btn(scr, 556, 12, 110, 48, LV_SYMBOL_EDIT " Rename", lv_color_hex(0x3a4b63), rename_btn_cb, NULL);
    lbl_url = lv_label_create(scr);
    lv_obj_set_style_text_font(lbl_url, &lv_font_montserrat_24, 0);
    lv_obj_align(lbl_url, LV_ALIGN_BOTTOM_RIGHT, -16, -10);
    lv_label_set_text(lbl_url, "");

    wifi_screen_create();
    name_screen_create();

    lv_timer_create(ui_update_cb, 100, NULL);
}

void app_main(void)
{
    esp_err_t nerr = nvs_flash_init();          // Wi-Fi 설정(SSID·비밀번호) 저장용
    if (nerr == ESP_ERR_NVS_NO_FREE_PAGES || nerr == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nerr = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nerr);
    names_load();
    ch422g_init();
    esp_lcd_panel_handle_t panel = lcd_init();      // 바운스 버퍼 인터럽트는 코어 0

    lv_init();
    lv_display_t *disp = lv_display_create(LCD_W, LCD_H);
    lv_display_set_user_data(disp, panel);
    lv_display_set_color_format(disp, LV_COLOR_FORMAT_RGB565);
    void *fb0, *fb1;
    ESP_ERROR_CHECK(esp_lcd_rgb_panel_get_frame_buffer(panel, 2, &fb0, &fb1));
    lv_display_set_buffers(disp, fb0, fb1, LCD_W * LCD_H * 2, LV_DISPLAY_RENDER_MODE_DIRECT);
    lv_display_set_flush_cb(disp, flush_cb);
    lv_display_set_flush_wait_cb(disp, flush_wait_cb);

    esp_lcd_rgb_panel_event_callbacks_t cbs = {.on_frame_buf_complete = on_frame_buf_complete};
    ESP_ERROR_CHECK(esp_lcd_rgb_panel_register_event_callbacks(panel, &cbs, disp));

    esp_lcd_touch_handle_t tp = touch_init();
    if (tp) {
        lv_indev_t *indev = lv_indev_create();
        lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
        lv_indev_set_display(indev, disp);
        lv_indev_set_user_data(indev, tp);
        lv_indev_set_read_cb(indev, touch_read_cb);
    }

    esp_timer_handle_t tick;
    const esp_timer_create_args_t targs = {.callback = tick_cb, .name = "lv_tick"};
    ESP_ERROR_CHECK(esp_timer_create(&targs, &tick));
    ESP_ERROR_CHECK(esp_timer_start_periodic(tick, LVGL_TICK_MS * 1000));

    cmd_q = xQueueCreate(8, sizeof(relay_cmd_t));
    _lock_acquire(&lvgl_lock);
    ui_create();
    _lock_release(&lvgl_lock);
    xTaskCreatePinnedToCore(modbus_task, "modbus", 4096, NULL, 4, NULL, 0);
    wifi_web_init();                            // 저장된 SSID 가 있으면 바로 연결 → IP 받으면 웹서버

    xTaskCreatePinnedToCore(lvgl_task_fn, "LVGL", 8192, NULL, 2, &lvgl_task, 1);
}
