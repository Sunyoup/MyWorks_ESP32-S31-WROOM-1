/*
 * LVGL 9 on Waveshare ESP32-S3-Touch-LCD-7 (모듈을 S31 로 교체), 800x480 RGB LCD
 *
 * - LCD 설정·핀은 ESP32S31_RGB7_Test 와 같음 (PCLK 16MHz, 바운스 버퍼 10줄, Note.txt 46절)
 * - IDF v6.1 rgb_panel 예제의 "double FB" 방식:
 *     드라이버의 PSRAM 프레임버퍼 2개를 LVGL 버퍼로 직접 사용 (LV_DISPLAY_RENDER_MODE_DIRECT)
 *     마지막 영역을 그리면 프레임버퍼 교체 → 패널이 이전 버퍼를 다 쓸 때까지 대기 (찢어짐 없음)
 * - LVGL 태스크는 코어 1 (RGB 바운스 버퍼 인터럽트는 코어 0)
 * - GT911 터치 → LVGL 포인터 입력 (ESP32S31_RGB7_Test 의 터치 시험과 같은 초기화)
 * - DEMO_BENCHMARK 로 lv_demo_benchmark() / lv_demo_widgets() 선택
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
#include "demos/lv_demos.h"

#define DEMO_BENCHMARK  0       // 1 이면 lv_demo_benchmark(), 0 이면 lv_demo_widgets()

static const char *TAG = "lvgl7";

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

void app_main(void)
{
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

    _lock_acquire(&lvgl_lock);
#if DEMO_BENCHMARK
    ESP_LOGI(TAG, "lv_demo_benchmark() 시작");
    lv_demo_benchmark();
#else
    lv_demo_widgets();
#endif
    _lock_release(&lvgl_lock);

    xTaskCreatePinnedToCore(lvgl_task_fn, "LVGL", 8192, NULL, 2, &lvgl_task, 1);
}
