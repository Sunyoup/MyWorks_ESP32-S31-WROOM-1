// Waveshare ESP32-S3-Touch-LCD-7 (S31 로 모듈 교체): RGB LCD, CH422G, GT911 터치
//
// 설정·핀은 ESP32S31_RGB7_LVGL 과 같음 (Note.txt 46절, 괄호는 원래 S3 GPIO)
#include "lcd_port.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_check.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_touch_gt911.h"

static const char *TAG = "lcd_port";

// PCLK 20MHz → 주사율 ≈ 49Hz (16MHz Waveshare 기본값도 동작, LVGL 에서 20MHz 확인)
#define LCD_PCLK_HZ     (20 * 1000 * 1000)
#define BOUNCE_LINES    10

static const int data_pins[16] = {
    37, 45, 7, 6, 23,           // B3~B7  (S3 14, 38, 18, 17, 10)
    46, 61, 60, 40, 39, 38,     // G2~G7  (S3 39, 0, 45, 48, 47, 21)
    57, 56, 55, 54, 47,         // R3~R7  (S3 1, 2, 42, 41, 40)
};

/* CH422G (I2C I/O 확장): 백라이트, LCD 리셋, 터치 리셋 */
#define PIN_I2C_SDA     35      // (S3 IO8)
#define PIN_I2C_SCL     22      // (S3 IO9)
#define CH422G_OUT_VAL  0x1E    // EXIO1~4 High (터치 리셋 해제, 백라이트, LCD 리셋 해제, SD CS), EXIO5 Low (USB 쪽)
#define PIN_TP_INT      2       // (S3 IO4) 리셋 때 Low → GT911 주소 0x5D

static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t ch422g_out;

static void ch422g_write(uint8_t v)
{
    ESP_ERROR_CHECK(i2c_master_transmit(ch422g_out, &v, 1, 100));
}

static void ch422g_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1, .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_bus));
    i2c_master_dev_handle_t sys;
    i2c_device_config_t dev_cfg = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .scl_speed_hz = 400000};
    dev_cfg.device_address = 0x24;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &dev_cfg, &sys));
    dev_cfg.device_address = 0x38;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &dev_cfg, &ch422g_out));
    uint8_t v = 0x01;   // IO0~7 출력 사용
    ESP_ERROR_CHECK(i2c_master_transmit(sys, &v, 1, 100));
    ch422g_write(CH422G_OUT_VAL);
}

void lcd_port_init(esp_lcd_rgb_panel_frame_buf_complete_cb_t on_fb_done, void *user_ctx,
                   esp_lcd_panel_handle_t *out_panel)
{
    ch422g_init();

    esp_lcd_rgb_panel_config_t cfg = {
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .timings = {
            .pclk_hz = LCD_PCLK_HZ, .h_res = LCD_H_RES, .v_res = LCD_V_RES,
            .hsync_pulse_width = 4, .hsync_back_porch = 8, .hsync_front_porch = 8,
            .vsync_pulse_width = 4, .vsync_back_porch = 8, .vsync_front_porch = 8,
            .flags.pclk_active_neg = 1,
        },
        .data_width = 16,
        .num_fbs = 2,
        .bounce_buffer_size_px = LCD_H_RES * BOUNCE_LINES,
        .dma_burst_size = 64,
        .hsync_gpio_num = 21, .vsync_gpio_num = 20, .de_gpio_num = 3, .pclk_gpio_num = 5,
        .disp_gpio_num = -1,
        .flags.fb_in_psram = 1,
    };
    for (int i = 0; i < 16; i++) cfg.data_gpio_nums[i] = data_pins[i];
    esp_lcd_panel_handle_t panel = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&cfg, &panel));
    esp_lcd_rgb_panel_event_callbacks_t cbs = {.on_frame_buf_complete = on_fb_done};
    ESP_ERROR_CHECK(esp_lcd_rgb_panel_register_event_callbacks(panel, &cbs, user_ctx));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_LOGI(TAG, "RGB LCD %dx%d, PCLK %d MHz, 프레임버퍼 2개(PSRAM)", LCD_H_RES, LCD_V_RES, LCD_PCLK_HZ / 1000000);
    *out_panel = panel;
}

void touch_port_init(esp_lcd_touch_handle_t *out_touch)
{
    // 주소 선택: INT 를 Low 로 둔 채 리셋 해제 → 0x5D (Waveshare 예제와 같은 순서)
    gpio_config_t io = {.pin_bit_mask = 1ULL << PIN_TP_INT, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&io);
    gpio_set_level(PIN_TP_INT, 0);
    ch422g_write(CH422G_OUT_VAL & ~0x02);   // EXIO1(터치 리셋) Low
    vTaskDelay(pdMS_TO_TICKS(20));
    ch422g_write(CH422G_OUT_VAL);
    vTaskDelay(pdMS_TO_TICKS(100));
    io.mode = GPIO_MODE_INPUT;              // 이후 폴링이라 INT 는 안 씀
    gpio_config(&io);

    esp_lcd_panel_io_handle_t tp_io;
    esp_lcd_panel_io_i2c_config_t io_cfg = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    io_cfg.scl_speed_hz = 400000;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus, &io_cfg, &tp_io));
    esp_lcd_touch_config_t tp_cfg = {
        .x_max = LCD_H_RES, .y_max = LCD_V_RES,
        .rst_gpio_num = GPIO_NUM_NC, .int_gpio_num = GPIO_NUM_NC,
    };
    ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_gt911(tp_io, &tp_cfg, out_touch));
    ESP_LOGI(TAG, "GT911 터치 초기화 (멀티터치)");
}
