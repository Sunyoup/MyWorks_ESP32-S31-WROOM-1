// Waveshare ESP32-S3-Touch-LCD-7 (S31 로 모듈 교체): 800x480 RGB LCD 와 GT911 터치 초기화
#pragma once

#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_lcd_touch.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LCD_H_RES   800
#define LCD_V_RES   480

// RGB LCD 초기화. 드라이버가 PSRAM 에 프레임버퍼 2개를 만든다 (esp_lcd_rgb_panel_get_frame_buffer 로 얻음).
// 프레임버퍼 하나를 다 내보낼 때마다 on_fb_done(user_ctx) 를 인터럽트에서 호출한다.
void lcd_port_init(esp_lcd_rgb_panel_frame_buf_complete_cb_t on_fb_done, void *user_ctx,
                   esp_lcd_panel_handle_t *out_panel);

// GT911 터치 초기화 (좌표는 화면 그대로 800x480, 최대 5점)
void touch_port_init(esp_lcd_touch_handle_t *out_touch);

#ifdef __cplusplus
}
#endif
