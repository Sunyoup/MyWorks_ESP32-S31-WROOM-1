// NT35510(16비트 8080) LCD 와 XPT2046 터치 초기화
#pragma once

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LCD_H_RES   800     // 가로 (swap_xy 후)
#define LCD_V_RES   480     // 세로

// LCD 초기화. frame_bytes: 한 번에 보낼 최대 바이트 수(전체 화면 전송이면 화면 크기).
// 전송이 끝날 때마다 on_done(user_ctx) 를 인터럽트에서 호출한다.
void lcd_port_init(size_t frame_bytes,
                   esp_lcd_panel_io_color_trans_done_cb_t on_done, void *user_ctx,
                   esp_lcd_panel_io_handle_t *out_io, esp_lcd_panel_handle_t *out_panel);

// XPT2046 터치 초기화 (좌표는 화면 방향 LCD_H_RES x LCD_V_RES 에 맞춤)
void touch_port_init(esp_lcd_touch_handle_t *out_touch);

#ifdef __cplusplus
}
#endif
