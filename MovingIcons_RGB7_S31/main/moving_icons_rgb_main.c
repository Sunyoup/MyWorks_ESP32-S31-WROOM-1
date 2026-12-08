/*
 * MovingIcons: 아이콘 100개를 회전·확대하면서 움직이는 스프라이트 데모
 * Waveshare ESP32-S3-Touch-LCD-7 (S31 로 모듈 교체) 의 800x480 RGB LCD 판
 *
 * 원본: /data/MCUWorld/NT35510/MovingIcons/MovingIcons.ino (S3 + LovyanGFX)
 * 그리기 코드: /data/MCUWorld/NT35510/MovingIcons_S31_IDF (i80 판) 와 같음
 *
 * 구조
 *  - 내부 RAM 띠 버퍼 2개(STRIP_H 줄)에 번갈아 그림 → DMA(async memcpy)로 PSRAM 뒤 버퍼에 복사
 *    (한 띠를 DMA 로 복사하는 동안 다음 띠를 그림. CPU memcpy 보다 빠름)
 *  - 프레임버퍼 2개를 번갈아 사용. 다 그리면 draw_bitmap 으로 앞뒤 교체 → VSYNC 때 바뀜 (찢어짐 없음)
 *  - WAIT_VSYNC 0 이면 VSYNC 를 기다리지 않음 (찢어질 수 있지만 순수 그리기 속도 확인용)
 *  - 그리기는 코어 1 태스크, 패널(바운스 버퍼 복사 인터럽트)은 코어 0
 *  - LCD 설정·핀은 ESP32S31_RGB7_Test 와 같음 (Note.txt 46절)
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "driver/i2c_master.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"
#include "esp_async_memcpy.h"

static const char *TAG = "icons";

#define LCD_W           800
#define LCD_H           480
#define LCD_PCLK_HZ     (16 * 1000 * 1000)  // 주사율 = 16M / (820 x 500) ≈ 39Hz
#define BOUNCE_LINES    10
#define WAIT_VSYNC      1

#define OBJ_COUNT       100
#define ICON_W          32
#define ICON_H          32
#define STRIP_H         48      // 내부 RAM 띠 버퍼 높이 (800 x 48 x 2 = 76.8KB), 화면당 10번
#define TRANSPARENT     0x0000

extern const uint16_t info[], alert[], closeX[];
static const uint16_t *icons[3] = {info, alert, closeX};

typedef struct {
    int x, y, dx, dy, img;
    float r, z, dr, dz;     // r: 회전 각도(도), z: 확대 배율
} obj_t;

static obj_t objs[OBJ_COUNT];

static void obj_move(obj_t *a)
{
    a->r += a->dr;
    a->x += a->dx;
    if (a->x < 0) { a->x = 0; if (a->dx < 0) a->dx = -a->dx; }
    else if (a->x >= LCD_W) { a->x = LCD_W - 1; if (a->dx > 0) a->dx = -a->dx; }
    a->y += a->dy;
    if (a->y < 0) { a->y = 0; if (a->dy < 0) a->dy = -a->dy; }
    else if (a->y >= LCD_H) { a->y = LCD_H - 1; if (a->dy > 0) a->dy = -a->dy; }
    a->z += a->dz;
    if (a->z < 0.5f) { a->z = 0.5f; if (a->dz < 0) a->dz = -a->dz; }
    else if (a->z >= 2.0f) { a->z = 2.0f; if (a->dz > 0) a->dz = -a->dz; }
}

/*
 * pushRotateZoom 대응: 아이콘 중심을 (cx, cy) 에 두고 angle 도 회전, zoom 배 확대해서
 * 띠 버퍼(화면 y0 부터 STRIP_H 줄)에 그린다. 투명색 픽셀은 건너뜀.
 * 화면 픽셀마다 역변환으로 아이콘 좌표를 구하는 방식 (16.16 고정소수점, 최근접 샘플링).
 */
static void draw_rotozoom(uint16_t *buf, int y0, const uint16_t *icon,
                          int cx, int cy, float angle_deg, float zoom)
{
    float rad = angle_deg * (float)M_PI / 180.0f;
    float c = cosf(rad) / zoom, s = sinf(rad) / zoom;
    int half = (int)(zoom * ICON_W * 0.7072f) + 1;      // 회전해도 들어가는 반경

    int x_start = cx - half, x_end = cx + half;
    int y_start = cy - half, y_end = cy + half;
    if (x_start < 0) x_start = 0;
    if (x_end > LCD_W - 1) x_end = LCD_W - 1;
    if (y_start < y0) y_start = y0;
    if (y_end > y0 + STRIP_H - 1) y_end = y0 + STRIP_H - 1;
    if (x_start > x_end || y_start > y_end) return;

    int32_t fc = (int32_t)(c * 65536), fs = (int32_t)(s * 65536);
    const int32_t center = (ICON_W / 2) << 16;
    for (int py = y_start; py <= y_end; py++) {
        int dx0 = x_start - cx, dy = py - cy;
        int32_t u = fc * dx0 + fs * dy + center;
        int32_t v = -fs * dx0 + fc * dy + center;
        uint16_t *dst = buf + (py - y0) * LCD_W + x_start;
        for (int px = x_start; px <= x_end; px++, dst++, u += fc, v -= fs) {
            uint32_t iu = (uint32_t)(u >> 16), iv = (uint32_t)(v >> 16);
            if (iu < ICON_W && iv < ICON_H) {
                uint16_t col = icon[iv * ICON_W + iu];
                if (col != TRANSPARENT) {
                    *dst = col;
                }
            }
        }
    }
}

/* ---------------- 글자 (5x7 폰트, 필요한 글자만) ---------------- */
typedef struct { char ch; uint8_t col[5]; } glyph_t;
static const glyph_t font5x7[] = {
    {'0', {0x3E, 0x51, 0x49, 0x45, 0x3E}}, {'1', {0x00, 0x42, 0x7F, 0x40, 0x00}},
    {'2', {0x42, 0x61, 0x51, 0x49, 0x46}}, {'3', {0x21, 0x41, 0x45, 0x4B, 0x31}},
    {'4', {0x18, 0x14, 0x12, 0x7F, 0x10}}, {'5', {0x27, 0x45, 0x45, 0x45, 0x39}},
    {'6', {0x3C, 0x4A, 0x49, 0x49, 0x30}}, {'7', {0x01, 0x71, 0x09, 0x05, 0x03}},
    {'8', {0x36, 0x49, 0x49, 0x49, 0x36}}, {'9', {0x06, 0x49, 0x49, 0x29, 0x1E}},
    {':', {0x00, 0x36, 0x36, 0x00, 0x00}}, {'b', {0x7F, 0x48, 0x44, 0x44, 0x38}},
    {'f', {0x08, 0x7E, 0x09, 0x01, 0x02}}, {'j', {0x20, 0x40, 0x44, 0x3D, 0x00}},
    {'o', {0x38, 0x44, 0x44, 0x44, 0x38}}, {'p', {0x7C, 0x14, 0x14, 0x14, 0x08}},
    {'s', {0x48, 0x54, 0x54, 0x54, 0x20}},
};

// 띠 버퍼(화면 y0 부터)에 글자를 scale 배로 그린다
static void draw_text(uint16_t *buf, int y0, int x, int y, const char *str, int scale, uint16_t color)
{
    for (; *str; str++, x += 6 * scale) {
        const uint8_t *g = NULL;
        for (size_t i = 0; i < sizeof(font5x7) / sizeof(font5x7[0]); i++) {
            if (font5x7[i].ch == *str) { g = font5x7[i].col; break; }
        }
        if (!g) continue;                       // 공백 등
        for (int cx = 0; cx < 5; cx++) {
            for (int cy = 0; cy < 7; cy++) {
                if (!(g[cx] & (1 << cy))) continue;
                for (int sy = 0; sy < scale; sy++) {
                    int py = y + cy * scale + sy - y0;
                    if (py < 0 || py >= STRIP_H) continue;
                    uint16_t *dst = buf + py * LCD_W + x + cx * scale;
                    for (int sx = 0; sx < scale; sx++) dst[sx] = color;
                }
            }
        }
    }
}


/* ---------------- CH422G (백라이트·LCD 리셋) ---------------- */
#define PIN_I2C_SDA     35      // (S3 IO8)
#define PIN_I2C_SCL     22      // (S3 IO9)

static void ch422g_init(void)
{
    i2c_master_bus_handle_t bus;
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1, .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
    i2c_master_dev_handle_t sys, out;
    i2c_device_config_t dev_cfg = {.dev_addr_length = I2C_ADDR_BIT_LEN_7, .scl_speed_hz = 400000};
    dev_cfg.device_address = 0x24;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &sys));
    dev_cfg.device_address = 0x38;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &out));
    uint8_t v = 0x01;
    ESP_ERROR_CHECK(i2c_master_transmit(sys, &v, 1, 100));
    v = 0x1E;   // EXIO1~4 High (터치 리셋 해제, 백라이트, LCD 리셋 해제, SD CS), EXIO5 Low (USB 쪽)
    ESP_ERROR_CHECK(i2c_master_transmit(out, &v, 1, 100));
}

/* ---------------- RGB 패널 ---------------- */
static const int data_pins[16] = {
    37, 45, 7, 6, 23,           // B3~B7  (S3 14, 38, 18, 17, 10)
    46, 61, 60, 40, 39, 38,     // G2~G7  (S3 39, 0, 45, 48, 47, 21)
    57, 56, 55, 54, 47,         // R3~R7  (S3 1, 2, 42, 41, 40)
};

static SemaphoreHandle_t vsync_sem;

static bool on_vsync(esp_lcd_panel_handle_t panel, const esp_lcd_rgb_panel_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(vsync_sem, &woken);
    return woken == pdTRUE;
}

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
    vsync_sem = xSemaphoreCreateBinary();
    esp_lcd_rgb_panel_event_callbacks_t cbs = {.on_vsync = on_vsync};
    ESP_ERROR_CHECK(esp_lcd_rgb_panel_register_event_callbacks(panel, &cbs, NULL));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    return panel;
}

static esp_lcd_panel_handle_t panel;

static void render_task(void *arg);

void app_main(void)
{
    ch422g_init();
    panel = lcd_init();     // 패널(바운스 버퍼 인터럽트)은 코어 0
    // 그리기는 코어 1 에서 (바운스 버퍼 복사 인터럽트와 CPU 를 나눠 쓰지 않게)
    xTaskCreatePinnedToCore(render_task, "render", 8192, NULL, 5, NULL, 1);
}

static SemaphoreHandle_t free_strips;     // 비어 있는 띠 버퍼 수 (0~2)

static bool on_copy_done(async_memcpy_handle_t mcp, async_memcpy_event_t *event, void *arg)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(free_strips, &woken);
    return woken == pdTRUE;
}

static void render_task(void *arg)
{

    uint16_t *fbs[2];
    ESP_ERROR_CHECK(esp_lcd_rgb_panel_get_frame_buffer(panel, 2, (void **)&fbs[0], (void **)&fbs[1]));
    const size_t strip_bytes = LCD_W * STRIP_H * sizeof(uint16_t);
    uint16_t *strips[2];
    for (int i = 0; i < 2; i++) {
        strips[i] = heap_caps_aligned_alloc(64, strip_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
        assert(strips[i]);
    }
    free_strips = xSemaphoreCreateCounting(2, 2);
    async_memcpy_handle_t mcp;
    async_memcpy_config_t mcfg = ASYNC_MEMCPY_DEFAULT_CONFIG();
    mcfg.dma_burst_size = 64;
    ESP_ERROR_CHECK(esp_async_memcpy_install(&mcfg, &mcp));
    ESP_LOGI(TAG, "RGB 800x480, PCLK %d MHz, 프레임버퍼 2개(PSRAM), 띠 %d줄(내부 RAM), VSYNC 대기 %s, 그리기 코어 %d",
             LCD_PCLK_HZ / 1000000, STRIP_H, WAIT_VSYNC ? "켬" : "끔", xPortGetCoreID());

    // 원본 setup() 과 같은 초기값
    for (int i = 0; i < OBJ_COUNT; i++) {
        obj_t *a = &objs[i];
        a->img = i % 3;
        a->x = rand() % LCD_W;
        a->y = rand() % LCD_H;
        a->dx = ((rand() & 3) + 1) * (i & 1 ? 1 : -1);
        a->dy = ((rand() & 3) + 1) * (i & 2 ? 1 : -1);
        a->dr = ((rand() & 3) + 1) * (i & 2 ? 1 : -1);
        a->r = 0;
        a->z = (float)((rand() % 10) + 10) / 10;
        a->dz = (float)((rand() % 10) + 1) / 100;
    }

    int back = 1, fps = 0, frames = 0;
    int64_t last = esp_timer_get_time(), t_draw = 0;
    char text[32];
    while (1) {
        int64_t t0 = esp_timer_get_time();
        for (int i = 0; i < OBJ_COUNT; i++) obj_move(&objs[i]);
        snprintf(text, sizeof(text), "obj:%d  fps:%d", OBJ_COUNT, fps);

        int k = 0;
        for (int y0 = 0; y0 < LCD_H; y0 += STRIP_H, k ^= 1) {
            xSemaphoreTake(free_strips, portMAX_DELAY);    // strips[k] 의 이전 복사가 끝날 때까지
            uint16_t *strip = strips[k];
            memset(strip, 0, strip_bytes);
            for (int i = 0; i < OBJ_COUNT; i++) {
                obj_t *a = &objs[i];
                draw_rotozoom(strip, y0, icons[a->img], a->x, a->y, a->r, a->z);
            }
            if (y0 == 0) draw_text(strip, y0, 4, 4, text, 3, 0xFFFF);
            ESP_ERROR_CHECK(esp_async_memcpy(mcp, fbs[back] + y0 * LCD_W, strip, strip_bytes, on_copy_done, NULL));
        }
        // 마지막 복사까지 끝날 때까지 대기 (두 띠 버퍼가 모두 비면 끝)
        xSemaphoreTake(free_strips, portMAX_DELAY);
        xSemaphoreTake(free_strips, portMAX_DELAY);
        xSemaphoreGive(free_strips);
        xSemaphoreGive(free_strips);
        t_draw += esp_timer_get_time() - t0;

        // 뒤 버퍼를 앞으로: 드라이버 프레임버퍼 주소를 넘기면 복사 없이 다음 VSYNC 에 교체됨
        xSemaphoreTake(vsync_sem, 0);
        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, 0, 0, LCD_W, LCD_H, fbs[back]));
#if WAIT_VSYNC
        xSemaphoreTake(vsync_sem, portMAX_DELAY);   // 교체될 때까지 기다린 뒤 옛 앞 버퍼에 그림
#endif
        back ^= 1;

        frames++;
        int64_t now = esp_timer_get_time();
        if (now - last >= 1000000) {
            ESP_LOGI(TAG, "fps: %d (그리기+복사 평균 %.1f ms/프레임)", frames, t_draw / 1000.0 / frames);
            fps = frames;
            frames = 0;
            t_draw = 0;
            last = now;
        }
#if !WAIT_VSYNC
        vTaskDelay(1);
#endif
    }
}
