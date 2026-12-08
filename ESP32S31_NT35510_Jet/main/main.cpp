// ESP32S31_NT35510_Jet: Jet 3D 렌더러 데모
//
// 보드: ESP32-S31-WROOM-1 (S3 DevKit 보드에 납땜) + NT35510 800x480 16비트 8080 + XPT2046 터치
// 원본: FNK0104S_Jet (ESP32-S3 + ST7796 480x320 SPI + FT6336 멀티터치)
//
// 바뀐 점
//  - LCD: ST7796 SPI → NT35510 16비트 8080 (lcd_port.cpp)
//  - 터치: FT6336 멀티터치 → XPT2046 한 점 터치. 두 손가락 확대/축소는 삭제, 드래그 회전만 남김
//  - 오디오 코덱(ES8311), SD카드, Wi-Fi 초기화는 이 보드에 없거나 필요 없어서 삭제
//  - 16비트 병렬 버스는 RGB565 를 그대로 보내므로 색 바이트 뒤집기(swap) 삭제
//  - 프레임 버퍼는 esp_lcd_i80_alloc_draw_buffer() 로 PSRAM 에 할당 (DMA 정렬 맞춤)
#include <stdio.h>
#include <math.h>

#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "lcd_port.h"

#include "Jet.hpp"
using namespace Renderer;

static const char *TAG = "S31_Jet";

#define FRAME_BYTES     (LCD_H_RES * LCD_V_RES * sizeof(uint16_t))

static esp_lcd_panel_io_handle_t io_handle = NULL;
static esp_lcd_panel_handle_t panel_handle = NULL;
static esp_lcd_touch_handle_t touch_handle = NULL;

static uint16_t *fb[2];             // 프레임 버퍼 2개 (PSRAM), 하나를 그리는 동안 다른 하나를 전송
static uint16_t *depth = NULL;      // Jet 깊이 버퍼 (JetConfig 에서 Z_BUFFERING 0 이면 쓰이지 않음)
static int draw_idx = 0;

static StaticSemaphore_t lcd_sem_buffer;
static SemaphoreHandle_t lcd_trans_done_sem = NULL;

// LCD DMA 전송 완료 (인터럽트)
static bool on_lcd_trans_done(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(lcd_trans_done_sem, &woken);
    return woken == pdTRUE;
}

// 터치 한 점 읽기. 눌려 있으면 true
static bool touch_read(int16_t *x, int16_t *y)
{
    esp_lcd_touch_point_data_t point;
    uint8_t cnt = 0;
    esp_lcd_touch_read_data(touch_handle);
    esp_lcd_touch_get_data(touch_handle, &point, &cnt, 1);
    if (cnt == 0) {
        return false;
    }
    *x = point.x;
    *y = point.y;
    return true;
}

static void jet_render_task(void *arg)
{
    const int32_t width = LCD_H_RES;
    const int32_t height = LCD_V_RES;
    ESP_LOGI(TAG, "Jet 렌더 태스크 시작: 코어 %d, %dx%d", xPortGetCoreID(), (int)width, (int)height);

    Scene scene(fb[draw_idx], depth, width, height);
    scene.setBackcolor(0xffff);         // RGB565 흰색
    scene.setClearBuffer(true);

    Camera camera;
    camera.setPosition(0, 0, -1500);
    camera.setFOV((int32_t)75, width);
    camera.nearPlane = 16;
    camera.farPlane  = 8192;
    scene.setCamera(&camera);

    DirectionalLight sun(Vector3{45, 35, 0}, Color{255, 245, 220}, 220);
    AmbientLight     amb(Color{40, 48, 64});
    scene.setDirectionalLight(&sun);
    scene.setAmbientLight(&amb);

    // 16비트 병렬 버스는 RGB565 를 그대로 보냄 (SPI 버전의 바이트 뒤집기 없음)
    Material red(0xF800);
    Material green(0x07E0);
    Material blue(0x001F);
    red.shadingMode = ShadingMode::GOURAUD;

    Object *cube = Primitives::createCube(100, 100, 100, &red);
    cube->setPosition(0, 0, 200);
    scene.addObject(cube);
    Object *plane = Primitives::createPlane(500, 500, &green);
    cube->setPosition(0, 10, 0);
    scene.addObject(plane);
    Object *sphere = Primitives::createSphere(50, 12, &blue);
    cube->setPosition(200, 0, 0);
    scene.addObject(sphere);

    // 터치 드래그로 카메라 시점 회전 (한 점 터치)
    int16_t prev_x = 0, prev_y = 0;
    bool was_touched = false;
    const float cam_distance = 1500.0f; // 카메라와 원점 사이 거리 (원본 500 의 3배, 확대/축소 기능은 삭제)
    float cam_angle_x = 0.0f;           // 좌우 회전 (Yaw)
    float cam_angle_y = 0.0f;           // 상하 회전 (Pitch)
    // 원본(가로 480)과 같은 화면 비율당 회전량이 되도록 조정
    const float rot_per_pixel = 0.01f * 480.0f / (float)width;
    const int touch_deadzone = 2;       // XPT2046 잡음으로 시점이 흔들리지 않게

    uint32_t frame_count = 0;
    int64_t last_us = esp_timer_get_time();

    for (;;) {
        int16_t tx, ty;
        if (touch_read(&tx, &ty)) {
            if (was_touched) {
                int dx = tx - prev_x;
                int dy = ty - prev_y;
                if (abs(dx) >= touch_deadzone || abs(dy) >= touch_deadzone) {
                    // 좌우 드래그 → 좌우 회전(방향 반대), 상하 드래그 → 상하 회전
                    cam_angle_x -= dx * rot_per_pixel;
                    cam_angle_y += dy * rot_per_pixel;
                    if (cam_angle_y > 1.4f)  cam_angle_y = 1.4f;
                    if (cam_angle_y < -1.4f) cam_angle_y = -1.4f;
                    prev_x = tx;
                    prev_y = ty;
                }
            } else {
                prev_x = tx;
                prev_y = ty;
            }
            was_touched = true;
        } else {
            was_touched = false;
        }

        // 구면(orbital) 좌표로 카메라 위치 계산
        int32_t cam_x = (int32_t)(cam_distance * sinf(cam_angle_x) * cosf(cam_angle_y));
        int32_t cam_y = (int32_t)(cam_distance * sinf(cam_angle_y));
        int32_t cam_z = (int32_t)(-cam_distance * cosf(cam_angle_x) * cosf(cam_angle_y));
        camera.setPosition(cam_x, cam_y, cam_z);

        cube->rotate(1, 1, 0);
        sphere->rotate(0, 1, 1);
        plane->rotate(1, 0, 1);
        scene.render();                 // fb[draw_idx] 에 한 프레임 완성

        // 이전 프레임의 DMA 전송이 끝날 때까지 기다린 뒤 이번 프레임 전송 시작
        if (xSemaphoreTake(lcd_trans_done_sem, pdMS_TO_TICKS(1000)) != pdTRUE) {
            ESP_LOGE(TAG, "LCD DMA 시간 초과");
        }
        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel_handle, 0, 0, width, height, fb[draw_idx]));

        // 다음 프레임은 다른 버퍼에 그림
        draw_idx = 1 - draw_idx;
        scene.setFramebuffer(fb[draw_idx]);

        frame_count++;
        int64_t now = esp_timer_get_time();
        if (now - last_us >= 1000000) {
            ESP_LOGI(TAG, "FPS: %lu", (unsigned long)frame_count);
            frame_count = 0;
            last_us = now;
        }
    }
}

extern "C" void app_main(void)
{
    lcd_trans_done_sem = xSemaphoreCreateBinaryStatic(&lcd_sem_buffer);
    xSemaphoreGive(lcd_trans_done_sem);     // 첫 프레임은 기다리지 않고 바로 전송

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    lcd_port_init(FRAME_BYTES, on_lcd_trans_done, NULL, &io_handle, &panel_handle);
    touch_port_init(&touch_handle);

    for (int i = 0; i < 2; i++) {
        fb[i] = (uint16_t *)esp_lcd_i80_alloc_draw_buffer(io_handle, FRAME_BYTES, MALLOC_CAP_SPIRAM);
        assert(fb[i]);
    }
    size_t depth_bytes = ZBUFFER_STRIDE((int32_t)LCD_H_RES) * LCD_V_RES * sizeof(uint16_t);
    depth = (uint16_t *)heap_caps_malloc(depth_bytes, MALLOC_CAP_SPIRAM);
    assert(depth);
    ESP_LOGI(TAG, "프레임 버퍼 2개 %u 바이트씩, 깊이 버퍼 %u 바이트 (PSRAM)",
             (unsigned)FRAME_BYTES, (unsigned)depth_bytes);

    // 렌더 태스크: 코어 1 고정, 우선순위 5 (원본과 같음)
    xTaskCreatePinnedToCore(jet_render_task, "jet_render", 8 * 1024, NULL, 5, NULL, 1);
}
