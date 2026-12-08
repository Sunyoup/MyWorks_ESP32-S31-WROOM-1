// ESP32S31_RGB7_Jet: Jet 3D 렌더러 데모
//
// 보드: Waveshare ESP32-S3-Touch-LCD-7 에 ESP32-S31-WROOM-1 을 바꿔 납땜 (800x480 RGB LCD + GT911 멀티터치)
// 바탕: ESP32S31_NT35510_Jet (NT35510 8080 + XPT2046 한 점 터치)
//
// 바뀐 점
//  - LCD: NT35510 8080 → RGB LCD (lcd_port.c). 드라이버의 PSRAM 프레임버퍼 2개를 Jet 프레임버퍼로 직접 사용,
//    다 그리면 draw_bitmap 으로 교체 → 패널이 이전 버퍼를 다 내보낼 때까지 기다린 뒤 그 버퍼에 그림 (찢어짐 없음)
//  - 터치: XPT2046 → GT911 멀티터치
//  - 두 손가락 확대/축소(핀치 줌) 다시 넣음: FNK0104N_Jet 의 로직.
//    이 보드는 카메라 거리가 3배(1500)라서 범위·감도도 3배 (150~2000 → 450~6000, 1.5 → 4.5)
//  - 한 손가락 드래그 회전은 NT35510 판 그대로
#include <stdio.h>
#include <math.h>

#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"

#include "lcd_port.h"

#include "Jet.hpp"
using namespace Renderer;

static const char *TAG = "S31_Jet7";

static esp_lcd_panel_handle_t panel_handle = NULL;
static esp_lcd_touch_handle_t touch_handle = NULL;

static uint16_t *fb[2];             // 드라이버 프레임버퍼 2개 (PSRAM)
static uint16_t *depth = NULL;      // Jet 깊이 버퍼 (JetConfig 에서 Z_BUFFERING 0 이면 쓰이지 않음)
static int draw_idx = 0;
static TaskHandle_t render_task = NULL;

// 패널이 프레임버퍼 하나를 다 내보냄 (인터럽트)
static bool on_fb_done(esp_lcd_panel_handle_t panel, const esp_lcd_rgb_panel_event_data_t *edata, void *ctx)
{
    BaseType_t woken = pdFALSE;
    if (render_task) vTaskNotifyGiveFromISR(render_task, &woken);
    return woken == pdTRUE;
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

    // RGB LCD 는 RGB565 를 그대로 사용 (SPI 판의 바이트 뒤집기 없음)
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

    // 터치 상태
    int16_t prev_x = 0, prev_y = 0;
    bool was_touched = false;           // 한 손가락 드래그 중
    float prev_pinch_dist = 0.0f;
    bool is_multi_touch = false;        // 두 손가락 핀치 중

    // 카메라 (구면 좌표)
    float cam_distance = 1500.0f;       // 카메라와 원점 사이 거리 (원본 500 의 3배)
    float cam_angle_x = 0.0f;           // 좌우 회전 (Yaw)
    float cam_angle_y = 0.0f;           // 상하 회전 (Pitch)
    const float rot_per_pixel = 0.01f * 480.0f / (float)width;  // 원본(가로 480)과 같은 화면 비율당 회전량
    const float zoom_gain = 4.5f;       // 원본 1.5 x 3 (거리 3배)
    const float zoom_min = 450.0f;      // 원본 150 x 3 (너무 가까우면 단면이 잘림)
    const float zoom_max = 6000.0f;     // 원본 2000 x 3

    esp_lcd_touch_point_data_t pts[2];
    uint32_t frame_count = 0;
    int64_t last_us = esp_timer_get_time();

    for (;;) {
        uint8_t cnt = 0;
        if (esp_lcd_touch_read_data(touch_handle) == ESP_OK) {
            esp_lcd_touch_get_data(touch_handle, pts, &cnt, 2);
        }

        if (cnt >= 2) {
            // 두 손가락: 확대/축소 (FNK0104N_Jet 과 같은 로직)
            float dx = (float)(pts[0].x - pts[1].x);
            float dy = (float)(pts[0].y - pts[1].y);
            float dist = sqrtf(dx * dx + dy * dy);
            if (is_multi_touch) {
                // 벌리면(+) 카메라가 다가감 = 확대, 오므리면(-) 멀어짐 = 축소
                cam_distance -= (dist - prev_pinch_dist) * zoom_gain;
                if (cam_distance < zoom_min) cam_distance = zoom_min;
                if (cam_distance > zoom_max) cam_distance = zoom_max;
            }
            prev_pinch_dist = dist;
            is_multi_touch = true;
            was_touched = false;            // 핀치 중엔 회전이 튀지 않게
        } else if (cnt == 1) {
            if (is_multi_touch) {           // 두 손가락 → 한 손가락으로 바뀐 순간 회전 튐 방지
                is_multi_touch = false;
                was_touched = false;
            }
            int16_t tx = pts[0].x, ty = pts[0].y;
            if (was_touched) {
                // 좌우 드래그 → 좌우 회전(방향 반대), 상하 드래그 → 상하 회전 (NT35510 판과 같음)
                cam_angle_x -= (tx - prev_x) * rot_per_pixel;
                cam_angle_y += (ty - prev_y) * rot_per_pixel;
                if (cam_angle_y > 1.4f)  cam_angle_y = 1.4f;
                if (cam_angle_y < -1.4f) cam_angle_y = -1.4f;
            }
            prev_x = tx;
            prev_y = ty;
            was_touched = true;
        } else {
            was_touched = false;
            is_multi_touch = false;
        }

        int32_t cam_x = (int32_t)(cam_distance * sinf(cam_angle_x) * cosf(cam_angle_y));
        int32_t cam_y = (int32_t)(cam_distance * sinf(cam_angle_y));
        int32_t cam_z = (int32_t)(-cam_distance * cosf(cam_angle_x) * cosf(cam_angle_y));
        camera.setPosition(cam_x, cam_y, cam_z);

        cube->rotate(1, 1, 0);
        sphere->rotate(0, 1, 1);
        plane->rotate(1, 0, 1);
        scene.render();                 // fb[draw_idx] 에 한 프레임 완성

        // 완성한 버퍼로 교체 (드라이버 프레임버퍼 주소라 복사 없음) →
        // 패널이 이전 버퍼를 다 내보낼 때까지 기다린 뒤 그 버퍼에 다음 프레임을 그림
        ulTaskNotifyTake(pdTRUE, 0);
        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel_handle, 0, 0, width, height, fb[draw_idx]));
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        draw_idx = 1 - draw_idx;
        scene.setFramebuffer(fb[draw_idx]);

        frame_count++;
        int64_t now = esp_timer_get_time();
        if (now - last_us >= 1000000) {
            ESP_LOGI(TAG, "FPS: %lu (카메라 거리 %.0f)", (unsigned long)frame_count, cam_distance);
            frame_count = 0;
            last_us = now;
        }
    }
}

extern "C" void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    lcd_port_init(on_fb_done, NULL, &panel_handle);     // RGB 바운스 버퍼 인터럽트는 코어 0
    touch_port_init(&touch_handle);

    ESP_ERROR_CHECK(esp_lcd_rgb_panel_get_frame_buffer(panel_handle, 2, (void **)&fb[0], (void **)&fb[1]));
    size_t depth_bytes = ZBUFFER_STRIDE((int32_t)LCD_H_RES) * LCD_V_RES * sizeof(uint16_t);
    depth = (uint16_t *)heap_caps_malloc(depth_bytes, MALLOC_CAP_SPIRAM);
    assert(depth);
    ESP_LOGI(TAG, "프레임버퍼 2개(드라이버, PSRAM), 깊이 버퍼 %u 바이트 (PSRAM)", (unsigned)depth_bytes);

    // 렌더 태스크: 코어 1 고정, 우선순위 5
    xTaskCreatePinnedToCore(jet_render_task, "jet_render", 8 * 1024, NULL, 5, &render_task, 1);
}
