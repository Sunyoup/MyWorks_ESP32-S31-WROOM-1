/*
 * ESP32-S3-Touch-LCD-7 (Waveshare, VER1.1) 에 S31-WROOM-1 을 바꿔 납땜한 보드의 RGB LCD 시험
 *
 * - 800x480 RGB LCD, MCU 와는 16비트(RGB565)로 연결
 * - 타이밍은 Waveshare ESP-IDF 예제(09_lvgl_v9_demo) 와 같음: PCLK 16MHz, 하강 엣지
 * - 핀은 S3 GPIO 자리를 S31 GPIO 로 바꾼 것 (Note.txt 40절, 괄호는 원래 S3 GPIO)
 * - CH422G(I2C I/O 확장)로 백라이트, LCD 리셋 등을 켬
 * - TEST_MODE 0: 시험 화면을 3초씩 돌아가며 표시 (데이터선 16개를 비트별로 확인하는 화면 포함)
 *   TEST_MODE 1: GT911 터치 시험 (손가락마다 다른 색으로 자취를 그림, 좌표 로그)
 *   TEST_MODE 2: SD 카드 시험 (포맷 안 함, 기존 파일 안 건드림. 새 시험 파일 하나를 쓰고 다시 읽어 비교)
 *   TEST_MODE 3: WS2812 8x8 매트릭스 시험 (Sensor AD 헤더 J8 의 AD = S31 GPIO4, RMT 구동)
 *   TEST_MODE 4: RS485 에코 시험 (Waveshare 02_RS485_Test 와 같음. 받은 데이터를 그대로 돌려보냄)
 *   TEST_MODE 5: Modbus RTU 4채널 릴레이 시험 (설명서 없음 → 속도·주소 찾기 후 릴레이 1~4 켜고 끄기, 입력 읽기)
 *   TEST_MODE 7: Wi-Fi 스캔 (10초마다 주변 AP 목록: SSID, RSSI, 채널, 보안, 11b/g/n/ax)
 *   TEST_MODE 6: CAN FD 시험 (TJA1051T/3, 중재 500k / 데이터 2M, 1초마다 64B FD 프레임 송신 + 받은 프레임을 ID+1 로 돌려보냄)
 */
#define TEST_MODE       7
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_touch_gt911.h"
#include <sys/stat.h>
#include <unistd.h>
#include <dirent.h>
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdspi_host.h"
#include "led_strip.h"
#include "driver/uart.h"
#include "esp_twai.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_twai_onchip.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_rgb.h"

static const char *TAG = "rgb7";

/* ---------------- LCD ---------------- */
#define LCD_W           800
#define LCD_H           480
#define LCD_PCLK_HZ     (16 * 1000 * 1000)
#define BOUNCE_LINES    10      // 내부 RAM 바운스 버퍼 (800 x 10 줄), Waveshare 예제와 같음

#define PIN_PCLK        5       // (S3 IO7)
#define PIN_DE          3       // (S3 IO5)
#define PIN_HSYNC       21      // (S3 IO46)  보드에 10k 풀다운 R105 (S3 스트래핑용, S31 에선 무관)
#define PIN_VSYNC       20      // (S3 IO3)

// DATA0~15 = RGB565 비트 0~15.  B3~B7 | G2~G7 | R3~R7
static const int data_pins[16] = {
    37, 45, 7, 6, 23,           // B3~B7  (S3 14, 38, 18, 17, 10)
    46, 61, 60, 40, 39, 38,     // G2~G7  (S3 39, 0, 45, 48, 47, 21)  61 = BOOT 버튼, 60 = R104 뗌
    57, 56, 55, 54, 47,         // R3~R7  (S3 1, 2, 42, 41, 40)
};
static const char *bit_names[16] = {
    "B3", "B4", "B5", "B6", "B7",
    "G2", "G3", "G4", "G5", "G6", "G7",
    "R3", "R4", "R5", "R6", "R7",
};

/* ---------------- I2C / CH422G ---------------- */
#define PIN_I2C_SDA     35      // (S3 IO8)
#define PIN_I2C_SCL     22      // (S3 IO9)
#define CH422G_ADDR_SYS 0x24    // 설정 레지스터: 0x01 = IO0~7 출력 사용
#define CH422G_ADDR_OUT 0x38    // IO0~7 출력 값
// 0x1E = EXIO1(터치 리셋) EXIO2(백라이트 DISP) EXIO3(LCD 리셋) EXIO4(SD CS) High,
//        EXIO5(USB_SEL) Low = USB 쪽 선택 (CAN 아님) → USB-JTAG 그대로 사용
#define CH422G_OUT_VAL  0x1E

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
        .i2c_port = -1,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,   // 보드에도 4.7k 풀업 있음
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &bus));
    i2c_bus = bus;

    i2c_master_dev_handle_t sys, out;
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .scl_speed_hz = 400000,
    };
    dev_cfg.device_address = CH422G_ADDR_SYS;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &sys));
    dev_cfg.device_address = CH422G_ADDR_OUT;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &out));

    uint8_t v = 0x01;
    esp_err_t err = i2c_master_transmit(sys, &v, 1, 100);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "CH422G 응답 없음 (%s) → I2C 핀(SDA %d, SCL %d) 납땜 확인", esp_err_to_name(err), PIN_I2C_SDA, PIN_I2C_SCL);
        return;
    }
    ch422g_out = out;
    ch422g_write(CH422G_OUT_VAL);
    ESP_LOGI(TAG, "CH422G OK: 출력 0x%02X (백라이트, LCD 리셋 해제)", CH422G_OUT_VAL);
}

/* ---------------- RGB 패널 ---------------- */
static esp_lcd_panel_handle_t lcd_init(void)
{
    esp_lcd_rgb_panel_config_t cfg = {
        .clk_src = LCD_CLK_SRC_DEFAULT,
        .timings = {
            .pclk_hz = LCD_PCLK_HZ,
            .h_res = LCD_W,
            .v_res = LCD_H,
            .hsync_pulse_width = 4,
            .hsync_back_porch = 8,
            .hsync_front_porch = 8,
            .vsync_pulse_width = 4,
            .vsync_back_porch = 8,
            .vsync_front_porch = 8,
            .flags.pclk_active_neg = 1,
        },
        .data_width = 16,
        .num_fbs = 1,
        .bounce_buffer_size_px = LCD_W * BOUNCE_LINES,
        .dma_burst_size = 64,
        .hsync_gpio_num = PIN_HSYNC,
        .vsync_gpio_num = PIN_VSYNC,
        .de_gpio_num = PIN_DE,
        .pclk_gpio_num = PIN_PCLK,
        .disp_gpio_num = -1,            // DISP 는 CH422G EXIO2
        .flags.fb_in_psram = 1,
    };
    for (int i = 0; i < 16; i++) {
        cfg.data_gpio_nums[i] = data_pins[i];
    }
    esp_lcd_panel_handle_t panel = NULL;
    ESP_ERROR_CHECK(esp_lcd_new_rgb_panel(&cfg, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    return panel;
}

/* ---------------- GT911 터치 ---------------- */
#define PIN_TP_INT      2       // (S3 IO4, CTP_IRQ). 리셋 때 Low 로 두면 I2C 주소 0x5D
#define CH422G_TP_RST   0x02    // EXIO1 = 터치 리셋

static esp_lcd_touch_handle_t touch_init(void)
{
    // 주소 선택: INT 를 Low 로 둔 채 리셋 해제 → 0x5D (Waveshare 예제와 같은 순서)
    gpio_config_t io = {.pin_bit_mask = 1ULL << PIN_TP_INT, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&io);
    gpio_set_level(PIN_TP_INT, 0);
    ch422g_write(CH422G_OUT_VAL & ~CH422G_TP_RST);      // 리셋 Low
    vTaskDelay(pdMS_TO_TICKS(20));
    ch422g_write(CH422G_OUT_VAL);                       // 리셋 해제
    vTaskDelay(pdMS_TO_TICKS(100));
    io.mode = GPIO_MODE_INPUT;                          // INT 는 이후 입력(폴링이라 안 씀)
    gpio_config(&io);

    esp_lcd_panel_io_handle_t tp_io;
    esp_lcd_panel_io_i2c_config_t io_cfg = ESP_LCD_TOUCH_IO_I2C_GT911_CONFIG();
    io_cfg.scl_speed_hz = 400000;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus, &io_cfg, &tp_io));

    esp_lcd_touch_config_t tp_cfg = {
        .x_max = LCD_W,
        .y_max = LCD_H,
        .rst_gpio_num = GPIO_NUM_NC,
        .int_gpio_num = GPIO_NUM_NC,
    };
    esp_lcd_touch_handle_t tp = NULL;
    esp_err_t err = esp_lcd_touch_new_i2c_gt911(tp_io, &tp_cfg, &tp);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GT911 초기화 실패 (%s)", esp_err_to_name(err));
        return NULL;
    }
    ESP_LOGI(TAG, "GT911 OK (I2C 0x%02X)", ESP_LCD_TOUCH_IO_I2C_GT911_ADDRESS);
    return tp;
}

// 프레임버퍼에 직접 그리기 (바운스 버퍼 모드라 CPU 로 복사됨 → 캐시 처리 불필요)
static uint16_t *fb;

static void fb_rect(int x0, int y0, int w, int h, uint16_t c)
{
    for (int y = y0; y < y0 + h; y++) {
        if (y < 0 || y >= LCD_H) continue;
        for (int x = x0; x < x0 + w; x++) {
            if (x >= 0 && x < LCD_W) fb[y * LCD_W + x] = c;
        }
    }
}

// 검은 바탕 + 100픽셀 회색 격자 + 흰 테두리 + 네 모서리 표시(가장자리 터치 확인용)
static void touch_screen_clear(void)
{
    fb_rect(0, 0, LCD_W, LCD_H, 0x0000);
    for (int x = 0; x < LCD_W; x += 100) fb_rect(x, 0, 1, LCD_H, 0x4208);
    for (int y = 0; y < LCD_H; y += 100) fb_rect(0, y, LCD_W, 1, 0x4208);
    fb_rect(0, 0, LCD_W, 1, 0xFFFF);
    fb_rect(0, LCD_H - 1, LCD_W, 1, 0xFFFF);
    fb_rect(0, 0, 1, LCD_H, 0xFFFF);
    fb_rect(LCD_W - 1, 0, 1, LCD_H, 0xFFFF);
    fb_rect(0, 0, 20, 20, 0xF800);                      // 왼쪽 위 빨강
    fb_rect(LCD_W - 20, 0, 20, 20, 0x07E0);             // 오른쪽 위 초록
    fb_rect(0, LCD_H - 20, 20, 20, 0x001F);             // 왼쪽 아래 파랑
    fb_rect(LCD_W - 20, LCD_H - 20, 20, 20, 0xFFE0);    // 오른쪽 아래 노랑
}

__attribute__((unused)) static void touch_test(esp_lcd_panel_handle_t panel)
{
    esp_lcd_touch_handle_t tp = touch_init();
    ESP_ERROR_CHECK(esp_lcd_rgb_panel_get_frame_buffer(panel, 1, (void **)&fb));
    touch_screen_clear();
    ESP_LOGI(TAG, "터치 시험: 손가락마다 다른 색으로 그림. 손을 뗀 뒤 4초 지나면 화면 지움");
    if (!tp) return;

    static const uint16_t colors[] = {0xF800, 0x07E0, 0x001F, 0xFFE0, 0xF81F, 0x07FF, 0xFFFF, 0xFD20, 0x841F, 0x87F0};
    const int ncol = sizeof(colors) / sizeof(colors[0]);
    esp_lcd_touch_point_data_t pts[CONFIG_ESP_LCD_TOUCH_MAX_POINTS];
    int last_cnt = 0;
    TickType_t last_touch = 0, last_log = 0;
    bool dirty = false;
    while (1) {
        uint8_t cnt = 0;
        if (esp_lcd_touch_read_data(tp) == ESP_OK) {
            esp_lcd_touch_get_data(tp, pts, &cnt, CONFIG_ESP_LCD_TOUCH_MAX_POINTS);
        }
        TickType_t now = xTaskGetTickCount();
        if (cnt > 0) {
            for (int i = 0; i < cnt; i++) {
                fb_rect(pts[i].x - 4, pts[i].y - 4, 9, 9, colors[pts[i].track_id % ncol]);
            }
            last_touch = now;
            dirty = true;
            if (cnt != last_cnt || now - last_log > pdMS_TO_TICKS(300)) {
                char line[128];
                int n = snprintf(line, sizeof(line), "%d점:", cnt);
                for (int i = 0; i < cnt && n < (int)sizeof(line) - 16; i++) {
                    n += snprintf(line + n, sizeof(line) - n, " #%d(%d,%d)", pts[i].track_id, pts[i].x, pts[i].y);
                }
                ESP_LOGI(TAG, "%s", line);
                last_log = now;
            }
        } else if (dirty && now - last_touch > pdMS_TO_TICKS(4000)) {
            touch_screen_clear();
            dirty = false;
        }
        if (cnt == 0 && last_cnt > 0) {
            ESP_LOGI(TAG, "손 뗌");
        }
        last_cnt = cnt;
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

/* ---------------- SD 카드 (SPI 모드) ---------------- */
#define PIN_SD_MOSI     24      // (S3 IO11)
#define PIN_SD_SCK      25      // (S3 IO12)
#define PIN_SD_MISO     36      // (S3 IO13)  S31 VDD_SPI 스트래핑 핀, 보드 10k 풀업 있음
#define CH422G_SD_CS    0x10    // EXIO4 = SD CS → Low 로 고정 (Waveshare 예제와 같은 방식)
#define SD_TEST_BYTES   (64 * 1024)

__attribute__((unused)) static bool sd_test(void)
{
    ch422g_write(CH422G_OUT_VAL & ~CH422G_SD_CS);

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_SD_MOSI, .miso_io_num = PIN_SD_MISO, .sclk_io_num = PIN_SD_SCK,
        .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = 4096,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SDSPI_DEFAULT_DMA));

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI2_HOST;
    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = GPIO_NUM_NC;         // CS 는 CH422G 로 Low 고정
    slot.host_id = SPI2_HOST;

    esp_vfs_fat_sdmmc_mount_config_t mcfg = {
        .format_if_mount_failed = false,    // ★ 절대 포맷하지 않음
        .max_files = 3,
        .allocation_unit_size = 16 * 1024,
    };
    sdmmc_card_t *card;
    esp_err_t err = esp_vfs_fat_sdspi_mount("/sdcard", &host, &slot, &mcfg, &card);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SD 마운트 실패 (%s) — 포맷하지 않고 중단", esp_err_to_name(err));
        return false;
    }
    sdmmc_card_print_info(stdout, card);

    // 루트의 항목 수만 셈 (읽기만)
    int entries = 0;
    DIR *d = opendir("/sdcard");
    if (d) { while (readdir(d)) entries++; closedir(d); }
    ESP_LOGI(TAG, "루트 항목 수: %d (읽기만 함)", entries);

    // 없는 이름을 골라 새 파일로만 씀 (기존 파일 덮어쓰지 않음)
    char path[32];
    struct stat st;
    int n;
    for (n = 1; n <= 9; n++) {
        if (n == 1) snprintf(path, sizeof(path), "/sdcard/S31TEST.TXT");
        else        snprintf(path, sizeof(path), "/sdcard/S31TES%d.TXT", n);
        if (stat(path, &st) != 0) break;
    }
    if (n > 9) {
        ESP_LOGE(TAG, "S31TEST.TXT ~ S31TES9.TXT 가 모두 있음 → 쓰지 않고 중단");
        esp_vfs_fat_sdcard_unmount("/sdcard", card);
        return false;
    }

    uint8_t *wbuf = heap_caps_malloc(SD_TEST_BYTES, MALLOC_CAP_DEFAULT);
    uint8_t *rbuf = heap_caps_malloc(SD_TEST_BYTES, MALLOC_CAP_DEFAULT);
    assert(wbuf && rbuf);
    int hdr = snprintf((char *)wbuf, 128, "ESP32-S31 SD test file. Safe to delete.\n");
    for (int i = hdr; i < SD_TEST_BYTES; i++) wbuf[i] = (uint8_t)('A' + (i * 7 + i / 251) % 26);
    wbuf[SD_TEST_BYTES - 1] = '\n';

    bool ok = false;
    int64_t t0 = esp_timer_get_time();
    FILE *f = fopen(path, "wb");
    if (!f) {
        ESP_LOGE(TAG, "%s 만들기 실패", path);
    } else {
        size_t w = fwrite(wbuf, 1, SD_TEST_BYTES, f);
        fflush(f);
        fsync(fileno(f));
        fclose(f);
        int64_t t1 = esp_timer_get_time();
        f = fopen(path, "rb");
        size_t r = f ? fread(rbuf, 1, SD_TEST_BYTES, f) : 0;
        if (f) fclose(f);
        int64_t t2 = esp_timer_get_time();
        ok = (w == SD_TEST_BYTES) && (r == SD_TEST_BYTES) && memcmp(wbuf, rbuf, SD_TEST_BYTES) == 0;
        ESP_LOGI(TAG, "%s: 씀 %u B (%.0f KB/s), 읽음 %u B (%.0f KB/s), 비교 %s",
                 path, (unsigned)w, SD_TEST_BYTES / 1024.0 / ((t1 - t0) / 1e6),
                 (unsigned)r, SD_TEST_BYTES / 1024.0 / ((t2 - t1) / 1e6), ok ? "일치 ✓" : "불일치 ✗");
        ESP_LOGI(TAG, "시험 파일은 지우지 않고 남겨 둠: %s", path);
    }
    free(wbuf);
    free(rbuf);
    esp_vfs_fat_sdcard_unmount("/sdcard", card);
    ESP_LOGI(TAG, "SD 언마운트");
    return ok;
}

/* ---------------- WS2812 매트릭스 ---------------- */
#define PIN_WS2812      4       // Sensor AD 헤더 J8 의 AD (S3 IO6)
#define WS2812_N        64      // 8 x 8
#define WS_MAX          16      // 밝기 상한 (255 중 16 ≈ 6%) — 전원이 약할 수 있어 낮게

__attribute__((unused)) static void ws2812_test(void)
{
    led_strip_config_t cfg = {
        .strip_gpio_num = PIN_WS2812,
        .max_leds = WS2812_N,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };
    led_strip_rmt_config_t rmt = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
    };
    led_strip_handle_t strip;
    ESP_ERROR_CHECK(led_strip_new_rmt_device(&cfg, &rmt, &strip));
    ESP_LOGI(TAG, "WS2812 %d개, GPIO%d, 밝기 상한 %d/255", WS2812_N, PIN_WS2812, WS_MAX);

    while (1) {
        static const uint8_t solid[3][3] = {{WS_MAX, 0, 0}, {0, WS_MAX, 0}, {0, 0, WS_MAX}};
        static const char *solid_name[3] = {"빨강", "초록", "파랑"};
        for (int c = 0; c < 3; c++) {
            for (int i = 0; i < WS2812_N; i++) led_strip_set_pixel(strip, i, solid[c][0], solid[c][1], solid[c][2]);
            ESP_ERROR_CHECK(led_strip_refresh(strip));
            ESP_LOGI(TAG, "전체 %s", solid_name[c]);
            vTaskDelay(pdMS_TO_TICKS(1500));
        }
        ESP_LOGI(TAG, "순서 확인: 0번부터 한 칸씩 (흰색)");
        for (int i = 0; i < WS2812_N; i++) {
            led_strip_clear(strip);
            led_strip_set_pixel(strip, i, WS_MAX, WS_MAX, WS_MAX);
            ESP_ERROR_CHECK(led_strip_refresh(strip));
            vTaskDelay(pdMS_TO_TICKS(60));
        }
        ESP_LOGI(TAG, "무지개");
        for (int t = 0; t < 360; t += 4) {
            for (int i = 0; i < WS2812_N; i++) {
                int x = i % 8, y = i / 8;
                led_strip_set_pixel_hsv(strip, i, (t + (x + y) * 22) % 360, 255, WS_MAX);
            }
            ESP_ERROR_CHECK(led_strip_refresh(strip));
            vTaskDelay(pdMS_TO_TICKS(30));
        }
        led_strip_clear(strip);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

/* ---------------- RS485 (SP3485, 자동 송수신 전환) ---------------- */
// 회로도 넷 이름은 트랜시버 기준: RS485_RXD(IO16) = ESP TX, RS485_TXD(IO15) = ESP RX
#define RS485_UART      UART_NUM_1
#define PIN_RS485_TX    1       // (S3 IO16)
#define PIN_RS485_RX    0       // (S3 IO15)  U6 를 3.3V 로 개조해서 3.3V 신호
#define RS485_BAUD      115200

__attribute__((unused)) static void rs485_test(void)
{
    uart_config_t cfg = {
        .baud_rate = RS485_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(RS485_UART, 2048, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RS485_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(RS485_UART, PIN_RS485_TX, PIN_RS485_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_LOGI(TAG, "RS485 에코 시작: UART1 TX GPIO%d / RX GPIO%d, %d bps", PIN_RS485_TX, PIN_RS485_RX, RS485_BAUD);

    const char *hello = "S31 RS485 ready\r\n";
    uart_write_bytes(RS485_UART, hello, strlen(hello));

    uint8_t buf[256];
    while (1) {
        int len = uart_read_bytes(RS485_UART, buf, sizeof(buf) - 1, pdMS_TO_TICKS(20));
        if (len > 0) {
            uart_write_bytes(RS485_UART, buf, len);         // 그대로 돌려보냄
            buf[len] = 0;
            for (int i = 0; i < len; i++) if (buf[i] < 0x20 || buf[i] > 0x7E) buf[i] = '.';
            ESP_LOGI(TAG, "받음 %d B: %s", len, (char *)buf);
        }
    }
}

/* ---------------- Modbus RTU 릴레이 (마스터) ---------------- */
static uint16_t mb_crc(const uint8_t *d, int n)
{
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

static void hexstr(char *out, const uint8_t *d, int n)
{
    out[0] = 0;
    for (int i = 0; i < n && i < 40; i++) sprintf(out + strlen(out), "%02X ", d[i]);
}

// 요청 프레임(주소, 기능, 레지스터, 값)을 보내고 응답을 받음. 응답 길이 반환(CRC 확인), 실패면 -1
static int mb_request(uint8_t addr, uint8_t fc, uint16_t reg, uint16_t val, uint8_t *rsp, int rsp_max, bool log)
{
    uint8_t req[8] = {addr, fc, reg >> 8, reg & 0xFF, val >> 8, val & 0xFF};
    uint16_t crc = mb_crc(req, 6);
    req[6] = crc & 0xFF;
    req[7] = crc >> 8;
    uart_flush_input(RS485_UART);
    uart_write_bytes(RS485_UART, req, 8);
    uart_wait_tx_done(RS485_UART, pdMS_TO_TICKS(100));
    int n = uart_read_bytes(RS485_UART, rsp, rsp_max, pdMS_TO_TICKS(150));
    char a[130], b[130];
    hexstr(a, req, 8);
    hexstr(b, rsp, n > 0 ? n : 0);
    bool ok = n >= 5 && mb_crc(rsp, n - 2) == (rsp[n - 2] | (rsp[n - 1] << 8));
    if (log) ESP_LOGI(TAG, "  보냄 %s → 받음 %s%s", a, n > 0 ? b : "(없음)", n > 0 ? (ok ? "" : " (CRC 틀림)") : "");
    return ok ? n : -1;
}

// 상태 읽기 탐색: 릴레이 1·3 켠 상태와 모두 끈 상태에서 여러 읽기 명령의 응답을 비교
typedef struct { uint8_t fc; uint16_t start, qty; const char *name; } mb_read_t;
static const mb_read_t reads[] = {
    {0x01, 0, 4, "코일 0부터 4개"}, {0x01, 0, 8, "코일 0부터 8개"},
    {0x01, 1, 4, "코일 1부터 4개"}, {0x01, 1, 8, "코일 1부터 8개"},
    {0x02, 0, 4, "입력 0부터 4개"}, {0x02, 0, 8, "입력 0부터 8개"},
    {0x03, 0, 4, "레지스터 0부터 4개"}, {0x03, 1, 4, "레지스터 1부터 4개"},
    {0x03, 0, 8, "레지스터 0부터 8개"}, {0x04, 0, 4, "입력 레지스터 0부터 4개"},
    {0x04, 1, 4, "입력 레지스터 1부터 4개"},
};
#define NREADS (sizeof(reads) / sizeof(reads[0]))

static void read_all(uint8_t addr, uint8_t rsp_store[][40], int *len_store, const char *label)
{
    ESP_LOGI(TAG, "=== %s ===", label);
    for (int i = 0; i < (int)NREADS; i++) {
        uint8_t rsp[64];
        ESP_LOGI(TAG, " %s (0x%02X)", reads[i].name, reads[i].fc);
        int n = mb_request(addr, reads[i].fc, reads[i].start, reads[i].qty, rsp, sizeof(rsp), true);
        len_store[i] = n;
        if (n > 0) memcpy(rsp_store[i], rsp, n > 40 ? 40 : n);
        vTaskDelay(pdMS_TO_TICKS(60));
    }
}

static void status_probe(uint8_t addr)
{
    static uint8_t on_rsp[NREADS][40], off_rsp[NREADS][40];
    int on_len[NREADS], off_len[NREADS];
    uint8_t rsp[64];

    ESP_LOGI(TAG, "릴레이 1, 3 켬 (기대 비트 0101 = 0x05)");
    mb_request(addr, 0x05, 0, 0xFF00, rsp, sizeof(rsp), false);
    mb_request(addr, 0x05, 1, 0x0000, rsp, sizeof(rsp), false);
    mb_request(addr, 0x05, 2, 0xFF00, rsp, sizeof(rsp), false);
    mb_request(addr, 0x05, 3, 0x0000, rsp, sizeof(rsp), false);
    vTaskDelay(pdMS_TO_TICKS(300));
    read_all(addr, on_rsp, on_len, "릴레이 1·3 켠 상태");

    ESP_LOGI(TAG, "모두 끔");
    for (int r = 0; r < 4; r++) mb_request(addr, 0x05, r, 0x0000, rsp, sizeof(rsp), false);
    vTaskDelay(pdMS_TO_TICKS(300));
    read_all(addr, off_rsp, off_len, "모두 끈 상태");

    ESP_LOGI(TAG, "=== 결과: 켠 상태와 끈 상태에서 응답이 달라진 명령 = 상태를 돌려주는 명령 ===");
    int found = 0;
    for (int i = 0; i < (int)NREADS; i++) {
        if (on_len[i] <= 0 || off_len[i] <= 0) {
            ESP_LOGI(TAG, " %-24s : 응답 없음/오류 (켬 %d, 끔 %d)", reads[i].name, on_len[i], off_len[i]);
            continue;
        }
        bool diff = on_len[i] != off_len[i] || memcmp(on_rsp[i], off_rsp[i], on_len[i]) != 0;
        char a[130], b[130];
        hexstr(a, on_rsp[i], on_len[i]);
        hexstr(b, off_rsp[i], off_len[i]);
        ESP_LOGI(TAG, " %s %s\n      켬: %s\n      끔: %s", diff ? "★ 달라짐" : "  같음  ", reads[i].name, a, b);
        if (diff) found++;
    }
    ESP_LOGI(TAG, "달라진 명령 %d 개", found);
}

__attribute__((unused)) static void modbus_relay_test(void)
{
    uart_config_t cfg = {
        .baud_rate = 9600, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE, .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(RS485_UART, 1024, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(RS485_UART, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(RS485_UART, PIN_RS485_TX, PIN_RS485_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    // 1) 찾기: 속도 x 주소 로 "코일 4개 읽기(0x01)"
    static const int bauds[] = {9600, 4800, 19200, 38400, 115200};
    static const uint8_t addrs[] = {1, 255};
    uint8_t rsp[64];
    int found_baud = 0, found_addr = 0;
    ESP_LOGI(TAG, "Modbus 찾기: 코일 읽기(0x01, 0번부터 4개)");
    for (int bi = 0; bi < 5 && !found_baud; bi++) {
        uart_set_baudrate(RS485_UART, bauds[bi]);
        for (int ai = 0; ai < 2 && !found_baud; ai++) {
            ESP_LOGI(TAG, " %d bps, 주소 %d", bauds[bi], addrs[ai]);
            if (mb_request(addrs[ai], 0x01, 0x0000, 4, rsp, sizeof(rsp), true) > 0) {
                found_baud = bauds[bi];
                found_addr = rsp[0];
            }
            vTaskDelay(pdMS_TO_TICKS(50));
        }
    }
    if (!found_baud) {
        ESP_LOGE(TAG, "응답 없음. 배선(A-A, B-B), 릴레이 전원, 종단 점퍼를 확인");
        return;
    }
    ESP_LOGI(TAG, "★ 찾음: %d bps, 주소 %d", found_baud, found_addr);
    uart_set_baudrate(RS485_UART, found_baud);

#if 0   // 상태 읽기 탐색 (끝나면 멈춤). 결과: 0x01/0x02 는 8개 단위로 읽어야 정상 응답
    status_probe(found_addr);
    while (1) vTaskDelay(pdMS_TO_TICKS(1000));
#endif

    // 2) 릴레이 1~4 하나씩 켜고 끄기 (0x05 코일 쓰기, FF00 = 켬, 0000 = 끔), 매번 상태 읽기
    for (int round = 0; round < 1; round++) {
        for (int r = 0; r < 4; r++) {
            ESP_LOGI(TAG, "릴레이 %d 켬", r + 1);
            mb_request(found_addr, 0x05, r, 0xFF00, rsp, sizeof(rsp), true);
            // ★ 이 모듈은 4개를 읽으면 데이터 바이트가 빠진 응답을 보냄 → 8개 단위로 읽어야 함
            int n = mb_request(found_addr, 0x01, 0x0000, 8, rsp, sizeof(rsp), false);
            if (n == 6) ESP_LOGI(TAG, "  상태: 0x%02X (비트0 = 릴레이1, 기대 0x%02X)", rsp[3], 1 << r);
            vTaskDelay(pdMS_TO_TICKS(700));
            ESP_LOGI(TAG, "릴레이 %d 끔", r + 1);
            mb_request(found_addr, 0x05, r, 0x0000, rsp, sizeof(rsp), true);
            vTaskDelay(pdMS_TO_TICKS(300));
        }
    }

    // 3) 입력 IN1~IN4 읽기 (0x02 접점 입력) — 3초마다
    while (1) {
        int n = mb_request(found_addr, 0x02, 0x0000, 8, rsp, sizeof(rsp), false);   // 8개 단위
        if (n == 6) ESP_LOGI(TAG, "입력 IN1~IN4: 0x%02X (비트0 = IN1)", rsp[3] & 0x0F);
        else       ESP_LOGW(TAG, "입력 읽기(0x02) 응답 없음/오류");
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

/* ---------------- CAN FD (TWAI) ---------------- */
#define PIN_CAN_TX      34      // (S3 IO20) USB D+ 와 FSUSB42 스위치 공유
#define PIN_CAN_RX      33      // (S3 IO19) USB D-
#define CH422G_USB_SEL  0x20    // EXIO5 High = CAN 쪽 (Waveshare TWAI 예제와 같음) → 그동안 USB-JTAG 끊김
#define CAN_NOMINAL     500000
#define CAN_DATA        2000000
#define CAN_SWEEP       0       // 1 이면 2M 데이터 구간 타이밍 조합을 자동으로 바꿔 가며 시험

typedef struct { twai_frame_header_t h; uint8_t d[64]; } can_rx_t;
static QueueHandle_t can_rx_q;
static volatile uint32_t can_err_cnt;
static uint8_t can_rx_buf[64];

static bool can_on_rx(twai_node_handle_t node, const twai_rx_done_event_data_t *ed, void *ctx)
{
    twai_frame_t f = {.buffer = can_rx_buf, .buffer_len = sizeof(can_rx_buf)};
    BaseType_t woken = pdFALSE;
    if (twai_node_receive_from_isr(node, &f) == ESP_OK) {
        can_rx_t m;
        m.h = f.header;
        memcpy(m.d, can_rx_buf, sizeof(m.d));
        xQueueSendFromISR(can_rx_q, &m, &woken);
    }
    return woken == pdTRUE;
}

static bool can_on_error(twai_node_handle_t node, const twai_error_event_data_t *ed, void *ctx)
{
    can_err_cnt++;
    return false;
}

__attribute__((unused)) static void canfd_sweep(void)
{
    ch422g_write(CH422G_OUT_VAL | CH422G_USB_SEL);
    static const uint16_t sps[] = {0, 700, 800};
    static const uint16_t ssps[] = {0, 300, 500, 700, 800};
    static uint8_t data[64];
    vTaskDelay(pdMS_TO_TICKS(1500));        // PC 쪽 준비 시간
    int idx = 0;
    for (int a = 0; a < 3; a++) {
        for (int b = 0; b < 5; b++, idx++) {
            twai_onchip_node_config_t cfg = {
                .io_cfg = {.tx = PIN_CAN_TX, .rx = PIN_CAN_RX, .quanta_clk_out = -1, .bus_off_indicator = -1},
                .bit_timing = {.bitrate = CAN_NOMINAL},
                .data_timing = {.bitrate = CAN_DATA, .sp_permill = sps[a], .ssp_permill = ssps[b]},
                .fail_retry_cnt = 0,
                .tx_queue_depth = 4,
            };
            twai_node_handle_t node;
            if (twai_new_node_onchip(&cfg, &node) != ESP_OK) { ESP_LOGE(TAG, "조합 %d 만들기 실패", idx); continue; }
            twai_node_enable(node);
            for (int k = 0; k < 3; k++) {
                for (int i = 0; i < 64; i++) data[i] = i;
                data[0] = idx; data[1] = k;
                twai_frame_t f = {.buffer = data, .buffer_len = 64};
                f.header.id = 0x200 + idx;
                f.header.fdf = 1; f.header.brs = 1;
                f.header.dlc = twaifd_len2dlc(64);
                twai_node_transmit(node, &f, 100);
                vTaskDelay(pdMS_TO_TICKS(60));
            }
            twai_node_status_t st; twai_node_record_t rec;
            twai_node_get_info(node, &st, &rec);
            ESP_LOGI(TAG, "조합 %2d: sp %3d ssp %3d → TEC %3d, 상태 %d", idx, sps[a], ssps[b], (int)st.tx_error_count, (int)st.state);
            twai_node_disable(node);
            twai_node_delete(node);
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
    ESP_LOGI(TAG, "스윕 끝");
}

__attribute__((unused)) static void canfd_test(void)
{
    ch422g_write(CH422G_OUT_VAL | CH422G_USB_SEL);      // USB/CAN 스위치를 CAN 쪽으로
    can_rx_q = xQueueCreate(16, sizeof(can_rx_t));

    twai_onchip_node_config_t cfg = {
        .io_cfg = {.tx = PIN_CAN_TX, .rx = PIN_CAN_RX, .quanta_clk_out = -1, .bus_off_indicator = -1},
        .bit_timing = {.bitrate = CAN_NOMINAL},
        .data_timing = {.bitrate = CAN_DATA, .sp_permill = 700, .ssp_permill = 700},  // ★ 데이터 샘플 포인트 70% 필수 (기본값·80% 는 WeAct 와 2M 송신 실패, 스윕으로 확인)
        .fail_retry_cnt = 3,
        .tx_queue_depth = 8,
    };
    twai_node_handle_t node;
    ESP_ERROR_CHECK(twai_new_node_onchip(&cfg, &node));
    twai_event_callbacks_t cbs = {.on_rx_done = can_on_rx, .on_error = can_on_error};
    ESP_ERROR_CHECK(twai_node_register_event_callbacks(node, &cbs, NULL));
    ESP_ERROR_CHECK(twai_node_enable(node));
    ESP_LOGI(TAG, "CAN FD 시작: TX GPIO%d / RX GPIO%d, 중재 %d / 데이터 %d bps", PIN_CAN_TX, PIN_CAN_RX, CAN_NOMINAL, CAN_DATA);

    static uint8_t tx_data[64], echo_data[64];
    uint32_t count = 0;
    TickType_t last_tx = 0;
    while (1) {
        can_rx_t m;
        if (xQueueReceive(can_rx_q, &m, pdMS_TO_TICKS(50)) == pdTRUE) {
            int len = twaifd_dlc2len(m.h.dlc);
            char hx[3 * 16 + 1] = {0};
            for (int i = 0; i < len && i < 16; i++) sprintf(hx + 3 * i, "%02X ", m.d[i]);
            ESP_LOGI(TAG, "받음 ID 0x%03lX %s%s%s len %d: %s%s", (unsigned long)m.h.id, m.h.ide ? "EXT " : "",
                     m.h.fdf ? "FD" : "CAN2.0", m.h.brs ? "+BRS" : "", len, hx, len > 16 ? "..." : "");
            // 받은 프레임을 ID+1 로 같은 형식 그대로 돌려보냄
            memcpy(echo_data, m.d, len);
            twai_frame_t e = {.header = m.h, .buffer = echo_data, .buffer_len = len};
            e.header.id = m.h.id + 1;
            esp_err_t err = twai_node_transmit(node, &e, 100);
            if (err != ESP_OK) ESP_LOGW(TAG, "돌려보내기 실패 (%s)", esp_err_to_name(err));
        }
        TickType_t now = xTaskGetTickCount();
        if (now - last_tx >= pdMS_TO_TICKS(1000)) {
            last_tx = now;
            for (int i = 0; i < 64; i++) tx_data[i] = (uint8_t)(count + i);
            twai_frame_t f = {.buffer = tx_data, .buffer_len = 64};
            f.header.id = 0x123;
            f.header.fdf = 1;
            f.header.brs = 1;
            f.header.dlc = twaifd_len2dlc(64);
            esp_err_t err = twai_node_transmit(node, &f, 100);
            twai_node_status_t st;
            twai_node_record_t rec;
            twai_node_get_info(node, &st, &rec);
            ESP_LOGI(TAG, "보냄 #%lu ID 0x123 FD+BRS 64B %s | 상태 %d, TEC %d REC %d, 버스 오류 %lu",
                     (unsigned long)count, err == ESP_OK ? "" : esp_err_to_name(err),
                     (int)st.state, (int)st.tx_error_count, (int)st.rx_error_count, (unsigned long)can_err_cnt);
            count++;
        }
    }
}

/* ---------------- Wi-Fi 스캔 ---------------- */
static const char *auth_name(wifi_auth_mode_t a)
{
    switch (a) {
    case WIFI_AUTH_OPEN: return "OPEN";
    case WIFI_AUTH_WEP: return "WEP";
    case WIFI_AUTH_WPA_PSK: return "WPA";
    case WIFI_AUTH_WPA2_PSK: return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/2";
    case WIFI_AUTH_WPA3_PSK: return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/3";
    case WIFI_AUTH_WPA2_ENTERPRISE: return "WPA2-E";
    default: return "?";
    }
}

__attribute__((unused)) static void wifi_scan_test(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    uint8_t mac[6];
    esp_wifi_get_mac(WIFI_IF_STA, mac);
    ESP_LOGI(TAG, "Wi-Fi 시작 (STA MAC %02x:%02x:%02x:%02x:%02x:%02x)", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    static wifi_ap_record_t aps[32];
    for (int round = 1; ; round++) {
        int64_t t0 = esp_timer_get_time();
        err = esp_wifi_scan_start(NULL, true);      // 모든 채널, 끝날 때까지 대기
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "스캔 실패 (%s)", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(5000));
            continue;
        }
        uint16_t total = 0, n = 32;
        esp_wifi_scan_get_ap_num(&total);
        esp_wifi_scan_get_ap_records(&n, aps);
        ESP_LOGI(TAG, "=== 스캔 %d: AP %u 개 (%.1f 초) ===", round, total, (esp_timer_get_time() - t0) / 1e6);
        ESP_LOGI(TAG, "  %-32s %5s %4s %-7s %s", "SSID", "RSSI", "CH", "보안", "규격");
        for (int i = 0; i < n; i++) {
            char phy[16] = "";
            if (aps[i].phy_11b)  strcat(phy, "b");
            if (aps[i].phy_11g)  strcat(phy, "g");
            if (aps[i].phy_11n)  strcat(phy, "n");
            if (aps[i].phy_11a)  strcat(phy, " a");
            if (aps[i].phy_11ac) strcat(phy, " ac");
            if (aps[i].phy_11ax) strcat(phy, " ax");
            ESP_LOGI(TAG, "  %-32.32s %5d %4d %-7s %s", aps[i].ssid[0] ? (char *)aps[i].ssid : "(숨김)",
                     aps[i].rssi, aps[i].primary, auth_name(aps[i].authmode), phy);
        }
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

/* ---------------- 시험 화면 ---------------- */
static inline uint16_t rgb565(int r5, int g6, int b5)
{
    return (uint16_t)((r5 << 11) | (g6 << 5) | b5);
}

static void fill(uint16_t *buf, uint16_t c)
{
    for (int i = 0; i < LCD_W * LCD_H; i++) buf[i] = c;
}

// 컬러바 8개: 흰, 노, 청록, 초, 자홍, 빨, 파, 검
static void pat_color_bars(uint16_t *buf)
{
    static const uint16_t bars[8] = {0xFFFF, 0xFFE0, 0x07FF, 0x07E0, 0xF81F, 0xF800, 0x001F, 0x0000};
    for (int y = 0; y < LCD_H; y++)
        for (int x = 0; x < LCD_W; x++)
            buf[y * LCD_W + x] = bars[x * 8 / LCD_W];
}

// 위에서부터 빨강 / 초록 / 파랑 / 회색 그라데이션 (어두움 → 밝음). 비트가 빠지면 계단·줄무늬가 크게 보임
static void pat_gradients(uint16_t *buf)
{
    for (int y = 0; y < LCD_H; y++) {
        int band = y * 4 / LCD_H;
        for (int x = 0; x < LCD_W; x++) {
            int r = x * 32 / LCD_W, g = x * 64 / LCD_W, b = r;
            uint16_t c = band == 0 ? rgb565(r, 0, 0)
                       : band == 1 ? rgb565(0, g, 0)
                       : band == 2 ? rgb565(0, 0, b)
                       :             rgb565(r, g, b);
            buf[y * LCD_W + x] = c;
        }
    }
}

// 데이터선 비트별 줄 16개 (왼쪽부터 R7 R6 ... B3)
//   위 절반: 그 비트 하나만 1   → 검게 나오면 그 선이 끊김(또는 Low 에 붙음)
//   아래 절반: 그 비트 하나만 0 → 흰색과 구별이 안 되면 그 선이 High 에 붙음
static void pat_bits(uint16_t *buf)
{
    for (int y = 0; y < LCD_H; y++) {
        for (int x = 0; x < LCD_W; x++) {
            int bit = 15 - x * 16 / LCD_W;
            uint16_t m = (uint16_t)(1u << bit);
            buf[y * LCD_W + x] = (y < LCD_H / 2) ? m : (uint16_t)~m;
        }
    }
}

// 1픽셀 체크무늬 (검정/흰색): 데이터선 16개가 매 픽셀 동시에 바뀌는 최악 패턴 (38절 흰 글자 떨림 시험과 같은 목적)
static void pat_checker(uint16_t *buf)
{
    for (int y = 0; y < LCD_H; y++)
        for (int x = 0; x < LCD_W; x++)
            buf[y * LCD_W + x] = ((x ^ y) & 1) ? 0xFFFF : 0x0000;
}

static void pat_white(uint16_t *b) { fill(b, 0xFFFF); }
static void pat_red(uint16_t *b)   { fill(b, 0xF800); }
static void pat_green(uint16_t *b) { fill(b, 0x07E0); }
static void pat_blue(uint16_t *b)  { fill(b, 0x001F); }

typedef struct {
    const char *name;
    void (*draw)(uint16_t *buf);
} pattern_t;

static const pattern_t patterns[] = {
    {"컬러바 (흰 노 청록 초 자홍 빨 파 검)", pat_color_bars},
    {"그라데이션 (위부터 빨 초 파 회색)", pat_gradients},
    {"비트별 줄 (왼쪽 R7 ... 오른쪽 B3, 위 = 그 비트만 1, 아래 = 그 비트만 0)", pat_bits},
    {"1픽셀 체크무늬 (최악 패턴, 떨림·색 튐 확인)", pat_checker},
    {"흰색", pat_white},
    {"빨강", pat_red},
    {"초록", pat_green},
    {"파랑", pat_blue},
};

void app_main(void)
{
    ESP_LOGI(TAG, "데이터선 (비트별 줄 화면에서 왼쪽부터):");
    for (int bit = 15; bit >= 0; bit--) {
        ESP_LOGI(TAG, "  %2d번째 줄: %s = GPIO%d", 16 - bit, bit_names[bit], data_pins[bit]);
    }

    ch422g_init();
    esp_lcd_panel_handle_t panel = lcd_init();
    ESP_LOGI(TAG, "RGB 패널 시작: %dx%d, PCLK %d MHz", LCD_W, LCD_H, LCD_PCLK_HZ / 1000000);

#if TEST_MODE == 1
    touch_test(panel);
    return;
#endif
#if TEST_MODE == 7
    wifi_scan_test();
    return;
#endif
#if TEST_MODE == 6
#if CAN_SWEEP
    canfd_sweep();
    return;
#endif
    canfd_test();
    return;
#endif
#if TEST_MODE == 5
    modbus_relay_test();
    return;
#endif
#if TEST_MODE == 4
    rs485_test();
    return;
#endif
#if TEST_MODE == 3
    ws2812_test();
    return;
#endif
#if TEST_MODE == 2
    {
        bool ok = sd_test();
        uint16_t *fb0;
        ESP_ERROR_CHECK(esp_lcd_rgb_panel_get_frame_buffer(panel, 1, (void **)&fb0));
        for (int i = 0; i < LCD_W * LCD_H; i++) fb0[i] = ok ? 0x07E0 : 0xF800;   // 성공 초록, 실패 빨강
        ESP_LOGI(TAG, "SD 시험 %s", ok ? "성공" : "실패");
        return;
    }
#endif

    uint16_t *buf = heap_caps_malloc(LCD_W * LCD_H * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    assert(buf);

    const int n = sizeof(patterns) / sizeof(patterns[0]);
    for (int i = 0; ; i = (i + 1) % n) {
        patterns[i].draw(buf);
        ESP_ERROR_CHECK(esp_lcd_panel_draw_bitmap(panel, 0, 0, LCD_W, LCD_H, buf));
        ESP_LOGI(TAG, "[%d/%d] %s", i + 1, n, patterns[i].name);
        vTaskDelay(pdMS_TO_TICKS(i == 2 ? 6000 : 3000));   // 비트별 줄 화면은 6초
    }
}
