// NT35510(16비트 8080) LCD 와 XPT2046 터치 초기화
//
// 핀은 ESP32-S3 DevKit 보드의 헤더 위치를 그대로 두고 S31 GPIO 번호로 바꾼 것.
// (ESP32S31_NT35510_LVGL 프로젝트와 같음, 괄호는 원래 S3 GPIO)
#include "lcd_port.h"

#include "esp_log.h"
#include "esp_check.h"
#include "driver/spi_master.h"
#include "esp_lcd_nt35510.h"
#include "esp_lcd_touch_xpt2046.h"

static const char *TAG = "lcd_port";

// i80 PCLK = 80MHz(PLL 160MHz / 2) 를 정수로 나눈 값만 가능 (20, 26.67, 40MHz ...).
// NT35510 쓰기 주기 최소 33ns → 26.67MHz 가 상한. 26666667 로 넣으면 40MHz 가 되므로 주의.
#define LCD_PCLK_HZ     26666666

#define PIN_WR          2       // (S3 IO4)
#define PIN_DC          54      // (S3 IO41)
static const int data_pins[16] = {
    7,  20, 46, 3,  47, 5,  57, 1,     // D0~D7  (S3 18, 3, 39, 5, 40, 7, 1, 16)
    39, 0,  21, 60, 38, 37, 4,  45,    // D8~D15 (S3 47, 15, 46, 45, 21, 14, 6, 38)
};
// ※ D12 는 원래 S3 IO19 자리(S31 GPIO33 = USB-JTAG D-)였지만 S3 "21" 자리(S31 GPIO38)로 옮김.
//   터치 T_IRQ 도 "20"(GPIO34 = USB D+)에서 "8"(S3 IO8 / S31 GPIO35)로 옮김 (폴링이라 코드에서는 안 씀).
//   "35"/"36" 은 S3(Octal PSRAM)에서 PSRAM 핀이라 피함 → LCD 보드를 S3 보드와 같이 쓸 수 있음.
//   → LCD 보드에 꽂은 채로 USB 포트(USB-JTAG)로 플래시·로그 가능.

// XPT2046 터치 (SPI2)
#define TP_SPI_HOST     SPI2_HOST
#define TP_PIN_SCLK     25      // (S3 IO12)
#define TP_PIN_MOSI     24      // (S3 IO11)
#define TP_PIN_MISO     22      // (S3 IO9)  ※ 원래 S3 IO13 자리(S31 GPIO36, 스트래핑 핀)에서 옮김
#define TP_PIN_CS       55      // (S3 IO42) 10kΩ 3.3V 풀업

void lcd_port_init(size_t frame_bytes,
                   esp_lcd_panel_io_color_trans_done_cb_t on_done, void *user_ctx,
                   esp_lcd_panel_io_handle_t *out_io, esp_lcd_panel_handle_t *out_panel)
{
    esp_lcd_i80_bus_handle_t bus = NULL;
    esp_lcd_i80_bus_config_t bus_cfg = {};
    bus_cfg.clk_src = LCD_CLK_SRC_DEFAULT;
    bus_cfg.dc_gpio_num = PIN_DC;
    bus_cfg.wr_gpio_num = PIN_WR;
    for (int i = 0; i < 16; i++) {
        bus_cfg.data_gpio_nums[i] = data_pins[i];
    }
    bus_cfg.bus_width = 16;
    bus_cfg.max_transfer_bytes = frame_bytes;
    bus_cfg.dma_burst_size = 64;
    ESP_ERROR_CHECK(esp_lcd_new_i80_bus(&bus_cfg, &bus));

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_i80_config_t io_cfg = {};
    io_cfg.cs_gpio_num = -1;
    io_cfg.pclk_hz = LCD_PCLK_HZ;
    io_cfg.trans_queue_depth = 4;
    io_cfg.on_color_trans_done = on_done;
    io_cfg.user_ctx = user_ctx;
    io_cfg.dc_levels.dc_idle_level = 0;
    io_cfg.dc_levels.dc_cmd_level = 0;
    io_cfg.dc_levels.dc_dummy_level = 0;
    io_cfg.dc_levels.dc_data_level = 1;
    io_cfg.lcd_cmd_bits = 16;
    io_cfg.lcd_param_bits = 16;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i80(bus, &io_cfg, &io));

    const uint32_t div = 80000000 / LCD_PCLK_HZ;
    ESP_LOGI(TAG, "PCLK 요청 %u Hz → 실제 %u Hz (80MHz / %u)",
             (unsigned)LCD_PCLK_HZ, (unsigned)(80000000 / div), (unsigned)div);

    esp_lcd_panel_handle_t panel = NULL;
    esp_lcd_panel_dev_config_t panel_cfg = {};
    panel_cfg.reset_gpio_num = -1;
    panel_cfg.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    panel_cfg.bits_per_pixel = 16;
    ESP_ERROR_CHECK(esp_lcd_new_panel_nt35510(io, &panel_cfg, &panel));
    esp_lcd_panel_reset(panel);
    esp_lcd_panel_init(panel);
    // 가로 800x480 (LVGL 프로젝트와 같은 방향)
    esp_lcd_panel_swap_xy(panel, true);
    esp_lcd_panel_mirror(panel, false, true);
    esp_lcd_panel_disp_on_off(panel, true);

    *out_io = io;
    *out_panel = panel;
}

void touch_port_init(esp_lcd_touch_handle_t *out_touch)
{
    spi_bus_config_t buscfg = {};
    buscfg.sclk_io_num = TP_PIN_SCLK;
    buscfg.mosi_io_num = TP_PIN_MOSI;
    buscfg.miso_io_num = TP_PIN_MISO;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = 64;
    ESP_ERROR_CHECK(spi_bus_initialize(TP_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t tp_io = NULL;
    esp_lcd_panel_io_spi_config_t tp_io_cfg = ESP_LCD_TOUCH_IO_SPI_XPT2046_CONFIG(TP_PIN_CS);
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)TP_SPI_HOST, &tp_io_cfg, &tp_io));

    // LVGL 프로젝트에서 확인한 방향 설정과 같음
    esp_lcd_touch_config_t tp_cfg = {};
    tp_cfg.x_max = LCD_V_RES;
    tp_cfg.y_max = LCD_H_RES;
    tp_cfg.rst_gpio_num = GPIO_NUM_NC;
    tp_cfg.int_gpio_num = GPIO_NUM_NC;
    tp_cfg.flags.swap_xy = 1;
    tp_cfg.flags.mirror_x = 0;
    tp_cfg.flags.mirror_y = 0;
    ESP_ERROR_CHECK(esp_lcd_touch_new_spi_xpt2046(tp_io, &tp_cfg, out_touch));
    ESP_LOGI(TAG, "XPT2046 터치 초기화");
}
