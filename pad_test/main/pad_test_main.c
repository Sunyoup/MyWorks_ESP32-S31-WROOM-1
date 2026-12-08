/*
 * 납땜 점검: 각 GPIO 를 입력으로 두고 내부 풀업/풀다운을 차례로 켜서 읽는다.
 *   풀업 1, 풀다운 0 → 정상 (아무 데도 안 붙음)
 *   풀업 0           → GND 에 닿음 (캡톤 테이프 불량 또는 GND 브리지)
 *   풀다운 1         → 3.3V 나 HIGH 신호에 닿음
 * 출력으로 구동하지 않으므로 단락되어 있어도 안전하다.
 */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"

typedef struct {
    int gpio;
    const char *where;
} pin_t;

// 뒷면 안쪽 패드 (모듈 핀 42~53, 56~61)
static const pin_t inner[] = {
    {8, "42"}, {9, "43"}, {10, "44"}, {11, "45"}, {12, "46"}, {13, "47"},
    {14, "48"}, {15, "49"}, {16, "50"}, {17, "51"}, {18, "52"}, {19, "53"},
    {48, "56"}, {49, "57"}, {50, "58"}, {51, "59"}, {52, "60"}, {53, "61"},
};

// 가장자리 핀 (USB 33/34, UART 58/59 제외)
static const pin_t edge[] = {
    {2, "4"}, {3, "5"}, {4, "6"}, {5, "7"}, {0, "8"}, {1, "9"}, {6, "10"}, {7, "11"},
    {35, "12"}, {20, "15"}, {21, "16"}, {22, "17"}, {23, "18"}, {24, "19"}, {25, "20"},
    {36, "21"}, {37, "22"}, {38, "23"}, {39, "24"}, {40, "25"}, {60, "26"}, {61, "27"},
    {42, "28"}, {43, "29"}, {44, "30"}, {45, "31"}, {46, "32"}, {47, "33"},
    {54, "34"}, {55, "35"}, {56, "38"}, {57, "39"},
};

static int read_with(int gpio, gpio_pull_mode_t pull)
{
    gpio_set_pull_mode(gpio, pull);
    vTaskDelay(pdMS_TO_TICKS(5));
    return gpio_get_level(gpio);
}

static int check(const char *title, const pin_t *pins, int n)
{
    int bad = 0;
    printf("\n== %s ==\n", title);
    printf("GPIO  모듈핀  풀업  풀다운  판정\n");
    for (int i = 0; i < n; i++) {
        int g = pins[i].gpio;
        gpio_reset_pin(g);
        gpio_set_direction(g, GPIO_MODE_INPUT);
        int up = read_with(g, GPIO_PULLUP_ONLY);
        int down = read_with(g, GPIO_PULLDOWN_ONLY);
        gpio_set_pull_mode(g, GPIO_FLOATING);
        const char *verdict = "OK";
        if (up == 0) {
            verdict = "GND 에 닿음!";
            bad++;
        } else if (down == 1) {
            verdict = "HIGH 에 닿음 (외부 풀업일 수 있음)";
            bad++;
        }
        printf("%4d  %5s   %d     %d     %s\n", g, pins[i].where, up, down, verdict);
    }
    return bad;
}

void app_main(void)
{
    while (1) {
    vTaskDelay(pdMS_TO_TICKS(5000));
    int bad_inner = check("뒷면 안쪽 패드", inner, sizeof(inner) / sizeof(inner[0]));
    int bad_edge = check("가장자리 핀", edge, sizeof(edge) / sizeof(edge[0]));
    printf("\n결과: 안쪽 패드 이상 %d 개, 가장자리 핀 이상 %d 개\n", bad_inner, bad_edge);
    printf("(USB_DP/DM 패드는 GPIO 가 아니라서 점검하지 않음)\n");
    }
}
