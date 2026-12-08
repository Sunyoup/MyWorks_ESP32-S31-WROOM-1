// 릴레이 앱(relay_ui_main.c)과 Wi-Fi·웹서버(wifi_web.c) 사이의 연결
#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- relay_ui_main.c 가 제공 (Modbus 로 실제 읽은 상태와 명령) ---- */
uint8_t  app_relays(void);              // 릴레이 1~4 상태 (비트0 = 릴레이1)
uint8_t  app_inputs(void);              // 입력 IN1~4 상태
bool     app_online(void);              // Modbus 응답 여부
uint32_t app_ok_count(void);
uint32_t app_err_count(void);
void     app_cmd_set(int ch, bool on);  // ch 0~3
void     app_cmd_all(bool on);
const char *app_name(int ch);           // 릴레이 이름 (ch 0~3, NVS 저장, 기본 "RELAY n")

/* ---- wifi_web.c 가 제공 ---- */
typedef enum {
    WIFI_ST_NONE,           // 저장된 SSID 없음
    WIFI_ST_CONNECTING,
    WIFI_ST_CONNECTED,      // IP 받음, 웹서버 동작
    WIFI_ST_FAILED,         // 여러 번 실패 (잠시 뒤 다시 시도)
    WIFI_ST_OFF,            // 사용자가 Disconnect (재부팅해도 유지, Connect 로 다시 켬)
} wifi_st_t;

void      wifi_web_init(void);                          // NVS 의 SSID 로 연결 시작 (nvs_flash_init 후 호출)
wifi_st_t wifi_state(void);
void      wifi_saved_ssid(char *out, int n);
void      wifi_saved_pass(char *out, int n);
void      wifi_ip_str(char *out, int n);                // "192.168.0.23"
void      wifi_connect_new(const char *ssid, const char *pass);   // NVS 저장 후 연결
void      wifi_scan_async(void);                        // 백그라운드 스캔 시작 (연결 중이면 재연결 잠시 멈춤)
void      wifi_resume(void);                            // 스캔 뒤 설정을 안 바꾸고 나가면 재연결 재개
void      wifi_disconnect_user(void);                   // 연결 끊고 자동 재연결 멈춤 (NVS 에 저장)
int       wifi_scan_results(char ssids[][33], int8_t *rssi, int max);  // 스캔 중 -1, 끝나면 개수(한 번만)
void      web_notify(void);                             // 상태가 바뀜 → 모든 웹 브라우저에 전송

#ifdef __cplusplus
}
#endif
