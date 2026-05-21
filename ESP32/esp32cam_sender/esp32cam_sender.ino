// ============================================================
//  esp32cam_sender.ino
//  역할: 카메라 캡처 → UART Serial2 → node_signal ESP32 → RPi 전달
//
//  배선:
//    ESP32-CAM  GPIO17 (TX2) ── node_signal GPIO16 (RX, UART2)
//    ESP32-CAM  GND           ── node_signal GND
//
//  데이터 흐름:
//    ESP32-CAM → [raw JPEG] → node_signal (투명 브리지) → RPi /dev/ttyAMA5
// ============================================================

#include "esp_camera.h"

// ── UART 설정 ─────────────────────────────────
#define UART_TX_PIN          17      // Serial2 TX (GPIO17) → node_signal GPIO16
#define UART_BAUD            921600  // ~87ms / 8KB frame (5fps 충분)

// ── 캡처 주기 (ms) ───────────────────────────
#define CAPTURE_INTERVAL_MS  200     // 5fps

// ── AI-Thinker ESP32-CAM 핀 고정 ─────────────
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

static unsigned long lastCapture = 0;

void initCamera() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0       = Y2_GPIO_NUM;
    config.pin_d1       = Y3_GPIO_NUM;
    config.pin_d2       = Y4_GPIO_NUM;
    config.pin_d3       = Y5_GPIO_NUM;
    config.pin_d4       = Y6_GPIO_NUM;
    config.pin_d5       = Y7_GPIO_NUM;
    config.pin_d6       = Y8_GPIO_NUM;
    config.pin_d7       = Y9_GPIO_NUM;
    config.pin_xclk     = XCLK_GPIO_NUM;
    config.pin_pclk     = PCLK_GPIO_NUM;
    config.pin_vsync    = VSYNC_GPIO_NUM;
    config.pin_href     = HREF_GPIO_NUM;
    config.pin_sscb_sda = SIOD_GPIO_NUM;
    config.pin_sscb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn     = PWDN_GPIO_NUM;
    config.pin_reset    = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_JPEG;

    // ArUco 인식에는 QVGA 충분, UART 대역폭 절약
    config.frame_size   = FRAMESIZE_QVGA;  // 320×240
    config.jpeg_quality = 15;
    config.fb_count     = 1;

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("[CAM] 초기화 실패: 0x%x\n", err);
        return;
    }
    Serial.println("[CAM] 초기화 완료");
}

void setup() {
    // Serial2: TX=GPIO17 (→ node_signal GPIO16), RX 불필요
    Serial2.begin(UART_BAUD, SERIAL_8N1, -1, UART_TX_PIN);
    initCamera();
}

void loop() {
    if (millis() - lastCapture < CAPTURE_INTERVAL_MS) return;
    lastCapture = millis();

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) return;

    // JPEG는 0xFFD8(SOI)로 시작, 0xFFD9(EOI)로 끝남
    // RPi aruco_cam_receiver.py 가 이 패턴으로 프레임 경계 자동 파싱
    Serial2.write(fb->buf, fb->len);
    Serial2.flush();

    esp_camera_fb_return(fb);
}
