// ============================================================
//  esp32cam_aruco_test.ino  —  ESP32-CAM → node_signal 브리지 → RPi
//  (UART 전송 테스트 버전)
//
//  역할: 카메라 JPEG 캡처 → Serial2(GPIO17) → node_signal GPIO16
//        node_signal UART2 브리지 → RPi /dev/ttyAMA5
//        RPi aruco_uart_test 로 ArUco 마커 ID 로그 확인
//
//  테스트 특화:
//    - USB Serial(115200)로 프레임 번호 / 크기 / 전송 시간 상세 출력
//    - 2초마다 1회 alive 출력
//
//  배선:
//    ESP32-CAM  GPIO17 (TX2) ─── node_signal GPIO16 (UART2 RX)
//    ESP32-CAM  GND           ─── node_signal GND
//
//  데이터 경로:
//    ESP32-CAM → [raw JPEG 921600baud] → node_signal(브리지)
//                                      → RPi GPIO15 (/dev/ttyAMA5)
//
//  주의: AI-Thinker ESP32-CAM 기준
//        업로드 중에는 GPIO17 RX 장치를 분리할 것
// ============================================================

#include "esp_camera.h"

// ── UART 설정 ─────────────────────────────────
#define UART_TX_PIN          17      // Serial2 TX → node_signal GPIO16
#define UART_BAUD            921600

// ── 캡처 주기 ─────────────────────────────────
#define CAPTURE_INTERVAL_MS  200     // 5fps

// ── AI-Thinker ESP32-CAM 핀 ───────────────────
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

static unsigned long lastCapture  = 0;
static unsigned long lastAlive    = 0;
static uint32_t      frameCount   = 0;

// ── 카메라 초기화 ─────────────────────────────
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
        Serial.printf("[CAM] 초기화 실패: 0x%x → 무한 재시도\n", err);
        while (true) delay(1000);
    }
    Serial.println("[CAM] 초기화 완료 (QVGA 320×240 JPEG quality=15)");
}

void setup() {
    // USB Serial — 테스트 로그 출력용
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== esp32cam_aruco_test 부팅 ===");
    Serial.printf("[UART2] TX=GPIO%d baud=%d\n", UART_TX_PIN, UART_BAUD);

    // Serial2: TX=GPIO17 → node_signal GPIO16, RX 불필요(-1)
    Serial2.begin(UART_BAUD, SERIAL_8N1, -1, UART_TX_PIN);

    initCamera();

    Serial.println("[READY] 캡처 시작...");
    Serial.println("  데이터 경로: ESP32-CAM → node_signal → RPi /dev/ttyAMA5");
    Serial.println("  RPi 측 확인: ./aruco_uart_test /dev/ttyAMA5\n");
}

void loop() {
    unsigned long now = millis();

    // 2초마다 alive 출력
    if (now - lastAlive >= 2000) {
        lastAlive = now;
        Serial.printf("[ALIVE] frame=%u uptime=%lus\n",
                      frameCount, now / 1000);
    }

    if (now - lastCapture < CAPTURE_INTERVAL_MS) return;
    lastCapture = now;

    unsigned long t0 = millis();
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("[CAM] 캡처 실패");
        return;
    }

    // 전송: JPEG SOI(0xFFD8)~EOI(0xFFD9) 그대로 전송
    // node_signal UART2 브리지가 RPi에 투명하게 전달
    Serial2.write(fb->buf, fb->len);
    Serial2.flush();

    unsigned long elapsed = millis() - t0;
    frameCount++;

    Serial.printf("[TX] frame=%u  size=%u bytes  time=%lums\n",
                  frameCount, fb->len, elapsed);

    esp_camera_fb_return(fb);
}
