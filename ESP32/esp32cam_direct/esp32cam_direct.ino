// =============================================================
//  esp32cam_direct.ino  —  ESP32-CAM → RPi UART 직결 버전
//
//  배선:
//    ESP32-CAM  GPIO17 (TX2)  ──→  RPi Pin 10 (GPIO15, RXD5)
//    ESP32-CAM  GND           ───  RPi Pin 6  (GND)
//
//  RPi 설정 (/boot/firmware/config.txt 에 추가 후 재부팅):
//    dtoverlay=uart5
//
//  RPi 수신 프로그램:
//    python3 raspberryPI/cam_aruco.py
//
//  보드 선택 (Arduino IDE):
//    AI Thinker ESP32-CAM
//
//  주의: 업로드 시 GPIO17 RX 측 장치를 분리할 것
// =============================================================

#include "esp_camera.h"

// ── UART 설정 ──────────────────────────────────────────────
//  TX 전용 (RPi가 RX만 하므로 RX 핀 불필요)
#define UART_TX_PIN         17      // GPIO17 → RPi GPIO15
#define UART_BAUD           921600

// ── 캡처 주기 ───────────────────────────────────────────────
#define CAPTURE_INTERVAL_MS 200     // 5fps

// ── AI-Thinker ESP32-CAM 핀 (고정값, 수정 금지) ─────────────
#define PWDN_GPIO_NUM   32
#define RESET_GPIO_NUM  -1
#define XCLK_GPIO_NUM    0
#define SIOD_GPIO_NUM   26
#define SIOC_GPIO_NUM   27
#define Y9_GPIO_NUM     35
#define Y8_GPIO_NUM     34
#define Y7_GPIO_NUM     39
#define Y6_GPIO_NUM     36
#define Y5_GPIO_NUM     21
#define Y4_GPIO_NUM     19
#define Y3_GPIO_NUM     18
#define Y2_GPIO_NUM      5
#define VSYNC_GPIO_NUM  25
#define HREF_GPIO_NUM   23
#define PCLK_GPIO_NUM   22

static unsigned long lastCapture = 0;
static unsigned long lastAlive   = 0;
static uint32_t      frameCount  = 0;

// ── 카메라 초기화 ────────────────────────────────────────────
static void initCamera() {
    camera_config_t cfg;
    cfg.ledc_channel = LEDC_CHANNEL_0;
    cfg.ledc_timer   = LEDC_TIMER_0;
    cfg.pin_d0  = Y2_GPIO_NUM;  cfg.pin_d1 = Y3_GPIO_NUM;
    cfg.pin_d2  = Y4_GPIO_NUM;  cfg.pin_d3 = Y5_GPIO_NUM;
    cfg.pin_d4  = Y6_GPIO_NUM;  cfg.pin_d5 = Y7_GPIO_NUM;
    cfg.pin_d6  = Y8_GPIO_NUM;  cfg.pin_d7 = Y9_GPIO_NUM;
    cfg.pin_xclk     = XCLK_GPIO_NUM;
    cfg.pin_pclk     = PCLK_GPIO_NUM;
    cfg.pin_vsync    = VSYNC_GPIO_NUM;
    cfg.pin_href     = HREF_GPIO_NUM;
    cfg.pin_sscb_sda = SIOD_GPIO_NUM;
    cfg.pin_sscb_scl = SIOC_GPIO_NUM;
    cfg.pin_pwdn     = PWDN_GPIO_NUM;
    cfg.pin_reset    = RESET_GPIO_NUM;
    cfg.xclk_freq_hz = 20000000;
    cfg.pixel_format = PIXFORMAT_JPEG;
    cfg.frame_size   = FRAMESIZE_QVGA;  // 320×240 (ArUco에 충분)
    cfg.jpeg_quality = 15;              // 낮을수록 고화질 (10~15 권장)
    cfg.fb_count     = 1;

    esp_err_t err = esp_camera_init(&cfg);
    if (err != ESP_OK) {
        Serial.printf("[CAM] 초기화 실패 0x%x — 무한 재시도\n", err);
        while (true) delay(1000);
    }
    Serial.println("[CAM] 초기화 완료 (QVGA 320×240, JPEG quality=15)");
}

void setup() {
    // USB Serial — 디버그 로그
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== esp32cam_direct 부팅 ===");
    Serial.printf("[UART] TX=GPIO%d  baud=%d\n", UART_TX_PIN, UART_BAUD);

    // Serial2: TX=GPIO17, RX 사용 안 함(-1)
    Serial2.begin(UART_BAUD, SERIAL_8N1, -1, UART_TX_PIN);

    initCamera();

    Serial.println("[READY] RPi 연결 대기 중...");
    Serial.println("  배선: GPIO17(TX) → RPi GPIO15(RX, /dev/ttyAMA5)");
    Serial.println("  RPi : python3 cam_aruco.py\n");
}

void loop() {
    unsigned long now = millis();

    // 2초마다 alive 로그
    if (now - lastAlive >= 2000) {
        lastAlive = now;
        Serial.printf("[ALIVE] frame=%u  uptime=%lus\n",
                      frameCount, now / 1000UL);
    }

    // 캡처 주기 대기
    if (now - lastCapture < CAPTURE_INTERVAL_MS) return;
    lastCapture = now;

    unsigned long t0 = millis();

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("[CAM] 캡처 실패");
        return;
    }

    // raw JPEG 전송 (SOI 0xFFD8 ~ EOI 0xFFD9)
    // RPi가 SOI/EOI 패턴으로 프레임 경계 파싱
    Serial2.write(fb->buf, fb->len);
    Serial2.flush();

    unsigned long elapsed = millis() - t0;
    frameCount++;

    Serial.printf("[FRAME #%u] %u bytes → %lums\n",
                  frameCount, fb->len, elapsed);

    esp_camera_fb_return(fb);
}
