// =============================================================
//  esp32cam_wifi.ino  —  ESP32-CAM → RPi WiFi TCP 직접 전송
//
//  배선: 전선 불필요 (WiFi)
//
//  동작:
//    1. ESP32-CAM이 WiFi AP에 연결
//    2. RPi TCP 서버(포트 5005)에 클라이언트로 접속
//    3. 200ms(5fps) 간격으로 raw JPEG 스트림 전송
//    4. RPi에서 SOI(0xFFD8)/EOI(0xFFD9)로 프레임 파싱
//
//  설정:
//    아래 WIFI_SSID, WIFI_PASS, RPI_HOST 를 수정하세요
//
//  업로드 방법 (AI Thinker):
//    GPIO0 → GND 연결 → 리셋 → Upload → 완료 후 GPIO0 분리 → 리셋
// =============================================================

#include "esp_camera.h"
#include <WiFi.h>

// ── 사용자 설정 (반드시 수정) ───────────────────────────────
#define WIFI_SSID   "GOODMILK"         // WiFi 이름
#define WIFI_PASS   "kTw2530!"     // WiFi 비밀번호
#define RPI_HOST    "192.168.0.12"     // RPi IP 주소
#define RPI_PORT    5005                // RPi TCP 수신 포트

// ── 캡처 주기 ───────────────────────────────────────────────
#define CAPTURE_INTERVAL_MS  200        // 5fps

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

static uint32_t      frameCount  = 0;
static unsigned long lastCapture = 0;
static unsigned long lastAlive   = 0;
static WiFiClient    client;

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

    if (psramFound()) {
        cfg.frame_size   = FRAMESIZE_QVGA;   // 320×240
        cfg.jpeg_quality = 15;
        cfg.fb_count     = 2;
        Serial.println("[CAM] PSRAM 있음 → QVGA 320×240");
    } else {
        cfg.frame_size   = FRAMESIZE_QQVGA;  // 160×120
        cfg.jpeg_quality = 12;
        cfg.fb_count     = 1;
        Serial.println("[CAM] PSRAM 없음 → QQVGA 160×120");
    }

    if (esp_camera_init(&cfg) != ESP_OK) {
        Serial.println("[CAM] 초기화 실패 — 재부팅");
        ESP.restart();
    }
    Serial.println("[CAM] 초기화 완료");

    // 센서 안정화: 첫 3프레임 버림
    for (int i = 0; i < 3; i++) {
        camera_fb_t* wb = esp_camera_fb_get();
        if (wb) esp_camera_fb_return(wb);
        delay(100);
    }
}

// ── WiFi 연결 ────────────────────────────────────────────────
static void connectWifi() {
    Serial.printf("[WiFi] SSID: %s 연결 중...\n", WIFI_SSID);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    int tries = 0;
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
        if (++tries > 40) {
            Serial.println("\n[WiFi] 연결 실패 — 재부팅");
            ESP.restart();
        }
    }
    Serial.printf("\n[WiFi] 연결 완료: %s\n", WiFi.localIP().toString().c_str());
}

// ── RPi TCP 서버 접속 ────────────────────────────────────────
static bool connectRPi() {
    Serial.printf("[TCP] %s:%d 접속 중...\n", RPI_HOST, RPI_PORT);
    if (!client.connect(RPI_HOST, RPI_PORT)) {
        Serial.println("[TCP] 접속 실패");
        return false;
    }
    Serial.println("[TCP] 접속 성공");
    return true;
}

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n=== esp32cam_wifi 부팅 ===");

    initCamera();
    connectWifi();
    connectRPi();

    Serial.println("[READY] 전송 시작");
}

void loop() {
    unsigned long now = millis();

    // 2초마다 alive 로그
    if (now - lastAlive >= 2000) {
        lastAlive = now;
        Serial.printf("[ALIVE] frame=%u  uptime=%lus  WiFi=%s\n",
                      frameCount, now / 1000UL,
                      WiFi.isConnected() ? "OK" : "DISCONNECTED");
    }

    // WiFi 재연결
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[WiFi] 연결 끊김 — 재연결");
        connectWifi();
    }

    // TCP 재연결
    if (!client.connected()) {
        Serial.println("[TCP] 연결 끊김 — 5초 후 재시도");
        client.stop();
        delay(5000);
        connectRPi();
        return;
    }

    // 캡처 주기 대기
    if (now - lastCapture < CAPTURE_INTERVAL_MS) return;
    lastCapture = now;

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("[CAM] 캡처 실패");
        return;
    }

    // TCP로 raw JPEG 전송 (SOI 0xFFD8 ~ EOI 0xFFD9)
    // RPi cam_aruco.py 가 SOI/EOI 경계로 프레임 파싱
    size_t sent = client.write(fb->buf, fb->len);
    esp_camera_fb_return(fb);

    if (sent == 0) {
        Serial.println("[TCP] 전송 실패");
        return;
    }

    frameCount++;
    if (frameCount % 25 == 0) {  // 5초마다 한 번씩 로그
        Serial.printf("[FRAME #%u] %u bytes  (5초마다 출력)\n",
                      frameCount, (unsigned)sent);
    }
}
