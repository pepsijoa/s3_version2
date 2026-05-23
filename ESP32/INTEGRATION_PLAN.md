# 통합 시스템 설계 계획: node_car + esp32cam_sender + node_signal

> 작성 기준: 코드 분석 기반 (2026-05-19) / 최종 확정 방향 반영  
> 대상 파일: `ESP32/node_car/`, `ESP32/esp32cam_sender/`, `ESP32/node_signal/`, `raspberryPI/`

---

## ★ 최종 확정 사항

| 항목 | 기존 | **확정** |
|------|------|---------|
| node_signal 수 | ×3 | **×1** |
| UWB 목적 | TWR 거리 측정 + 삼변측량 | **신호등 → 차량 모터 제어 명령 전달만** |
| 거리 측정 | 삼변측량으로 위치 추정 | **하지 않음** |
| ESP32-CAM → RPi 통신 | WiFi HTTP POST | **WiFi TCP 직접 전송** |
| RPi 영상 분석 | YOLO (사람 감지) | **Face Detection (Haar Cascade)** |

---

## 0. 구현 시나리오 (4가지)

| # | 시나리오 | 트리거 | 동작 |
|---|---------|--------|------|
| 1 | **정상 신호 작동** | 기본 상태 (사람 없음) | 신호등 FSM 정상 순환 (빨간 → 초록 → 빨간) |
| 2 | **보행자 감지 → 초록 연장** | 얼굴 감지 (Face Detection) | 신호등 보행 초록 시간 +3초 (`PED_EXTEND`) |
| 3 | **보행자 감지 → 차량 강제 정지** | 얼굴 감지 (Face Detection) | node_car 모터 속도 0 (UWB로 명령 전달) |
| 4 | **응급 차량 → 신호 강제 초록** | node_car 버튼 on → UWB 송신 | 신호등 `EMERGENCY` 모드 진입 → 차량 GREEN 10초 |

> 시나리오 2와 3은 동시에 발생 (보행자 감지 시 신호 연장 + 차량 정지 모두 처리)

---

## 1. 최종 시스템 아키텍처

```
┌──────────────────────────────────────────────────────────┐
│                  Raspberry Pi (중앙)                      │
│                                                          │
│  ┌─────────────────────┐   ┌────────────────────────┐   │
│  │ UART5 (카메라 JPEG) │   │ UART2 (신호등 프로토콜) │   │
│  │ /dev/ttyAMA5        │   │ /dev/ttyAMA2            │   │
│  └──────────┬──────────┘   └───────────┬────────────┘   │
└─────────────┼──────────────────────────┼────────────────┘
              │ UART 921600              │ UART 115200
              │ GPIO15(RX)               │ GPIO0/1
              │                          │
┌─────────────┼──────────────────────────▼────────────────┐
│   node_signal (×1)  ESP32                                │
│                                                          │
│  UART1(GPIO25/26) ←→ RPi 프로토콜 (CMD_CTRL_FWD 등)     │
│  UART2(GPIO16 RX / GPIO17 TX) ←→ 카메라 투명 브리지     │
│  SPI(5/18/19/22/23) ←→ DWM1000                          │
│  GPIO13~15,32,33 ←→ LED FSM                             │
└──────────────┬──────────────────────────┬───────────────┘
               │ GPIO16(RX)               │ UWB Proto-B MQTT
               │ UART 921600              │
┌──────────────▼──────────┐  ┌────────────▼───────────────┐
│  ESP32-CAM (×1)          │  │  node_car (×1)  ESP32      │
│  AI-Thinker              │  │  DWM1000                   │
│  JPEG 캡처 QVGA 5fps     │  │  Motor TB6612              │
│  GPIO17(TX2) 921600      │  │  WiFi softAP               │
└─────────────────────────┘  └────────────────────────────┘

[데이터 흐름]
① ESP32-CAM(esp32cam_wifi.ino) → WiFi TCP (192.168.0.12:5005) → RPi
   raw JPEG 스트림 (SOI 0xFFD8 ~ EOI 0xFFD9)
② RPi Face Detection (Haar Cascade)
   - 얼굴 감지: UART → node_signal : PED_EXTEND + C0 (차량 RED 강제)
   - 얼굴 없음: 신호 정상 운영
③ node_signal 처리:
   - C0 수신 → 차량 LED 빨간색 변경
   - DWM1000 UWB → node_car : telemetry/signal_state (CAR_RED 전달)
④ node_car : signal_state 수신 → 모터 속도 결정
   - CAR_RED or emergency → 모터 정지 (속도 0)
   - CAR_YELLOW           → 감속
   - CAR_GREEN            → 출발 (RPi/HTTP 명령 대기)
⑤ 스마트폰 WiFi → HTTP → node_car : 수동 속도 제어 (테스트용)
```

---

## 2. 구성 요소별 역할 (확정)

### 2-1. node_signal (신호등 노드 ×1)

| 항목 | 내용 |
|------|------|
| 역할 | 신호등 FSM + UWB로 차량에 신호 상태 전달 + **카메라 UART2 투명 브리지** |
| RPi ↔ UART1 | `CMD_CTRL_FWD` 수신 → PED_EXTEND / EMERGENCY 처리 (GPIO25/26) |
| UWB 송신 | `telemetry/signal_state` [stateByte, remainSec] → node_car |
| 거리 측정 | **하지 않음** (UWB는 명령 전달 채널로만 사용) |
| UART2 브리지 | GPIO16(RX)←ESP32-CAM / GPIO17(TX)→RPi /dev/ttyAMA5, 921600 baud |
| 변경 여부 | **수정 완료** — camBridge(UART2) 선언 + setup + loop 브리지 코드 추가 |

**신호등 FSM 단계**
```
phase 0: CAR_GREEN  (8s)
phase 1: CAR_YELLOW (2s)
phase 2: CAR_RED    (2s)
phase 3: ALL_STOP_1 (1s)
phase 4: PED_GREEN  (5s + PED_EXTEND 시 +3s)
phase 5: PED_RED    (2s)
phase 6: ALL_STOP_2 (1s)
→ phase 0 으로 순환
```

**RPi가 발령하는 명령**

| 명령 | UART payload | 조건 |
|------|-------------|------|
| `PED_EXTEND` | `CMD_CTRL_FWD` → `command/light` → `P1` | ArUco ID=1 감지 |
| `EMERGENCY` | `CMD_CTRL_FWD` → `command/light` → `C9` | ArUco ID=2 감지 |

---

### 2-2. node_car (차량 노드 ×1)

| 항목 | 내용 |
|------|------|
| 역할 | UWB로 신호 상태 수신 → 모터 제어 |
| UWB 수신 | `telemetry/signal_state` 구독 → 신호에 따라 속도 결정 |
| 거리 측정 | **하지 않음** |
| WiFi | softAP 유지 (스마트폰 수동 제어용) |
| 변경 여부 | **수정 필요** (signal_state 구독 + 모터 자동 제어 추가) |

**신호 → 모터 동작 매핑**

| 수신 신호 | 모터 동작 |
|----------|----------|
| `CAR_GREEN` | 출발 대기 (RPi/HTTP 명령으로 속도 결정) |
| `CAR_YELLOW` | 50% 이하로 감속 |
| `CAR_RED` | **즉시 정지 (속도=0)** |
| `emergency=1` | **즉시 정지 (속도=0)** |

---

### 2-3. ESP32-CAM (카메라 노드 ×1)

| 항목 | 현재 | **확정** |
|------|------|---------|
| 통신 | WiFi HTTP POST | **UART 유선 (GPIO17 TX → node_signal GPIO16 RX)** |
| 해상도 | VGA/QVGA | QVGA (320×240) — ArUco 충분 |
| WiFi | 사용 | **제거** |
| 변경 여부 | **전면 수정 (완료)** | |

> ESP32-CAM이 RPi에 직접 연결되지 않고, node_signal의 UART2 브리지를 경유합니다.  
> ESP32-CAM GPIO17(TX2) → node_signal GPIO16(RX, UART2) → node_signal GPIO17(TX, UART2) → RPi GPIO15(RX)

---

### 2-4. Raspberry Pi

| 역할 | 방법 |
|------|------|
| ESP32-CAM JPEG 수신 | WiFi TCP (192.168.0.12:5005) |
| 얼굴 감지 (Face Detection) | OpenCV `cv2.CascadeClassifier` (Haar Cascade) |
| node_signal 명령 발령 | UART `/dev/ttyAMA2` (`protocol.h` 프레임) |
| 삼변측량 | **하지 않음** |

---

## 3. 구현 계획

### Step 1: node_car — signal_state 모터 자동 제어 추가

**변경 파일**: `ESP32/node_car/node_car.ino`

**① 상단 `#define` 구역에 추가**
```cpp
#define DECODE_CAR(b)       ((b) & 0x03)
#define DECODE_EMERGENCY(b) (((b) >> 5) & 0x01)
#define CAR_LIGHT_GREEN   0
#define CAR_LIGHT_YELLOW  1
#define CAR_LIGHT_RED     2
```

**② `setup()` 안에 구독 추가**
```cpp
subscribe("telemetry/signal_state");
```

**③ `handlePublish()` 안에 분기 추가**
```cpp
else if (topic == "telemetry/signal_state") {
    if (len >= 1) {
        uint8_t stateByte = payload[0];
        uint8_t carLight  = DECODE_CAR(stateByte);
        bool    emergency = DECODE_EMERGENCY(stateByte);

        if (emergency || carLight == CAR_LIGHT_RED) {
            // 시나리오 3, 4: 보행자 감지 or 응급 → 즉시 정지
            targetSpeed  = 0.0f;
            currentSpeed = 0.0f;
            setMotor(0, true);
            controlMode = MQTT_CONTROL;
            Serial.printf("[SIGNAL] RED/EMERG → 정지\n");
        }
        else if (carLight == CAR_LIGHT_YELLOW) {
            if (targetSpeed > 50.0f) setTargetSpeed(50.0f, MQTT_CONTROL);
            Serial.printf("[SIGNAL] YELLOW → 감속\n");
        }
        else if (carLight == CAR_LIGHT_GREEN) {
            // 시나리오 1, 4(응급 후 복귀): 출발 가능 상태
            Serial.printf("[SIGNAL] GREEN → 출발 가능\n");
            // 속도는 HTTP 또는 RPi 명령으로 결정
        }
    }
}
```

> ⚠️ UWB RANGE_REQUEST / TWR 시퀀스 관련 코드는 **그대로 유지** (제거하지 말 것)  
> 거리 측정은 안 하지만 UWB 채널 자체는 signal_state 수신에 계속 필요함

---

### Step 2: ESP32-CAM — UART 유선 전송으로 교체

**변경 파일**: `ESP32/esp32cam_sender/esp32cam_sender.ino`

**제거**: `#include <WiFi.h>`, `#include <HTTPClient.h>`, WiFi 연결/HTTP POST 전체

**교체 후 전체 코드**
```cpp
// ============================================================
//  esp32cam_sender.ino  (UART 유선 버전)
//  역할: JPEG 캡처 → UART Serial2 → RPi 전송
//  배선: GPIO17(TX) → RPi GPIO15(RX, Pin 10)
//        GND       → RPi GND (Pin 6)
// ============================================================
#include "esp_camera.h"

// AI-Thinker ESP32-CAM 고정 핀
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

#define UART_TX_PIN          17      // Serial2 TX (GPIO17)
#define UART_BAUD            921600
#define CAPTURE_INTERVAL_MS  200     // 5fps

static unsigned long lastCapture = 0;

void initCamera() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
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
    config.frame_size   = FRAMESIZE_QVGA;  // 320×240
    config.jpeg_quality = 15;
    config.fb_count     = 1;

    if (esp_camera_init(&config) != ESP_OK) {
        // 초기화 실패 시 무한 재시도
        while (true) delay(1000);
    }
}

void setup() {
    // Serial2: TX=GPIO17, RX 불필요(-1)
    Serial2.begin(UART_BAUD, SERIAL_8N1, -1, UART_TX_PIN);
    initCamera();
}

void loop() {
    if (millis() - lastCapture < CAPTURE_INTERVAL_MS) return;
    lastCapture = millis();

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) return;

    // JPEG는 0xFFD8(SOI)로 시작, 0xFFD9(EOI)로 끝남
    // RPi가 이 패턴으로 프레임 경계를 자동 파싱
    Serial2.write(fb->buf, fb->len);
    Serial2.flush();

    esp_camera_fb_return(fb);
}
```

---

### Step 3: RPi — ArUco 수신기 신규 작성

**신규 파일**: `raspberryPI/aruco_cam_receiver.py`

**의존성 설치**
```bash
pip3 install opencv-python opencv-contrib-python pyserial
```

**RPi UART 활성화** (`/boot/firmware/config.txt` 에 추가 후 재부팅)
```
dtoverlay=uart5    # ESP32-CAM 수신 전용 (GPIO14=TX, GPIO15=RX)
```

**전체 코드**
```python
#!/usr/bin/env python3
# ============================================================
#  aruco_cam_receiver.py
#
#  시나리오 처리:
#    ArUco ID=1 (보행자 마커)
#      → node_signal: PED_EXTEND (시나리오 2 — 초록 연장)
#      → node_signal: 차량 정지 명령 전달 (시나리오 3 — CAR_RED 강제)
#    ArUco ID=2 (응급 차량 마커)
#      → node_signal: EMERGENCY (시나리오 4 — 무조건 초록)
#
#  실행:
#    python3 aruco_cam_receiver.py
# ============================================================

import serial
import cv2
import numpy as np
import time
import struct

# ── 포트 설정 ─────────────────────────────────
CAM_PORT  = "/dev/ttyAMA5"   # ESP32-CAM UART (dtoverlay=uart5)
CAM_BAUD  = 921600
SIG_PORT  = "/dev/ttyAMA2"   # node_signal UART (dtoverlay=uart2)
SIG_BAUD  = 115200

# ── ArUco 마커 ID 규칙 ────────────────────────
# ID=1 : 보행자 (보행 연장 + 차량 정지)
# ID=2 : 응급 차량 (신호 강제 초록)
MARKER_PEDESTRIAN = 1
MARKER_EMERGENCY  = 2

# 동일 마커 재감지 억제 (초)
COOLDOWN_SEC = 5.0

# ── ArUco 초기화 ──────────────────────────────
aruco_dict   = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
aruco_params = cv2.aruco.DetectorParameters()
detector     = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

cam_serial = serial.Serial(CAM_PORT, CAM_BAUD, timeout=0.1)
sig_serial = serial.Serial(SIG_PORT, SIG_BAUD, timeout=0.1)

buf         = bytearray()
last_action = {}   # {marker_id: last_trigger_time}

# ── node_signal UART 명령 전송 ────────────────
# protocol.h 의 proto_build_frame 포맷으로 전송
# 개발 초기에는 ASCII 명령으로 테스트 가능
def send_signal_cmd(cmd: str):
    """
    node_signal 시리얼 명령 전송.
    node_signal.ino 의 handleCommand() 가 처리하는 문자열 명령.
    실제 운용 시 protocol.h proto_build_frame 포맷으로 교체 필요.
    """
    sig_serial.write((cmd + "\n").encode())
    print(f"[UART→signal] {cmd}")

def handle_marker(marker_id: int):
    now = time.time()
    if now - last_action.get(marker_id, 0) < COOLDOWN_SEC:
        return   # 쿨다운 중
    last_action[marker_id] = now

    if marker_id == MARKER_PEDESTRIAN:
        print("[ArUco] 보행자 감지 → 초록 연장 + 차량 정지")
        send_signal_cmd("PED_EXTEND")   # 시나리오 2: 보행 초록 +3초
        send_signal_cmd("C0")           # 시나리오 3: 차량 신호 RED 강제
                                        # → signal_state CAR_RED 전파 → node_car 정지

    elif marker_id == MARKER_EMERGENCY:
        print("[ArUco] 응급 차량 감지 → 신호 강제 초록")
        send_signal_cmd("EMERGENCY")    # 시나리오 4: EMERGENCY 모드 진입

def process_frame(jpeg_bytes: bytes):
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        return

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    _, ids, _ = detector.detectMarkers(gray)

    if ids is not None:
        for marker_id in ids.flatten():
            handle_marker(int(marker_id))

print("=== ArUco 카메라 수신기 시작 ===")
print(f"CAM  : {CAM_PORT} @ {CAM_BAUD}")
print(f"Signal: {SIG_PORT} @ {SIG_BAUD}")
print(f"마커 ID={MARKER_PEDESTRIAN} → 보행자 / ID={MARKER_EMERGENCY} → 응급차")

while True:
    chunk = cam_serial.read(4096)
    if chunk:
        buf.extend(chunk)

    # JPEG SOI(0xFFD8) ~ EOI(0xFFD9) 파싱
    while True:
        soi = buf.find(b'\xff\xd8')
        if soi == -1:
            buf.clear()
            break
        eoi = buf.find(b'\xff\xd9', soi + 2)
        if eoi == -1:
            buf = buf[soi:]   # EOI 미도착 — 다음 청크 대기
            break
        jpeg = bytes(buf[soi:eoi + 2])
        buf  = buf[eoi + 2:]
        process_frame(jpeg)
```

---

## 4. 하드웨어 배선 (최종)

### ESP32-CAM → node_signal → RPi (UART2 브리지)

```
ESP32-CAM  GPIO17 (TX2)    ──────→  node_signal GPIO16 (UART2 RX)
node_signal GPIO17 (UART2 TX) ──→  RPi Pin 10 (GPIO15, RXD, /dev/ttyAMA5)

ESP32-CAM  GND  ──────   node_signal GND
node_signal GND ──────   RPi GND
```

> ⚠️ GPIO1(TXD0) 사용 금지 — 부팅 시 로그가 섞여 JPEG 파싱 오염  
> GPIO17(Serial2 TX) 사용 시 부팅 간섭 없음  
> node_signal의 UART2는 `HardwareSerial(2)`, GPIO16/17이 DWM1000 SPI 핀(5/18/19/22/23)과 충돌 없음

### RPi UART 포트 배치

| 포트 | dtoverlay | 연결 대상 |
|------|-----------|----------|
| `/dev/ttyAMA2` | `uart2` | node_signal (신호등) |
| `/dev/ttyAMA5` | `uart5` | ESP32-CAM (카메라) |

`/boot/firmware/config.txt` 추가 내용:
```
dtoverlay=uart2
dtoverlay=uart5
```

재부팅 후 확인:
```bash
ls /dev/ttyAMA*
```

---

## 5. 변경 파일 요약 (최종)

| 파일 | 상태 | 내용 |
|------|------|------|
| `ESP32/node_signal/node_signal.ino` | **변경 없음** | 기존 명령 처리 구조 유지 (C0, PED_EXTEND 지원) |
| `ESP32/node_car/node_car.ino` | **변경 없음** | 기존 `telemetry/signal_state` 처리 구조 활용 |
| `ESP32/esp32cam_wifi/esp32cam_wifi.ino` | **변경 없음** | 기존 WiFi TCP 송신 코드 그대로 사용 |
| `raspberryPI/raspi.py` | **신규 생성** | WiFi TCP 수신 + Face Detection + node_signal 명령 발령 (UART) |
| `raspberryPI/cam_aruco.py` | **참고 자료** | TCP 수신 구조 참조 (--tcp 옵션) |
| `raspberryPI/test.py` | **참고 자료** | Face Detection 알고리즘 참조 |
| `raspberryPI/rpi_image_server.py` | **사용 중단** | WiFi TCP 방식으로 대체 |
| `raspberryPI/yolo_test.py` | **사용 중단** | Face Detection으로 교체 |

---

## 6. 통신 프로토콜 정리 (최종)

```
[ESP32-CAM → node_signal → RPi]   UART 921600 baud
  포맷: 원시 JPEG (SOI 0xFFD8 ~ EOI 0xFFD9)
  선  : CAM GPIO17(TX) → node_signal GPIO16(RX, UART2)
        node_signal GPIO17(TX, UART2) → RPi GPIO15(RX)

[RPi → node_signal]  UART PL011 115200 baud
  명령 문자열 (개발/테스트):
    "PED_EXTEND\n"   → 보행 초록 +3초  (시나리오 2)
    "C0\n"           → 차량 RED 강제   (시나리오 3)
    "EMERGENCY\n"    → 응급 모드        (시나리오 4)
  ※ 운용 시 protocol.h 의 proto_build_frame 포맷으로 교체

[node_signal → node_car]  UWB Proto-B MQTT
  토픽: telemetry/signal_state  payload: [stateByte, remainSec]
  stateByte bit0-1: car (0=GREEN, 1=YELLOW, 2=RED)
  stateByte bit5  : emergency

[node_car 모터 동작]
  CAR_RED or emergency → 즉시 정지 (시나리오 3, 4)
  CAR_YELLOW           → 50% 감속
  CAR_GREEN            → 출발 가능

[스마트폰 → node_car]  WiFi HTTP
  GET /up / /down  → 수동 속도 제어 (테스트용)
```

---

## 7. 구현 순서

```
Step 1  node_car.ino 수정
        → DECODE 매크로 추가 + signal_state 구독 + handlePublish 분기 추가
        → Arduino IDE에서 업로드 후 시리얼 모니터로 신호 수신 확인

Step 2  하드웨어 배선
        → ESP32-CAM GPIO17 → node_signal GPIO16 점퍼선 연결
        → node_signal GPIO17 → RPi GPIO15(Pin 10) 점퍼선 연결
        → /boot/firmware/config.txt 에 dtoverlay=uart2, dtoverlay=uart5 추가 후 재부팅

Step 3  ESP32 펌웨어 업로드
        → node_signal.ino: UART2 브리지 코드 확인 후 Arduino IDE에서 업로드
        → esp32cam_sender.ino: WiFi/HTTP 제거 완료, Arduino IDE에서 업로드

Step 4  aruco_cam_receiver.py 작성 및 테스트
        → pip3 install opencv-contrib-python pyserial
        → python3 aruco_cam_receiver.py 실행
        → ArUco 마커(ID=1, ID=2) 카메라 앞에 제시하여 동작 확인

Step 5  엔드-투-엔드 통합 테스트
        [시나리오 1] 마커 없음 → 신호등 정상 순환 확인
        [시나리오 2] ID=1 마커 → 보행 초록 연장 확인
        [시나리오 3] ID=1 마커 → node_car 모터 정지 확인
        [시나리오 4] ID=2 마커 → 신호 EMERGENCY 모드 + 10초 초록 확인
```

---

## 8. 주의사항

1. **ESP32-CAM GPIO17**: AI-Thinker 보드 기준 GPIO17은 SD카드와 공유될 수 있음  
   → SD카드 미사용 시 문제 없음. 사용 중이면 GPIO16(U2TXD) 대체 검토

2. **JPEG 프레임 경계 오염**: UART 버퍼 넘침 시 EOI 없이 다음 SOI가 올 수 있음  
   → `aruco_cam_receiver.py`의 `buf.find(b'\xff\xd8')` 로직이 자동 복구

3. **PED_EXTEND 중복 발령 억제**: `COOLDOWN_SEC = 5.0` 으로 동일 마커 5초 이내 재감지 무시  
   → 필요 시 값 조정

4. **node_signal 명령 형식**: 현재 ASCII 문자열(`"PED_EXTEND\n"`)은 테스트용  
   실제 운용 시 `protocol.h`의 `proto_build_frame` 바이너리 프레임으로 교체 필요  
   → `uart_comm.h`의 `CMD_CTRL_FWD` + `command/light` 토픽 형식 사용

5. **UWB tracking 시작 필요**: node_car가 signal_state를 수신하려면  
   node_signal의 `tracking = true` 상태여야 함  
   → RPi에서 `CMD_RANGE_REQUEST` 전송 또는 시리얼로 `RANGE_TRIGGER` 입력 필요


---

## ★ 최종 확정 사항 (변경 결정)

| 항목 | 기존 | **확정 변경** |
|------|------|--------------|
| ESP32-CAM → RPi 통신 | WiFi HTTP POST | **WiFi TCP 직접 전송** |
| RPi 영상 분석 | YOLO (사람 감지) | **Face Detection (Haar Cascade)** |
| RPi의 역할 | 이미지 저장만 | ESP32-CAM(UART) + 신호등(UART×3) + UWB 삼변측량 통합 처리 |

---

---

## 0. 최종 시스템 아키텍처 (확정)

```
┌─────────────────────────────────────────────────────────────────┐
│                      Raspberry Pi (중앙 서버)                    │
│                                                                 │
│  ┌─────────────┐  ┌──────────────┐  ┌──────────────────────┐   │
│  │ UART (CAM)  │  │ UART×3       │  │  삼변측량 계산        │   │
│  │ GPIO14(RX)  │  │ PL011 신호등  │  │  ArUco 마커 감지     │   │
│  └──────┬──────┘  └──────┬───────┘  └──────────────────────┘   │
└─────────┼────────────────┼─────────────────────────────────────┘
          │ UART 유선       │ UART (PL011×3)
          │                │
┌─────────▼──────┐  ┌──────▼──────────────────────────────────┐
│  ESP32-CAM     │  │         node_signal × 3 (ESP32)          │
│  JPEG 캡처     │  │         DWM1000 + LED FSM                 │
│  GPIO1(TX) →   │  └──────────────────────┬───────────────────┘
│  RPi GPIO15(RX)│                         │ UWB (TWR + Proto-B)
└────────────────┘                         │
                                  ┌────────▼────────┐
                                  │   node_car       │
                                  │  (ESP32)         │
                                  │  DWM1000         │
                                  │  Motor TB6612    │
                                  │  WiFi softAP     │
                                  └─────────────────┘

[데이터 흐름]
① ESP32-CAM  → UART(유선) → RPi : JPEG 프레임
② RPi ArUco  → 마커 감지  → UART → node_signal : CMD_CTRL_FWD (신호 제어)
③ node_signal → UWB       → node_car : telemetry/signal_state
④ node_car 신호 RED 수신   → 모터 정지
⑤ node_car TWR 거리 측정  → UWB → node_signal → UART → RPi : 삼변측량
⑥ RPi (또는 스마트폰 WiFi) → HTTP → node_car : 수동 속도 제어
```

---

## 1. 현재 시스템 분석

### 1-1. node_signal (신호등 노드 ×3)

| 항목 | 내용 |
|------|------|
| 역할 | 신호등 FSM 제어 + UWB 앵커 + RPi UART 브릿지 |
| 통신 (상위) | UART ↔ RPi (`protocol.h`: STX/ETX/DLE/CRC-8) |
| 통신 (하위) | UWB ↔ node_car (`uwb_signal.h`: Proto-B MQTT-over-UWB) |
| 송신 토픽 | `telemetry/signal_state` [stateByte, remainSec] |
| 송신 토픽 | `telemetry/signal_end` |
| 수신 토픽 | `command/led` (비상 요청, 차량 → 신호등) |
| RPi 수신 | `CMD_CTRL_FWD` → `command/light` (C0/C1/C9, P0/P1) |
| RPi 수신 | `CMD_RANGE_REQUEST` → UWB tracking 시작/종료 |

**신호등 FSM 단계 (phase 0~6)**
```
0: CAR_GREEN  (8s)  → 1: CAR_YELLOW (2s)
→ 2: CAR_RED  (2s)  → 3: ALL_STOP_1 (1s)
→ 4: PED_GREEN(5s+) → 5: PED_RED    (2s)
→ 6: ALL_STOP_2(1s) → (0으로 순환)
```

**signal_state 비트 필드**
```
bit0-1 : car  (0=GREEN, 1=YELLOW, 2=RED)
bit2-3 : ped  (0=WALK,  1=RED)
bit4   : pedExtend
bit5   : emergency
```

---

### 1-2. node_car (차량 노드 ×1)

| 항목 | 내용 |
|------|------|
| 역할 | UWB 태그 + 모터 제어 + WiFi AP HTTP 서버 |
| 통신 (UWB) | TWR 거리 측정 + Proto-B MQTT-over-UWB |
| 통신 (WiFi) | softAP 모드, HTTP (`/up` `/down`) |
| 구독 토픽 | `command/controlled`, `command/led`, `command/motor`, `command/range_probe` |
| 발행 토픽 | `telemetry/range/last`, `telemetry/mode_notify` |
| 제어 모드 | `HTTP_CONTROL` ↔ `MQTT_CONTROL` (명시적 전환 필요) |

**현재 node_car의 한계**  
- `telemetry/signal_state` 미구독 → 신호등 상태를 받아도 **모터에 반영하지 않음**
- WiFi가 `softAP 전용`이라 외부 네트워크(RPi) 에 직접 접근 불가
- UWB로는 이미지 전송 불가 (대역폭 부족)

---

### 1-3. esp32cam_sender (카메라 노드 ×1)

| 항목 | 현재 | **확정 변경** |
|------|------|--------------|
| 역할 | JPEG 캡처 → RPi HTTP POST (500ms 주기) | JPEG 캡처 → UART 유선 전송 |
| 통신 | WiFi STA 모드 | **UART GPIO 직결** |
| 하드웨어 | AI-Thinker ESP32-CAM | 동일 |
| WiFi | 사용함 | **제거 (불필요)** |

---

## 2. 현재 시스템의 문제점 (해결 방향 포함)

| # | 문제 | 해결 방향 |
|---|------|----------|
| A | node_car가 신호등 상태(`telemetry/signal_state`) 미수신 | Phase 2: 구독 추가 + 모터 자동 제어 |
| B | node_car WiFi가 AP 전용이라 RPi와 직접 통신 불가 | 현재 구조 유지 (UWB→UART 경로 활용) |
| C | ESP32-CAM이 WiFi 의존적 → 공유기 없으면 동작 불가 | **Phase 3: UART 유선으로 전환** |
| D | RPi YOLO가 무거워 실시간 처리 불가 (RPi 4 기준 ~5fps) | **Phase 3: ArUco 감지로 교체 (~60fps)** |
| E | node_car에 신호 수신 시 MQTT_CONTROL 자동 전환 로직 없음 | Phase 2 함께 처리 |

---

## 3. 통합 목표

```
[비전] 카메라 영상(ArUco) + UWB 위치 + 신호등 FSM이 하나의 루프로 연결된
       자율 교차로 제어 시스템
```

1. **신호 연동 자동 모터 제어**: 신호등 RED → 차량 자동 정지, GREEN → 출발
2. **카메라 유선화**: ESP32-CAM ↔ RPi UART 직결 → WiFi 의존성 제거
3. **ArUco 기반 신호 제어**: RPi ArUco 감지 → 마커 인식 시 신호등 제어 명령 발령
4. **RPi 통합 처리**: 단일 프로세스에서 UART(CAM) + UART×3(신호등) + 삼변측량 동시 처리

---

## 4. 통합 아키텍처 (확정)

> 위 §0의 다이어그램 참조

**RPi가 담당하는 전체 역할**

| 입력 채널 | 연결 방식 | 처리 내용 |
|----------|----------|----------|
| ESP32-CAM JPEG | UART (GPIO14 RX) | ArUco 마커 감지 → 신호 제어 명령 |
| node_signal ×3 | UART PL011 ×3 | RANGE_REPORT 수신 → 삼변측량 |
| node_signal ×3 | UART PL011 ×3 | CMD_CTRL_FWD 송신 → 신호등 제어 |

---

## 5. 단계별 구현 계획

### Phase 1 ✅ (현재 동작 중 — 변경 없음)
> node_signal ↔ RPi UART 통신, node_car ↔ node_signal UWB TWR 거리 측정

---

### Phase 2: signal_state 수신 → 모터 자동 제어 (node_car 변경)

**목표**: node_car가 `telemetry/signal_state`를 수신해 신호등에 따라 자동 정지/출발

**변경 파일**: `ESP32/node_car/node_car.ino`

**변경 내용 1 — DECODE 매크로 추가** (상단 `#define` 구역)
```cpp
#define DECODE_CAR(b)       ((b) & 0x03)
#define DECODE_EMERGENCY(b) (((b) >> 5) & 0x01)
#define CAR_LIGHT_GREEN   0
#define CAR_LIGHT_YELLOW  1
#define CAR_LIGHT_RED     2
```

**변경 내용 2 — 토픽 구독 추가** (`setup()` 안)
```cpp
subscribe("telemetry/signal_state");
```

**변경 내용 3 — handlePublish() 분기 추가**
```cpp
else if (topic == "telemetry/signal_state") {
    if (len >= 1) {
        uint8_t stateByte = payload[0];
        uint8_t carLight  = DECODE_CAR(stateByte);
        bool    emergency = DECODE_EMERGENCY(stateByte);

        if (emergency || carLight == CAR_LIGHT_RED) {
            targetSpeed  = 0.0f;
            currentSpeed = 0.0f;
            setMotor(0, true);
            controlMode = MQTT_CONTROL;
            Serial.printf("[SIGNAL] RED/EMERG → 정지\n");
        }
        else if (carLight == CAR_LIGHT_YELLOW) {
            if (targetSpeed > 50.0f) setTargetSpeed(50.0f, MQTT_CONTROL);
            Serial.printf("[SIGNAL] YELLOW → 감속\n");
        }
        else if (carLight == CAR_LIGHT_GREEN) {
            Serial.printf("[SIGNAL] GREEN → 출발 대기\n");
        }
    }
}
```

---

### Phase 3: ESP32-CAM → RPi UART 유선 전환 ★ (핵심 변경)

#### 3-1. 하드웨어 배선

```
ESP32-CAM  GPIO1 (TXD0) ───────────────→  RPi GPIO15 (Pin 10, RXD)
ESP32-CAM  GND          ────────────────  RPi GND    (Pin 6 또는 9)
```

> ⚠️ **전압 주의**: ESP32-CAM은 3.3V 출력 → RPi GPIO도 3.3V 입력이므로 레벨 시프터 불필요  
> ⚠️ **AI-Thinker ESP32-CAM의 GPIO1은 부팅 시 U0TXD (기본 Serial 포트)**  
>    → 스케치 업로드 후 Serial.begin()을 호출하지 않아야 GPIO1을 순수 UART TX로 사용 가능  
>    → 또는 `Serial2`(GPIO17 TX) 사용 권장 (부팅 간섭 없음)

**권장 배선 (Serial2 사용 시)**
```
ESP32-CAM  GPIO17 (TX2) ───────────────→  RPi GPIO15 (Pin 10, RXD)
ESP32-CAM  GND          ────────────────  RPi GND    (Pin 6)
```

#### 3-2. RPi UART 활성화

`/boot/firmware/config.txt` 에 추가 (CAM 전용 UART, 기존 신호등 UART와 별도):
```
# ESP32-CAM 수신용 UART (GPIO14=TX, GPIO15=RX)
dtoverlay=uart5
```

또는 기존 활성화된 UART 중 빈 포트 사용 (`/dev/ttyAMA5` 등).  
현재 사용 중인 포트 확인:
```bash
ls /dev/ttyAMA*
```

#### 3-3. esp32cam_sender.ino 변경

**제거할 것**: `#include <WiFi.h>`, `#include <HTTPClient.h>`, WiFi 연결 로직, HTTP POST 전체

**변경 후 전송 방식 — JPEG 프레임을 UART로 청크 전송**

```cpp
// ── 프레임 구분 프로토콜 ──────────────────────
// [ 0xFF 0xD8 ... JPEG 데이터 ... 0xFF 0xD9 ]
// JPEG 자체의 SOI(0xFFD8) / EOI(0xFFD9) 를 구분자로 그대로 사용
// RPi 수신부에서 SOI~EOI 사이를 잘라 이미지 복원

#include "esp_camera.h"

// AI-Thinker ESP32-CAM 핀 (고정)
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

#define UART_TX_PIN    17         // Serial2 TX (GPIO17)
#define UART_BAUD      921600     // 고속 전송 (~11KB/frame, 8KB JPEG → ~70ms)
#define CAPTURE_INTERVAL_MS 200   // 5fps 목표

static unsigned long lastCapture = 0;

void initCamera() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer   = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM; config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM; config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM; config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM; config.pin_d7 = Y9_GPIO_NUM;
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
    config.frame_size   = FRAMESIZE_QVGA;  // 320×240, ArUco 인식에 충분
    config.jpeg_quality = 15;
    config.fb_count     = 1;
    esp_camera_init(&config);
}

void setup() {
    Serial2.begin(UART_BAUD, SERIAL_8N1, -1, UART_TX_PIN); // RX 불필요(-1)
    initCamera();
}

void loop() {
    if (millis() - lastCapture < CAPTURE_INTERVAL_MS) return;
    lastCapture = millis();

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) return;

    // JPEG는 항상 0xFFD8로 시작하고 0xFFD9로 끝남
    // RPi에서 이 패턴으로 프레임 경계 자동 파싱
    Serial2.write(fb->buf, fb->len);
    Serial2.flush();

    esp_camera_fb_return(fb);
}
```

#### 3-4. RPi 수신 + ArUco 감지 코드 (`raspberryPI/aruco_cam_receiver.py`)

**신규 파일**: `raspberryPI/aruco_cam_receiver.py`

```python
#!/usr/bin/env python3
# ============================================================
#  aruco_cam_receiver.py
#  역할:
#    1. UART로 ESP32-CAM JPEG 수신
#    2. ArUco 마커 감지
#    3. 감지 결과에 따라 UART로 node_signal에 명령 발령
#
#  의존성 설치:
#    pip3 install opencv-python opencv-contrib-python pyserial
#
#  실행:
#    python3 aruco_cam_receiver.py
# ============================================================

import serial
import cv2
import numpy as np
import time

# ── 포트 설정 ─────────────────────────────────
CAM_PORT    = "/dev/ttyAMA5"   # ESP32-CAM UART (dtoverlay=uart5)
CAM_BAUD    = 921600

# node_signal UART 포트 (기존 protocol.h 기반 포트)
# node_signal 1,2,3 포트는 기존 src/ 의 uart_comm 코드가 관리
# ArUco 결과만 해당 프로세스에 전달하거나 공유 큐 활용 필요
# (단순 테스트용으로는 직접 UART 전송도 가능)
SIG_PORT_1  = "/dev/ttyAMA2"
SIG_BAUD    = 115200

# ── ArUco 설정 ────────────────────────────────
ARUCO_DICT  = cv2.aruco.DICT_4X4_50   # 마커 종류 (팀 합의 필요)
# 마커 ID 규칙 (예시 — 팀 합의 후 수정)
# ID 1: 보행자 대기 감지 → PED_EXTEND 발령
# ID 2: 비상 차량 감지   → EMERGENCY 발령
# ID 0: 일반 차량        → 무시

aruco_dict   = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
aruco_params = cv2.aruco.DetectorParameters()
detector     = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

cam_serial = serial.Serial(CAM_PORT, CAM_BAUD, timeout=0.1)
sig_serial = serial.Serial(SIG_PORT_1, SIG_BAUD, timeout=0.1)

buf = bytearray()
frame_count = 0

def send_signal_cmd(payload: str):
    """node_signal에 command/light 명령 전송 (간이 버전)"""
    # 실제 운영 시 protocol.h 의 proto_build_frame 포맷 사용 필요
    # 여기서는 개발/테스트용 ASCII 명령
    sig_serial.write((payload + "\n").encode())
    print(f"[UART→signal] {payload}")

def process_frame(jpeg_bytes: bytes):
    global frame_count
    frame_count += 1

    arr  = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img  = cv2.imdecode(arr, cv2.IMREAD_COLOR)
    if img is None:
        return

    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)

    if ids is not None:
        for marker_id in ids.flatten():
            print(f"[ArUco] 마커 감지: ID={marker_id}")
            if marker_id == 1:
                send_signal_cmd("PED_EXTEND")
            elif marker_id == 2:
                send_signal_cmd("EMERGENCY")

print("=== ArUco 카메라 수신기 시작 ===")
print(f"CAM UART : {CAM_PORT} @ {CAM_BAUD}")
print(f"Signal   : {SIG_PORT_1} @ {SIG_BAUD}")

while True:
    chunk = cam_serial.read(4096)
    if chunk:
        buf.extend(chunk)

    # JPEG SOI(0xFFD8) ~ EOI(0xFFD9) 파싱
    while True:
        soi = buf.find(b'\xff\xd8')
        if soi == -1:
            buf.clear()
            break
        eoi = buf.find(b'\xff\xd9', soi + 2)
        if eoi == -1:
            # EOI 아직 안 옴 — 버퍼 앞부분 정리
            buf = buf[soi:]
            break
        jpeg = bytes(buf[soi:eoi + 2])
        buf  = buf[eoi + 2:]
        process_frame(jpeg)
```

---

### Phase 4: RPi 통합 프로세스 구성

**목표**: 삼변측량 + ArUco + 신호등 UART 명령이 하나의 메인 프로세스에서 동작

**실행 구조 (예시)**
```bash
# 터미널 1: 기존 위치 추적 + 신호등 제어 메인 프로세스
./build/rpi_main   # src/ 의 C++ 메인 (UART×3 신호등 통신)

# 터미널 2: ESP32-CAM ArUco 수신 (Python)
python3 aruco_cam_receiver.py
```

> 두 프로세스 간 명령 공유가 필요하면 **Unix 소켓** 또는 **공유 파일** 방식으로 연동

---

## 6. 변경 파일 요약 (확정)

| 파일 | 변경 여부 | 변경 내용 |
|------|----------|----------|
| `ESP32/node_car/node_car.ino` | **수정** | `telemetry/signal_state` 구독 + 모터 자동 제어 (Phase 2) |
| `ESP32/esp32cam_sender/esp32cam_sender.ino` | **전면 수정** | WiFi/HTTP 제거 → UART Serial2 전송 (Phase 3) |
| `raspberryPI/aruco_cam_receiver.py` | **신규 생성** | UART 수신 + ArUco 감지 + 신호등 명령 발령 (Phase 3) |
| `raspberryPI/rpi_image_server.py` | **사용 중단** | UART 방식으로 대체되므로 Flask 서버 불필요 |
| `raspberryPI/yolo_test.py` | **사용 중단** | ArUco로 교체 |
| `ESP32/node_signal/` 전체 | **변경 없음** | 현재 동작 유지 |

---

## 7. 통신 프로토콜 정리 (확정)

```
[ESP32-CAM → RPi]  UART 유선 (921600 baud)
  포맷: 원시 JPEG 스트림 (SOI 0xFFD8 ~ EOI 0xFFD9 로 프레임 구분)
  GPIO: ESP32-CAM GPIO17(TX) → RPi GPIO15(RX)

[RPi → node_signal]  UART PL011 (기존 유지)
  CMD_CTRL_FWD  topic: command/light  payload: P1(보행연장)/C9(비상)/C0/C1
  CMD_RANGE_REQUEST  → UWB tracking 시작/종료

[node_signal → RPi]  UART PL011 (기존 유지)
  CMD_RANGE_REPORT  → 거리 데이터 → 삼변측량

[node_signal → node_car]  UWB Proto-B MQTT (기존 유지)
  토픽: telemetry/signal_state   payload: [stateByte, remainSec]
  토픽: telemetry/signal_end     payload: [0x00]

[node_car → node_signal]  UWB TWR (기존 유지)
  UWB_POLL / POLL_ACK / RANGE / RANGE_REPORT 시퀀스

[스마트폰 → node_car]  WiFi HTTP (기존 유지)
  GET /up   GET /down  (수동 속도 제어)
```

---

## 8. RPi 핀 배치 (최종)

| GPIO | Pin | 용도 |
|------|-----|------|
| GPIO14 (TXD) | 8 | *(미사용 또는 디버그)* |
| GPIO15 (RXD) | 10 | ESP32-CAM UART RX ← CAM GPIO17 TX |
| UART2 TX/RX | - | node_signal 1 (dtoverlay=uart2) |
| UART3 TX/RX | - | node_signal 2 (dtoverlay=uart3) |
| UART4 TX/RX | - | node_signal 3 (dtoverlay=uart4) |
| UART5 TX/RX | - | ESP32-CAM 수신 전용 (dtoverlay=uart5) ← 권장 |
| GND | 6, 9 | 공통 GND |

> `/boot/firmware/config.txt` 에 `dtoverlay=uart5` 추가 후 재부팅 필요

---

## 9. 구현 우선순위

```
[즉시 구현 가능]
  ⬜ Phase 2: node_car signal_state 구독 + 모터 자동 제어
              → node_car.ino 에 약 30줄 추가

[배선 준비 후 구현]
  ⬜ Phase 3-하드웨어: ESP32-CAM GPIO17 → RPi GPIO15 점퍼선 연결
  ⬜ Phase 3-펌웨어:   esp32cam_sender.ino WiFi 제거 → UART 전송으로 교체
  ⬜ Phase 3-RPi:      aruco_cam_receiver.py 신규 작성 및 테스트

[통합 테스트]
  ⬜ Phase 4: 삼변측량 C++ 프로세스 + ArUco Python 프로세스 동시 실행
              ArUco 감지 → node_signal UART 명령 발령 엔드-투-엔드 확인
```

---

## 10. 주의사항 및 제약

1. **ESP32-CAM GPIO1 부팅 간섭**: GPIO1은 기본 Serial(U0TXD) 포트로, 부팅 로그가 섞임  
   → **GPIO17(Serial2 TX) 사용 권장** — 부팅 간섭 없음

2. **UART 보레이트 선택**: 921600baud 기준 8KB JPEG 전송에 약 70~80ms  
   → ArUco 실시간성(5~10fps)에는 충분. 더 빠르게 하려면 460800 이하로도 가능

3. **JPEG 프레임 경계 손실**: UART는 패킷 보장 없음 → 버퍼 오염 시 다음 SOI(0xFFD8)까지 스킵  
   → `aruco_cam_receiver.py`의 `buf.find(b'\xff\xd8')` 로직이 자동 복구 처리

4. **UWB 반이중 충돌**: node_car의 signal_state 처리 중 TWR 응답 지연 가능  
   → `processMessages()`에서 TWR 프레임 우선 처리하는 현재 구조 유지

5. **ArUco 마커 ID 규칙 팀 합의 필요**: 현재 예시(ID 1=보행, ID 2=비상)는 임시 값  
   → 실제 마커 인쇄 전 ID 규칙 확정 필요

6. **RPi UART 포트 충돌**: 신호등 3개가 uart2/3/4 사용 중 → CAM용으로 uart5 추가 활성화
