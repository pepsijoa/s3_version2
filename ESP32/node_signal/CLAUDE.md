# node_signal — 신호등 노드 설명서

> ESP32 기반 신호등 제어 노드 (DWM1000 UWB + UART 통신)

---

## 1. 개요

**역할:**
- 신호등 FSM (7단계 순환) 제어
- RPi와 UART 바이너리 프로토콜 통신
- DWM1000 UWB를 통한 차량(node_car) 신호 상태 전송
- LED 출력 (차량 3색 + 보행자 2색)

**주요 기능:**
1. 신호등 자동 순환 (CAR_GREEN → YELLOW → RED → PED_GREEN → 순환)
2. RPi 명령 수신 (보행 연장, 비상 모드 등)
3. UWB로 차량에 신호 상태 브로드캐스트 → 차량 자동 속도 제어

---

## 2. 하드웨어 연결

### 2-1. RPi UART 연결

```
┌─────────────────────────────────────┐
│  Raspberry Pi                        │
│                                      │
│  /dev/ttyAMA2 (UART2)                │
│  GPIO0 (TX) ──→ GPIO26 (ESP32 RX)   │
│  GPIO1 (RX) ←── GPIO25 (ESP32 TX)   │
│  115200 baud                         │
└───────────────┬─────────────────────┘
                │ UART 물리 연결
┌───────────────▼─────────────────────┐
│  node_signal (ESP32)                 │
│                                      │
│  UART1 (HardwareSerial):             │
│  - GPIO25 (TX) → RPi GPIO0          │
│  - GPIO26 (RX) ← RPi GPIO1          │
│  - 115200 baud                       │
└──────────────────────────────────────┘
```

**설정 위치:** `uart_comm.h`
```cpp
#define NODE_ID      1       // 노드 번호 (1, 2, 3 중 선택)
#define UART_TX_PIN  25      // RPi RX에 연결
#define UART_RX_PIN  26      // RPi TX에 연결
#define UART_BAUD    115200
```

### 2-2. LED 출력

| GPIO | LED | 설명 |
|------|-----|------|
| 13 | 차량 빨간불 | CAR_RED |
| 14 | 차량 노란불 | CAR_YELLOW |
| 15 | 차량 초록불 | CAR_GREEN |
| 32 | 보행자 빨간불 | PED_RED |
| 33 | 보행자 초록불 | PED_GREEN |

### 2-3. DWM1000 UWB (SPI)

| GPIO | 기능 |
|------|------|
| 5 | SS (Chip Select) |
| 18 | SCK (Clock) |
| 19 | MISO |
| 22 | RST (Reset) |
| 23 | MOSI |
| 4 | IRQ (선택적) |

---

## 3. 소프트웨어 구조

### 3-1. 파일 구조

```
ESP32/node_signal/
├── node_signal.ino        # 메인 (FSM + 명령 처리)
├── uart_comm.h/cpp        # UART 통신 계층
├── protocol.h/cpp         # 바이너리 프로토콜 (STX/ETX/CRC8)
└── uwb_signal.h/cpp       # UWB 신호 상태 전송
```

### 3-2. 프로토콜 계층 (protocol.h/cpp)

**프레임 구조:**
```
[STX] [LEN] [PAYLOAD...] [CRC8] [ETX]
 0x02        가변 길이              0x03

+ DLE 바이트 스터핑:
  STX/ETX/DLE 바이트 발견 시 → [DLE][byte ^ 0x20] 변환
```

**CRC-8:**
- 다항식: 0x07 (CCITT)
- 256바이트 룩업 테이블 방식
- RPi Python 코드와 동일한 테이블 사용 (이기종 호환)

**지원 명령:**

| CMD | 값 | 방향 | 페이로드 | 설명 |
|-----|-----|------|---------|------|
| `CMD_PING` | 0x50 | RPi→ESP32 | `[SEQ_HI][SEQ_LO]` | 연결 확인 |
| `CMD_PONG` | 0x51 | ESP32→RPi | `[SEQ_HI][SEQ_LO][NODE_ID]` | PING 응답 |
| `CMD_CTRL_FWD` | 0x54 | RPi→ESP32 | 아래 참조 | 제어 명령 전달 |
| `CMD_RANGE_REPORT` | 0x52 | ESP32→RPi | `[NODE_ID][DIST_HI][DIST_LO][RSSI_HI][RSSI_LO]` | UWB 거리 보고 |
| `CMD_RANGE_REQUEST` | 0x56 | RPi→ESP32 | `[SEQ_HI][SEQ_LO]` | UWB 측정 요청 |

---

## 4. CMD_CTRL_FWD 명령 상세

### 4-1. 페이로드 구조

```
[CMD_CTRL_FWD] [topic_len] [topic...] [data_len_HI] [data_len_LO] [data...]
    0x54         1 byte      가변        2 bytes                    가변
```

**예시: PED_EXTEND 명령**
```python
# Python (RPi 측)
topic = "command/light"
data  = b"P1"

payload = [0x54, 0x0D, 'c','o','m','m','a','n','d','/','l','i','g','h','t',
           0x00, 0x02, 'P','1']
```

### 4-2. topic = "command/light" 처리

**지원 명령:**

| 명령 | 코드 | 동작 |
|------|------|------|
| 차량 빨간불 강제 | `C0` | phase = 2 (CAR_RED) |
| 차량 초록불 강제 | `C1` | phase = 0 (CAR_GREEN) |
| 비상 모드 | `C9` | EMERGENCY 모드 진입 |
| 보행자 빨간불 강제 | `P0` | phase = 5 (PED_RED) |
| 보행자 초록 연장 | `P1` | PED_EXTEND (+3초) |

**코드 위치:** `node_signal.ino:190-215`
```cpp
void onCtrlFwd(const char* topic, const uint8_t* payload, uint8_t len) {
    if (strcmp(topic, "command/light") == 0 && len >= 2) {
        char code[2] = { payload[0], payload[1] };
        
        if (code[0] == 'C') {  // 차량 신호
            switch (code[1]) {
                case '9': handleCommand("EMERGENCY");    break;
                case '0': phase = 2; applyPhase(); break;  // RED 강제
                case '1': phase = 0; applyPhase(); break;  // GREEN 강제
            }
        }
        else if (code[0] == 'P') {  // 보행자 신호
            switch (code[1]) {
                case '1': handleCommand("PED_EXTEND");   break;
                case '0': phase = 5; applyPhase(); break;
            }
        }
    }
}
```

---

## 5. FSM (신호등 상태 머신)

### 5-1. 7단계 순환

```
phase 0: CAR_GREEN  (8초)   ← 차량 초록, 보행자 빨간
   ↓
phase 1: CAR_YELLOW (2초)   ← 차량 노란, 보행자 빨간
   ↓
phase 2: CAR_RED    (2초)   ← 차량 빨간, 보행자 빨간
   ↓
phase 3: ALL_STOP_1 (1초)   ← 전체 빨간 (전환 대기)
   ↓
phase 4: PED_GREEN  (5초+)  ← 차량 빨간, 보행자 초록
   ↓                         ※ PED_EXTEND 시 +3초 (최대 +9초)
phase 5: PED_RED    (2초)   ← 차량 빨간, 보행자 빨간
   ↓
phase 6: ALL_STOP_2 (1초)   ← 전체 빨간 (전환 대기)
   ↓ (phase 0으로 순환)
```

**타이밍 상수:** `node_signal.ino:48-58`
```cpp
#define T_CAR_GREEN    8000   // ms
#define T_CAR_YELLOW   2000
#define T_CAR_RED      2000
#define T_ALL_STOP_1   1000
#define T_PED_GREEN    5000
#define T_PED_RED      2000
#define T_ALL_STOP_2   1000
```

### 5-2. LED 제어 (applyPhase)

**코드:** `node_signal.ino:112-127`
```cpp
void applyPhase() {
    // 모든 LED OFF
    digitalWrite(CAR_RED_LED,    LOW);
    digitalWrite(CAR_YELLOW_LED, LOW);
    digitalWrite(CAR_GREEN_LED,  LOW);
    digitalWrite(PED_RED_LED,    LOW);
    digitalWrite(PED_GREEN_LED,  LOW);
    
    // phase별 LED ON
    switch (phase) {
        case 0: CAR_GREEN=HIGH, PED_RED=HIGH;    break;
        case 1: CAR_YELLOW=HIGH, PED_RED=HIGH;   break;
        case 2: CAR_RED=HIGH, PED_RED=HIGH;      break;
        case 3: CAR_RED=HIGH, PED_RED=HIGH;      break;
        case 4: CAR_RED=HIGH, PED_GREEN=HIGH;    break;
        case 5: CAR_RED=HIGH, PED_RED=HIGH;      break;
        case 6: CAR_RED=HIGH, PED_RED=HIGH;      break;
    }
}
```

---

## 6. UWB 신호 상태 전송

### 6-1. telemetry/signal_state 패킷

**전송 조건:**
- `tracking = true` 상태일 때만 전송
- phase 전환 시 자동 전송
- 1초마다 주기적 전송

**stateByte 구조:**
```
bit 0-1: car  (0=GREEN, 1=YELLOW, 2=RED)
bit 2-3: ped  (0=WALK, 1=RED)
bit 4:   pedExtend (보행 연장 중?)
bit 5:   emergency (비상 모드?)
bit 6-7: (예약)
```

**코드:** `node_signal.ino:102-109`
```cpp
void sendSignalState() {
    uint8_t sb = ENCODE_SIGNAL_STATE(
        getCarLight(),           // 차량 신호 (GREEN/YELLOW/RED)
        getPedLight(),           // 보행자 신호 (WALK/RED)
        extraWalk > 0,           // 보행 연장 중?
        mode == EMERGENCY_GREEN  // 비상 모드?
    );
    uwb_signal_send_state(sb, getRemainSec());
}
```

### 6-2. node_car 수신 처리

차량(node_car)에서 `telemetry/signal_state` 수신 → 모터 제어:
```cpp
// node_car.ino (기존 구현)
if (carLight == CAR_LIGHT_RED || emergency) {
    targetSpeed = 0.0f;   // 즉시 정지
    currentSpeed = 0.0f;
    setMotor(0, true);
}
else if (carLight == CAR_LIGHT_YELLOW) {
    if (targetSpeed > 50.0f) setTargetSpeed(50.0f, MQTT_CONTROL);  // 감속
}
else if (carLight == CAR_LIGHT_GREEN) {
    // 출발 가능 상태
}
```

---

## 7. RPi 연동 (raspi.py)

### 7-1. 바이너리 프로토콜 전송 예시

```python
# CRC-8 룩업 테이블 (protocol.cpp와 동일)
CRC8_TABLE = bytes([...])  # 256바이트 테이블

def proto_crc8(data: bytes) -> int:
    crc = 0x00
    for b in data:
        crc = CRC8_TABLE[crc ^ b]
    return crc

def proto_build_frame(payload: bytes) -> bytes:
    """[STX][LEN][PAYLOAD...][CRC8][ETX] + DLE 스터핑"""
    plen = len(payload)
    raw_buf = bytearray([plen])
    raw_buf.extend(payload)
    crc = proto_crc8(raw_buf)
    raw_buf.append(crc)
    
    # DLE 바이트 스터핑
    frame = bytearray([0x02])  # STX
    for b in raw_buf:
        if b in (0x02, 0x03, 0x10):  # STX/ETX/DLE
            frame.append(0x10)       # DLE
            frame.append(b ^ 0x20)   # byte ^ DLE_XOR
        else:
            frame.append(b)
    frame.append(0x03)  # ETX
    return bytes(frame)

def build_ctrl_fwd_payload(topic: str, data: bytes) -> bytes:
    """CMD_CTRL_FWD 페이로드 생성"""
    topic_bytes = topic.encode('ascii')
    topic_len = len(topic_bytes)
    data_len = len(data)
    
    payload = bytearray([0x54, topic_len])  # CMD_CTRL_FWD
    payload.extend(topic_bytes)
    payload.append((data_len >> 8) & 0xFF)  # data_len_HI
    payload.append(data_len & 0xFF)         # data_len_LO
    payload.extend(data)
    return bytes(payload)

# 사용 예: 보행 초록 연장 명령
payload = build_ctrl_fwd_payload("command/light", b"P1")
frame = proto_build_frame(payload)
sig_serial.write(frame)
```

### 7-2. 명령 전송 예시

```python
# 얼굴 감지 시
send_signal_cmd(sig_serial, "P1")  # 보행 초록 +3초
send_signal_cmd(sig_serial, "C0")  # 차량 빨간불 강제
```

→ node_signal 수신:
```
[UART] CTRL_FWD topic=command/light len=2
[LIGHT] cmd=P1
[PED] +3s extra=3s
[LIGHT] cmd=C0
[PHASE] CAR_RED
[LED] 차량 LED 빨간색
[UWB] telemetry/signal_state 전송 (CAR_RED)
```

→ node_car (차량) 수신:
```
[SIGNAL] RED → 정지
[MOTOR] 속도 0
```

---

## 8. 디버그 명령

### 8-1. USB 시리얼 명령 (ASCII)

Arduino IDE 시리얼 모니터로 입력 가능:

```
RANGE_TRIGGER  → UWB tracking 시작 (차량에 신호 전송 시작)
RANGE_STOP     → UWB tracking 종료
PED_EXTEND     → 보행 초록 +3초 (phase 4에서만 유효)
EMERGENCY      → 비상 모드 진입
STATUS         → 현재 상태 출력
```

**출력 예:**
```
phase=4 mode=NORMAL extraWalk=3s tracking=YES rem=8s
```

---

## 9. 주의 사항

### 9-1. NODE_ID 설정

**업로드 전 반드시 수정:**
```cpp
// uart_comm.h
#define NODE_ID  1   // 신호등 1: 1 / 2: 2 / 3: 3
```

신호등이 여러 개일 경우 각각 다른 NODE_ID 설정 필수.

### 9-2. UART 배선 주의

- GPIO25 (TX) → RPi GPIO0 (RX)
- GPIO26 (RX) ← RPi GPIO1 (TX)
- **GND 공통 연결 필수**

배선 반대 연결 시 통신 불가.

### 9-3. DWM1000 SPI 핀 충돌 주의

- UART2 (GPIO16/17) ← 현재 미사용 (카메라 브리지)
- UART1 (GPIO25/26) ← RPi 통신
- SPI (GPIO5/18/19/22/23) ← DWM1000

**절대 충돌하지 않도록 할 것!**

### 9-4. CRC-8 호환

RPi Python 코드의 CRC-8 테이블은 **반드시 protocol.cpp와 동일**해야 함.
테이블이 다르면 모든 패킷 CRC 검증 실패.

---

## 10. 트러블슈팅

### 문제 1: RPi 명령 무시됨

**증상:** raspi.py에서 명령 전송했지만 node_signal 반응 없음

**원인:**
- ASCII 명령 전송 (node_signal은 바이너리만 수신)
- 잘못된 프레임 구조
- CRC-8 불일치

**해결:**
1. raspi.py에서 바이너리 프로토콜 사용 확인
2. 시리얼 모니터로 `STATUS` 명령 입력 → 응답 확인
3. CRC-8 테이블 일치 확인

### 문제 2: LED 점등 안 됨

**원인:**
- GPIO 핀 번호 오류
- LED 극성 반대 연결
- 공통 GND 미연결

**해결:**
1. 시리얼 모니터로 phase 전환 로그 확인
2. LED 테스트: `C0` / `C1` 명령으로 강제 전환

### 문제 3: UWB 신호 미전송

**증상:** node_car가 신호 상태 수신 못함

**원인:**
- `tracking = false` 상태 (기본값)
- DWM1000 초기화 실패

**해결:**
1. 시리얼 모니터: `RANGE_TRIGGER` 입력
2. 또는 RPi에서 `CMD_RANGE_REQUEST` 전송
3. DWM1000 배선 확인

---

## 11. 참고 파일

| 파일 | 설명 |
|------|------|
| `node_signal.ino` | 메인 (FSM + 명령 처리) |
| `uart_comm.h/cpp` | UART 통신 계층 |
| `protocol.h/cpp` | 바이너리 프로토콜 (STX/ETX/CRC8/DLE) |
| `uwb_signal.h/cpp` | UWB 신호 상태 전송 |
| `../../raspberryPI/raspi.py` | RPi 바이너리 프로토콜 예제 |
| `../../CLAUDE.md` | 전체 프로젝트 규칙 |

---

## 12. 마무리

**node_signal의 핵심 역할:**
1. **신호등 자동 제어** (7단계 FSM)
2. **RPi 명령 수신** (보행 연장, 비상 모드)
3. **차량 자동 제어** (UWB로 신호 상태 전송 → node_car 모터 제어)

**데이터 흐름:**
```
RPi (Face Detection) 
  ↓ UART (바이너리 프로토콜)
node_signal (FSM + LED)
  ↓ UWB (telemetry/signal_state)
node_car (모터 제어)
```

**최종 목표:**
- 얼굴 감지 → 차량 자동 정지
- 신호등 FSM 자동 순환
- 응급 차량 대응 (UWB 버튼, 추후 구현)
