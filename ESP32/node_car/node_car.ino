// node_car.ino — 차량 노드 (DWM1000 UWB + TB6612FNG 모터 + WiFi AP)
//
// 역할: UWB Responder + WiFi AP + TB6612FNG 모터 제어
//   - Proto-B (MQTT-over-UWB): command/controlled, command/motor, command/led
//   - FSM 제어 모드: HTTP_CONTROL(기본) / MQTT_CONTROL(UWB 수신 시)
//   - HTTP 엔드포인트: /, /up, /down, /emergency/on, /emergency/off
//
// ── 핀 배치 (CLAUDE.md §4.3) ────────────────────────────────
//   DWM1000 : SCK=18, MISO=19, MOSI=23, SS=5, RST=22
//   TB6612  : PWMA=15, AIN1=27, AIN2=13, STBY=14

#include <WiFi.h>
#include <WebServer.h>
#include "soc/mcpwm_reg.h"
#include "soc/mcpwm_struct.h"
#include "soc/gpio_struct.h"
#include "driver/gpio.h"
#include "driver/mcpwm.h"
#include <DW1000Ng.hpp>
#include <SPI.h>
#include <string.h>

// ── Wi-Fi 설정 ────────────────────────────────────────────────
#define WIFI_SSID     "ESP32"
#define WIFI_PASSWORD "12345678"

// ── DWM1000 핀 ───────────────────────────────────────────────
const uint8_t PIN_SCK  = 18;
const uint8_t PIN_MISO = 19;
const uint8_t PIN_MOSI = 23;
const uint8_t PIN_SS   = 5;
const uint8_t PIN_RST  = 22;
const uint8_t PIN_IRQ  = 4;

// ── 모터 핀 ──────────────────────────────────────────────────
#define PIN_PWMA  15
#define PIN_AIN1  27
#define PIN_AIN2  13
#define PIN_STBY  14

#define PWM_FREQ  20000
#define PWM_UNIT  MCPWM_UNIT_0
#define PWM_TIMER MCPWM_TIMER_0

// ── Proto-B (MQTT-over-UWB) 상수 ─────────────────────────────
enum MessageType : uint8_t { PUBLISH = 0x01, SUBSCRIBE = 0x02, ACK = 0x03, PING = 0x04, PONG = 0x05 };
enum QoS         : uint8_t { AT_MOST_ONCE = 0, AT_LEAST_ONCE = 1, EXACTLY_ONCE = 2 };

const uint8_t START_BYTE = 0x7E;
const uint8_t END_BYTE   = 0x7F;

// ── 신뢰성 향상: 중복 수신 필터 ───────────────────────────────
#define RX_REQUIRED_COUNT 2  // 2회 이상 수신 시 처리

// ── FSM 제어 모드 (CLAUDE.md §10) ────────────────────────────
enum ControlMode : uint8_t { HTTP_CONTROL = 0, MQTT_CONTROL = 1 };

// ── 전역 상수 ─────────────────────────────────────────────────
const uint8_t CAR_ID = 6;

// 캘리브레이션 최적 설정 (64MHz, CODE_9)
device_configuration_t DEFAULT_CONFIG = {
    false, true, true, true, false,
    SFDMode::STANDARD_SFD,
    Channel::CHANNEL_5,
    DataRate::RATE_850KBPS,
    PulseFrequency::FREQ_64MHZ,  // 16MHz → 64MHz (거리 해상도 4배)
    PreambleLength::LEN_256,
    PreambleCode::CODE_9         // CODE_3 → CODE_9 (64MHz 전용)
};

// ── 전역 변수 ─────────────────────────────────────────────────
WebServer server(80);
float currentSpeed = 0.0f;
float targetSpeed  = 0.0f;
const float acceleration = 2.5f;
bool  currentDirection   = true;
ControlMode controlMode  = HTTP_CONTROL;

uint16_t nextMessageId = 1;
uint8_t  recvBuffer[1024];
uint8_t  txBuffer[256];

String subscribedTopics[10];
int    subscribedCount = 0;

unsigned long lastMotorUpdate = 0;

// ── 중복 수신 필터 (RX_REQUIRED_COUNT) ────────────────────────
struct MessageFilter {
    uint16_t lastMsgId;
    uint8_t  count;
    unsigned long lastTime;
};
MessageFilter filterControlled = {0, 0, 0};
MessageFilter filterMotor      = {0, 0, 0};
MessageFilter filterLed        = {0, 0, 0};

// ── 함수 원형 선언 ────────────────────────────────────────────
uint16_t calculateCRC16(uint8_t* data, int len);
bool     parseMessage(uint8_t* data, int len);
void     handlePublish(uint16_t msgId, uint8_t qos, String topic, uint8_t* payload, int len);
void     sendAck(uint16_t msgId);
void     setTargetSpeed(float speed, ControlMode requiredMode);
bool     isDwmConnected();
void     handleEmergencyOn();
void     handleEmergencyOff();

bool isDwmConnected() {
    char idBuf[128] = {0};
    DW1000Ng::getPrintableDeviceIdentifier(idBuf);

    // DW1000 정상 연결 시 식별자에 "DECA" 시그니처가 포함된다.
    return strstr(idBuf, "DECA") != nullptr;
}

// ============================================================
// 모터 제어 (CLAUDE.md §11)
// ============================================================
void initMotor() {
    gpio_config_t io_conf = {};
    io_conf.intr_type    = GPIO_INTR_DISABLE;
    io_conf.mode         = GPIO_MODE_OUTPUT;
    io_conf.pin_bit_mask = (1ULL << PIN_AIN1) | (1ULL << PIN_AIN2) | (1ULL << PIN_STBY);
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.pull_up_en   = GPIO_PULLUP_DISABLE;
    gpio_config(&io_conf);

    gpio_set_level((gpio_num_t)PIN_STBY, 1);

    mcpwm_gpio_init(PWM_UNIT, MCPWM0A, PIN_PWMA);

    mcpwm_config_t pwm_config;
    pwm_config.frequency    = PWM_FREQ * 2;
    pwm_config.cmpr_a       = 0;
    pwm_config.cmpr_b       = 0;
    pwm_config.counter_mode = MCPWM_UP_DOWN_COUNTER;
    pwm_config.duty_mode    = MCPWM_DUTY_MODE_0;
    mcpwm_init(PWM_UNIT, PWM_TIMER, &pwm_config);
}

// CLAUDE.md §10: targetSpeed 는 반드시 이 함수를 경유
void setTargetSpeed(float speed, ControlMode requiredMode) {
    if (controlMode == requiredMode) {
        targetSpeed = speed;
        Serial.printf("[Speed] Set to %.1f (Mode: %s)\n", speed,
                      requiredMode == HTTP_CONTROL ? "HTTP" : "MQTT");
    } else {
        Serial.printf("[Speed] IGNORED — Current: %s, Req: %s\n",
                      controlMode == HTTP_CONTROL ? "HTTP" : "MQTT",
                      requiredMode == HTTP_CONTROL ? "HTTP" : "MQTT");
    }
}

void setMotor(float speed, bool direction) {
    gpio_set_level((gpio_num_t)PIN_AIN1, direction ? 1 : 0);
    gpio_set_level((gpio_num_t)PIN_AIN2, direction ? 0 : 1);
    mcpwm_set_duty(PWM_UNIT, PWM_TIMER, MCPWM_OPR_A, speed);
    mcpwm_set_duty_type(PWM_UNIT, PWM_TIMER, MCPWM_OPR_A, MCPWM_DUTY_MODE_0);
}

void updateMotorSpeed(bool direction) {
    if (millis() - lastMotorUpdate < 20) return;
    lastMotorUpdate = millis();

    if (abs(currentSpeed - targetSpeed) > 0.1f) {
        if (currentSpeed < targetSpeed) {
            currentSpeed += acceleration;
            if (currentSpeed > targetSpeed) currentSpeed = targetSpeed;
        } else {
            currentSpeed -= acceleration;
            if (currentSpeed < targetSpeed) currentSpeed = targetSpeed;
        }
        setMotor(abs(currentSpeed), direction);
    }
}

// ============================================================
// WebServer (CLAUDE.md §12)
// ============================================================
void handleRoot() {
    String html = "<!DOCTYPE html><html><head>";
    html += "<meta name='viewport' content='width=device-width, initial-scale=1.0'>";
    html += "<style>body{font-family:sans-serif;text-align:center;margin-top:50px;background:#222;color:white;}";
    html += ".btn{padding:20px 40px;font-size:24px;margin:10px;border:none;border-radius:10px;color:white;cursor:pointer;width:80%;max-width:300px;}";
    html += ".btn-up{background:#4CAF50;}.btn-down{background:#f44336;}.btn-emerg{background:#FF6600;}.btn-cancel{background:#607D8B;}</style></head><body>";
    html += "<h1>ESP32 Motor Control</h1>";
    html += "<p>Current Speed: <span id='s'>" + String((int)currentSpeed) + "</span>%</p>";
    html += "<button class='btn btn-up' onclick=\"fetch('/up').then(r=>r.text()).then(d=>document.getElementById('s').innerText=d)\">Speed UP (+10)</button><br>";
    html += "<button class='btn btn-down' onclick=\"fetch('/down').then(r=>r.text()).then(d=>document.getElementById('s').innerText=d)\">Speed DOWN (-10)</button>";
    html += "<hr style='border-color:#444;margin:24px 0'>";
    html += "<h2 style='color:#FF6600'>Emergency Control</h2>";
    html += "<p id='emsg' style='font-size:14px;color:#aaa;min-height:20px'></p>";
    html += "<button class='btn btn-emerg' onclick=\"fetch('/emergency/on').then(r=>r.text()).then(d=>document.getElementById('emsg').innerText=d)\">EMERGENCY ON</button><br>";
    html += "<button class='btn btn-cancel' onclick=\"fetch('/emergency/off').then(r=>r.text()).then(d=>document.getElementById('emsg').innerText=d)\">EMERGENCY OFF</button>";
    html += "</body></html>";
    server.send(200, "text/html", html);
}

void handleSpeedUp() {
    // CLAUDE.md §12: controlMode 검사 필수
    if (controlMode != HTTP_CONTROL) {
        server.send(403, "text/plain", "MQTT Control Mode Active");
        Serial.println("[HTTP] Speed UP BLOCKED — MQTT mode active");
        return;
    }
    float newTarget = targetSpeed + 10.0f;
    if (newTarget > 100.0f) newTarget = 100.0f;
    setTargetSpeed(newTarget, HTTP_CONTROL);
    server.send(200, "text/plain", String((int)targetSpeed));
}

void handleSpeedDown() {
    if (controlMode != HTTP_CONTROL) {
        server.send(403, "text/plain", "MQTT Control Mode Active");
        Serial.println("[HTTP] Speed DOWN BLOCKED — MQTT mode active");
        return;
    }
    float newTarget = targetSpeed - 10.0f;
    if (newTarget < 0.0f) newTarget = 0.0f;
    setTargetSpeed(newTarget, HTTP_CONTROL);
    server.send(200, "text/plain", String((int)targetSpeed));
}

// ── 비상 제어 핸들러 (HTTP_CONTROL 모드 전용) ─────────────────
void handleEmergencyOn() {
    if (controlMode != HTTP_CONTROL) {
        server.send(403, "text/plain", "MQTT Control Mode Active");
        Serial.println("[HTTP] Emergency ON BLOCKED — MQTT mode active");
        return;
    }
    uint8_t payload[1] = { 1 };
    publish("command/emergency", payload, 1);
    server.send(200, "text/plain", "Emergency ON sent");
    Serial.println("[HTTP] Emergency ON → UWB broadcast");
}

void handleEmergencyOff() {
    if (controlMode != HTTP_CONTROL) {
        server.send(403, "text/plain", "MQTT Control Mode Active");
        Serial.println("[HTTP] Emergency OFF BLOCKED — MQTT mode active");
        return;
    }
    uint8_t payload[1] = { 0 };
    publish("command/emergency", payload, 1);
    server.send(200, "text/plain", "Emergency OFF sent");
    Serial.println("[HTTP] Emergency OFF → UWB broadcast");
}

// ============================================================
// MQTT-over-UWB (Proto-B) 구독/발행
// ============================================================
void subscribe(String topic) {
    if (subscribedCount < 10) subscribedTopics[subscribedCount++] = topic;
}

bool isSubscribed(String topic) {
    for (int i = 0; i < subscribedCount; i++) {
        if (subscribedTopics[i] == topic) return true;
    }
    return false;
}

uint16_t calculateCRC16(uint8_t* data, int len) {
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc = crc << 1;
        }
    }
    return crc;
}

void publish(String topic, uint8_t* payload, int payloadLen) {
    uint16_t msgId = nextMessageId++;
    if (nextMessageId == 0) nextMessageId = 1;

    int bufferSize = 11 + (int)topic.length() + payloadLen;
    if (bufferSize > (int)sizeof(txBuffer)) {
        Serial.println("[Error] Tx Buffer overflow");
        return;
    }

    int pos = 0;
    txBuffer[pos++] = START_BYTE;
    txBuffer[pos++] = PUBLISH;
    txBuffer[pos++] = (msgId >> 8) & 0xFF;
    txBuffer[pos++] =  msgId       & 0xFF;
    txBuffer[pos++] = AT_LEAST_ONCE;
    txBuffer[pos++] = (uint8_t)topic.length();
    for (int i = 0; i < (int)topic.length(); i++) txBuffer[pos++] = (uint8_t)topic[i];
    txBuffer[pos++] = (payloadLen >> 8) & 0xFF;
    txBuffer[pos++] =  payloadLen       & 0xFF;
    for (int i = 0; i < payloadLen; i++) txBuffer[pos++] = payload[i];

    uint16_t crc = calculateCRC16(txBuffer + 1, pos - 1);
    txBuffer[pos++] = (crc >> 8) & 0xFF;
    txBuffer[pos++] =  crc       & 0xFF;
    txBuffer[pos++] = END_BYTE;

    // [fix-2] forceTRxOff: RX 상태에서 TX 전환 안정화
    DW1000Ng::forceTRxOff();
    DW1000Ng::setTransmitData(txBuffer, pos);
    DW1000Ng::startTransmit(TransmitMode::IMMEDIATE);
    const uint32_t deadline = millis() + 100;
    while (!DW1000Ng::isTransmitDone()) {
        if ((int32_t)(millis() - deadline) > 0) {
            Serial.println("[UWB] publish 전송 타임아웃");
            break;
        }
    }
    DW1000Ng::clearTransmitStatus();
    DW1000Ng::startReceive();  // publish TX 완료 후 RX 복귀
}

// ============================================================
// UWB TX 유틸리티
// ============================================================

// ACK 전송 (MQTT QoS AT_LEAST_ONCE 응답)
void sendAck(uint16_t msgId) {
    uint8_t buffer[11];
    int pos = 0;
    buffer[pos++] = START_BYTE;
    buffer[pos++] = ACK;
    buffer[pos++] = (msgId >> 8) & 0xFF;
    buffer[pos++] =  msgId       & 0xFF;
    buffer[pos++] = AT_MOST_ONCE;
    buffer[pos++] = 0;   // topic len
    buffer[pos++] = 0;   // payload len hi
    buffer[pos++] = 0;   // payload len lo
    uint16_t crc = calculateCRC16(buffer + 1, pos - 1);
    buffer[pos++] = (crc >> 8) & 0xFF;
    buffer[pos++] =  crc       & 0xFF;
    buffer[pos++] = END_BYTE;

    DW1000Ng::forceTRxOff();                                 // [fix-2]
    DW1000Ng::setTransmitData(buffer, pos);
    DW1000Ng::startTransmit(TransmitMode::IMMEDIATE);

    const uint32_t deadline = millis() + 100;                // [fix-1]
    while (!DW1000Ng::isTransmitDone()) {
        if ((int32_t)(millis() - deadline) > 0) {
            Serial.println("[UWB] ACK 전송 타임아웃");
            break;
        }
    }
    DW1000Ng::clearTransmitStatus();
    DW1000Ng::startReceive();  // ACK TX 완료 후 RX 복귀
}

// ============================================================
// UWB 수신 처리
// ============================================================
bool parseMessage(uint8_t* data, int len) {

    if (len < 11) return false; // 최소 헤더 길이 검사

    int pos = 1;
    uint8_t  msgType   = data[pos++];
    uint16_t msgId     = ((uint16_t)data[pos] << 8) | data[pos + 1]; pos += 2;
    uint8_t  qos       = data[pos++];
    uint8_t  topicLen  = data[pos++];

    if (pos + topicLen + 2 > len) return false;

    String topic = "";
    for (int i = 0; i < topicLen; i++) topic += (char)data[pos++];

    uint16_t payloadLen = ((uint16_t)data[pos] << 8) | data[pos + 1]; pos += 2;
    
    int expectedLen = pos + payloadLen + 3;

    if (expectedLen > len) {
        Serial.println("[Error] Packet too short for parsed length");
        return false; 
    }

    // 진짜 길이가 끝나는 지점에 END_BYTE가 있는지 확인
    if (data[expectedLen - 1] != END_BYTE) {
        Serial.println("[Error] END_BYTE mismatch");
        return false;
    }

    uint8_t* payload = data + pos;
    pos += payloadLen;

    uint16_t receivedCRC   = ((uint16_t)data[pos] << 8) | data[pos + 1];
    uint16_t calculatedCRC = calculateCRC16(data + 1, pos - 1);
    
    if (receivedCRC != calculatedCRC) {
        Serial.println("[Error] CRC mismatch");
        return false;
    }

    if      (msgType == PUBLISH) handlePublish(msgId, qos, topic, payload, (int)payloadLen);
    else if (msgType == ACK)     Serial.printf("[ACK] msgId=%u\n", msgId);
    return true;
}

void handlePublish(uint16_t msgId, uint8_t qos, String topic, uint8_t* payload, int len) {
    if (!isSubscribed(topic)) return;
    if (qos == AT_LEAST_ONCE) sendAck(msgId);

    // ── command/controlled: FSM 모드 전환 (필터 적용) ──────────
    if (topic == "command/controlled") {
        // 중복 수신 필터
        if (filterControlled.lastMsgId != msgId) {
            filterControlled.lastMsgId = msgId;
            filterControlled.count = 1;
            filterControlled.lastTime = millis();
            Serial.printf("[FILTER] controlled: msgId=%u count=1/%u (waiting)\n",
                          msgId, RX_REQUIRED_COUNT);
            return;
        } else {
            filterControlled.count++;
            if (filterControlled.count < RX_REQUIRED_COUNT) {
                Serial.printf("[FILTER] controlled: msgId=%u count=%u/%u (waiting)\n",
                              msgId, filterControlled.count, RX_REQUIRED_COUNT);
                return;
            }
            // 처리 조건 충족
            Serial.printf("[FILTER] controlled: msgId=%u count=%u/%u (ACCEPTED)\n",
                          msgId, filterControlled.count, RX_REQUIRED_COUNT);
            filterControlled.count = 0; // 리셋
        }

        // 필터 통과 후 처리
        if (len > 0) {
            if (payload[0] == '1' || payload[0] == 1) {
                controlMode = MQTT_CONTROL;
                Serial.println("[FSM] Mode: MQTT_CONTROL (HTTP BLOCKED)");
            } else {
                controlMode = HTTP_CONTROL;
                Serial.println("[FSM] Mode: HTTP_CONTROL (HTTP ENABLED)");
            }
        }
    }

    // ── command/led: LED 제어 (필터 적용) ──────────────────────
    else if (topic == "command/led") {
        // 중복 수신 필터
        if (filterLed.lastMsgId != msgId) {
            filterLed.lastMsgId = msgId;
            filterLed.count = 1;
            filterLed.lastTime = millis();
            Serial.printf("[FILTER] led: msgId=%u count=1/%u (waiting)\n",
                          msgId, RX_REQUIRED_COUNT);
            return;
        } else {
            filterLed.count++;
            if (filterLed.count < RX_REQUIRED_COUNT) {
                Serial.printf("[FILTER] led: msgId=%u count=%u/%u (waiting)\n",
                              msgId, filterLed.count, RX_REQUIRED_COUNT);
                return;
            }
            Serial.printf("[FILTER] led: msgId=%u count=%u/%u (ACCEPTED)\n",
                          msgId, filterLed.count, RX_REQUIRED_COUNT);
            filterLed.count = 0;
        }

        // 필터 통과 후 처리
        if (len > 0) {
            bool on = (payload[0] == '1' || payload[0] == 1);
            digitalWrite(2, on ? HIGH : LOW);
            Serial.printf("[CMD] LED %s\n", on ? "ON" : "OFF");
        }
    }

    // ── command/motor: 모터 속도 제어 (필터 적용) ──────────────
    else if (topic == "command/motor") {
        // 중복 수신 필터
        if (filterMotor.lastMsgId != msgId) {
            filterMotor.lastMsgId = msgId;
            filterMotor.count = 1;
            filterMotor.lastTime = millis();
            Serial.printf("[FILTER] motor: msgId=%u count=1/%u (waiting)\n",
                          msgId, RX_REQUIRED_COUNT);
            return;
        } else {
            filterMotor.count++;
            if (filterMotor.count < RX_REQUIRED_COUNT) {
                Serial.printf("[FILTER] motor: msgId=%u count=%u/%u (waiting)\n",
                              msgId, filterMotor.count, RX_REQUIRED_COUNT);
                return;
            }
            Serial.printf("[FILTER] motor: msgId=%u count=%u/%u (ACCEPTED)\n",
                          msgId, filterMotor.count, RX_REQUIRED_COUNT);
            filterMotor.count = 0;
        }

        // 필터 통과 후 처리
        if (len > 0) {
            char buf[32];
            int copyLen = (len < 31) ? len : 31;
            memcpy(buf, payload, copyLen);
            buf[copyLen] = '\0';
            float speed = atof(buf);
            if (speed < 0.0f)   speed = 0.0f;
            if (speed > 100.0f) speed = 100.0f;
            setTargetSpeed(speed, MQTT_CONTROL);
        }
    }


    // ── 기타 토픽 (필터 없음) ──────────────────────────────────
    else {
        Serial.printf("[Recv] Topic: %s  PayloadLen: %d\n", topic.c_str(), len);
    }
}

void processMessages() {
    if (!DW1000Ng::isReceiveDone()) return;

    int dataLen = DW1000Ng::getReceivedDataLength();
    if (dataLen > (int)sizeof(recvBuffer) || dataLen < 1) {
        DW1000Ng::clearReceiveStatus();
        DW1000Ng::startReceive();
        return;
    }

    byte tempBuffer[dataLen];
    DW1000Ng::getReceivedData(tempBuffer, dataLen);
    DW1000Ng::clearReceiveStatus();

    if (tempBuffer[0] == START_BYTE) {
        if (!parseMessage(tempBuffer, dataLen)) {
            Serial.println("[UWB] Parse failed (CRC or format error)");
        }
    }
    DW1000Ng::startReceive();
}

// ============================================================
// setup / loop
// ============================================================
void setup() {
    Serial.begin(115200);
    Serial.println(F("=== node_car 초기화 ==="));

    // DWM1000 초기화 (CLAUDE.md §8)
    SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI, PIN_SS);
    DW1000Ng::initializeNoInterrupt(PIN_SS, PIN_RST);
    DW1000Ng::applyConfiguration(DEFAULT_CONFIG);
    DW1000Ng::setDeviceAddress(CAR_ID);
    DW1000Ng::setNetworkId(10);
    DW1000Ng::setAntennaDelay(16114);  // 캘리브레이션 실측값 (16436 → 16114)

    Serial.println("[DWM] 연결 점검 시작...");
    if (isDwmConnected()) {
        Serial.println("[DWM] 연결 상태: OK (DW1000 응답 정상)");
    } else {
        Serial.println("[DWM] 연결 상태: ERROR (배선/SPI 전원 점검 필요)");
    }

    char msg[128];
    DW1000Ng::getPrintableDeviceIdentifier(msg);
    Serial.print("Device ID: "); Serial.println(msg);
    DW1000Ng::getPrintableNetworkIdAndShortAddress(msg);
    Serial.print("Network & Addr: "); Serial.println(msg);
    DW1000Ng::getPrintableDeviceMode(msg);
    Serial.print("Device mode: "); Serial.println(msg);

    // 모터 초기화
    initMotor();
    setMotor(0, true);

    // WiFi AP 설정 (CLAUDE.md §12)
    WiFi.softAP(WIFI_SSID, WIFI_PASSWORD);
    Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());

    // WebServer
    server.on("/",     handleRoot);
    server.on("/up",   handleSpeedUp);
    server.on("/down", handleSpeedDown);
    server.on("/emergency/on",  handleEmergencyOn);
    server.on("/emergency/off", handleEmergencyOff);
    server.begin();
    Serial.println("Web server started");

    // 토픽 구독
    subscribe("command/controlled");
    subscribe("command/motor");
    subscribe("command/led");

    // UWB 수신 시작 (CLAUDE.md §8)
    DW1000Ng::startReceive();
    Serial.println("DW1000 Receive mode started");
    Serial.println("=== 초기화 완료 ===");
}

// CLAUDE.md §4.3 loop() 구조
void loop() {
    server.handleClient();       // HTTP 클라이언트 처리
    processMessages();           // UWB 수신 처리
    updateMotorSpeed(currentDirection);  // 모터 가감속
}
