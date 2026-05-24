#include "uwb_signal.h"
#include <DW1000Ng.hpp>
#include <DW1000NgUtils.hpp>
#include <SPI.h>
#include <string.h>

// ── 핀 (기존 팀 고정값) ──────────────────────
#define UWB_PIN_SCK   18
#define UWB_PIN_MISO  19
#define UWB_PIN_MOSI  23
#define UWB_PIN_SS     5
#define UWB_PIN_RST   22
#define UWB_NETWORK_ID    10
#define UWB_ANTENNA_DELAY 16114  // 캘리브레이션 실측값 (16436 → 16114)

// ── 신뢰성 향상: 반복 전송 ───────────────────
#define TX_REPEAT_COUNT 3  // 동일 메시지 3회 전송

// ── 캘리브레이션 최적 설정 (64MHz, CODE_9) ───
static device_configuration_t UWB_CONFIG = {
    false, true, true, true, false,
    SFDMode::STANDARD_SFD,
    Channel::CHANNEL_5,
    DataRate::RATE_850KBPS,
    PulseFrequency::FREQ_64MHZ,  // 16MHz → 64MHz (거리 해상도 4배)
    PreambleLength::LEN_256,
    PreambleCode::CODE_9         // CODE_3 → CODE_9 (64MHz 전용)
};

static uint8_t  s_nodeId   = 0;
static uint16_t s_msgId    = 1;
static uint8_t  s_txBuf[128];
static uint8_t  s_rxBuf[256];

// ── CRC-16 CCITT (node_car.ino calculateCRC16와 동일) ────────
static uint16_t crc16(const uint8_t* data, int len) {
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int j = 0; j < 8; j++) {
            if (crc & 0x8000) crc = (crc << 1) ^ 0x1021;
            else              crc <<= 1;
        }
    }
    return crc;
}

// ── Proto-B 프레임 빌드 (node_car.ino publish() 완전 동일) ───
// [ 0x7E | PUBLISH | msgId_HI | msgId_LO | QoS
//   | topicLen | topic... | payloadLen_HI | payloadLen_LO
//   | payload... | CRC16_HI | CRC16_LO | 0x7F ]
static size_t build_publish(uint8_t* buf, size_t bufSize,
                             const char* topic,
                             const uint8_t* payload, int payloadLen) {
    uint8_t topicLen = (uint8_t)strlen(topic);
    // 11 = SOF+type+msgId(2)+QoS+topicLen+payloadLen(2)+CRC(2)+EOF
    size_t needed = 11 + topicLen + payloadLen;
    if (bufSize < needed) return 0;

    uint16_t msgId = s_msgId++;
    if (s_msgId == 0) s_msgId = 1;

    int pos = 0;
    buf[pos++] = UWB_START_BYTE;
    buf[pos++] = UWB_PUBLISH;
    buf[pos++] = (msgId >> 8) & 0xFF;
    buf[pos++] =  msgId       & 0xFF;
    buf[pos++] = UWB_QOS_0;
    buf[pos++] = topicLen;
    memcpy(buf + pos, topic, topicLen); pos += topicLen;
    buf[pos++] = (payloadLen >> 8) & 0xFF;
    buf[pos++] =  payloadLen       & 0xFF;
    if (payloadLen > 0) {
        memcpy(buf + pos, payload, payloadLen); pos += payloadLen;
    }
    // CRC: buf[1] ~ buf[pos-1] (START_BYTE 제외)
    uint16_t crc = crc16(buf + 1, pos - 1);
    buf[pos++] = (crc >> 8) & 0xFF;
    buf[pos++] =  crc       & 0xFF;
    buf[pos++] = UWB_END_BYTE;

    return pos;
}

// ── TX 헬퍼 (README 버그#2: forceTRxOff 필수) ────────────────
// 신뢰성 향상: TX_REPEAT_COUNT 만큼 동일 메시지 반복 전송
static bool uwb_tx(uint8_t* buf, size_t len) {
    // initializeNoInterrupt 모드에서 isTransmitDone()은 ISR 없이 항상 false 반환.
    // 물리적 전송은 정상 수행(차량 수신 확인)되므로 5ms 폴링 후 무조건 clearTransmitStatus.
    for (uint8_t i = 0; i < TX_REPEAT_COUNT; i++) {
        DW1000Ng::forceTRxOff();
        DW1000Ng::setTransmitData(buf, len);
        DW1000Ng::startTransmit(TransmitMode::IMMEDIATE);

        uint32_t t0 = millis();
        while (!DW1000Ng::isTransmitDone() && millis() - t0 < 5) { /* spin */ }
        DW1000Ng::clearTransmitStatus();

        if (i < TX_REPEAT_COUNT - 1) {
            delayMicroseconds(500);  // 0.5ms 간격 (충돌 방지)
        }
    }

    DW1000Ng::startReceive();  // 반복 전송 완료 후 RX 복귀
    return true;               // 물리적 TX는 정상 수행됨
}

// ── 초기화 ───────────────────────────────────
void uwb_signal_init(uint8_t nodeId) {
    s_nodeId = nodeId;
    SPI.begin(UWB_PIN_SCK, UWB_PIN_MISO, UWB_PIN_MOSI);
    DW1000Ng::initializeNoInterrupt(UWB_PIN_SS, UWB_PIN_RST);
    DW1000Ng::applyConfiguration(UWB_CONFIG);
    DW1000Ng::setNetworkId(UWB_NETWORK_ID);
    DW1000Ng::setDeviceAddress(nodeId);
    DW1000Ng::setAntennaDelay(UWB_ANTENNA_DELAY);
    DW1000Ng::startReceive();
    Serial.printf("[UWB] init OK. nodeId=%d\n", nodeId);
}

// ── signal_state 송신 ────────────────────────
bool uwb_signal_send_state(uint8_t stateByte, uint8_t remainSec) {
    uint8_t payload[2] = { stateByte, remainSec };
    size_t frameLen = build_publish(s_txBuf, sizeof(s_txBuf),
                                    TOPIC_SIGNAL_STATE, payload, 2);
    if (frameLen == 0) { Serial.println("[UWB] build failed"); return false; }

    bool ok = uwb_tx(s_txBuf, frameLen);
    // Serial.printf("[UWB] signal_state 0x%02X rem=%ds %s\n",
    //               stateByte, remainSec, ok ? "OK" : "FAIL");
    return ok;
}

// ── signal_end 송신 ──────────────────────────
bool uwb_signal_send_end() {
    uint8_t payload[1] = { 0x00 };
    size_t frameLen = build_publish(s_txBuf, sizeof(s_txBuf),
                                    TOPIC_SIGNAL_END, payload, 1);
    if (frameLen == 0) return false;

    bool ok = uwb_tx(s_txBuf, frameLen);
    Serial.printf("[UWB] signal_end %s\n", ok ? "OK" : "FAIL");
    return ok;
}

// ── 제어 명령 발행 (command/controlled, command/motor 등) ────
bool uwb_signal_publish(const char* topic, const uint8_t* payload, int payloadLen) {
    size_t frameLen = build_publish(s_txBuf, sizeof(s_txBuf),
                                    topic, payload, (size_t)payloadLen);
    if (frameLen == 0) { Serial.println("[UWB] publish: build failed"); return false; }
    return uwb_tx(s_txBuf, frameLen);
}

// ── 수신 폴링 ────────────────────────────────
// README 버그#3: clearReceiveStatus()를 TX 호출 전에
bool uwb_signal_poll_rx(char* topicOut,    uint8_t topicMaxLen,
                        uint8_t* payloadOut, uint8_t* payloadLenOut) {
    if (!DW1000Ng::isReceiveDone()) return false;

    int dataLen = DW1000Ng::getReceivedDataLength();
    if (dataLen <= 0 || dataLen > (int)sizeof(s_rxBuf)) {
        DW1000Ng::clearReceiveStatus();
        DW1000Ng::startReceive();
        return false;
    }

    DW1000Ng::getReceivedData(s_rxBuf, dataLen);
    DW1000Ng::clearReceiveStatus();   // 버그#3: TX 전에 clear
    DW1000Ng::startReceive();

    // node_car.ino parseMessage와 동일한 포맷으로 파싱
    if (dataLen < 11) return false;
    if (s_rxBuf[0] != UWB_START_BYTE) return false;
    if (s_rxBuf[dataLen - 1] != UWB_END_BYTE) return false;

    // msgType(1), msgId(2), QoS(1), topicLen(1)
    uint8_t topicLen = s_rxBuf[5];
    if (dataLen < 11 + topicLen) return false;

    uint16_t payloadLen = ((uint16_t)s_rxBuf[6 + topicLen] << 8)
                        |  (uint16_t)s_rxBuf[7 + topicLen];
    int expectedLen = 8 + topicLen + payloadLen + 3;  // +CRC(2)+EOF(1)
    if (expectedLen != dataLen) return false;

    // CRC 검증
    uint16_t crcRecv = ((uint16_t)s_rxBuf[dataLen - 3] << 8)
                     |  (uint16_t)s_rxBuf[dataLen - 2];
    uint16_t crcCalc = crc16(s_rxBuf + 1, dataLen - 4);
    if (crcRecv != crcCalc) {
        Serial.println("[UWB] CRC mismatch");
        return false;
    }

    // topic 복사
    uint8_t copyLen = (topicLen < topicMaxLen - 1) ? topicLen : topicMaxLen - 1;
    memcpy(topicOut, s_rxBuf + 6, copyLen);
    topicOut[copyLen] = '\0';

    // payload 복사
    *payloadLenOut = (uint8_t)payloadLen;
    if (payloadLen > 0) memcpy(payloadOut, s_rxBuf + 8 + topicLen, payloadLen);

    return true;
}
