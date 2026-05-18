#include <SPI.h>
#include <DW1000Ng.hpp>
#include <DW1000NgUtils.hpp>
#include <DW1000NgTime.hpp>
#include <DW1000NgConstants.hpp>

const uint8_t PIN_SS = 5;
const uint8_t PIN_RST = 22;

uint16_t Adelay = 16114; 
byte msgBuffer[128];

uint64_t timePollSent;
uint64_t timeResponseReceived;
uint64_t timeFinalSent;

unsigned long lastActivity;

void setup() {
    Serial.begin(115200);
    Serial.println("--- UWB 캘리브레이션 태그 ---");
    
    DW1000Ng::initializeNoInterrupt(PIN_SS, PIN_RST);
    DW1000Ng::setAntennaDelay(Adelay);
    
    device_configuration_t CONFIG = {
        false, true, true, true, false,
        SFDMode::STANDARD_SFD, 
        Channel::CHANNEL_5, 
        DataRate::RATE_6800KBPS,     
        PulseFrequency::FREQ_64MHZ,  // 16MHz -> 64MHz 로 변경하여 거리 해상도 극대화
        PreambleLength::LEN_128,     // 6.8Mbps에 최적화된 짧은 프리앰블
        PreambleCode::CODE_9         // 채널5 & 64MHz 전용 규격 코드(9)
    };
    DW1000Ng::applyConfiguration(CONFIG);

    char msg[128];
   DW1000Ng::getPrintableDeviceIdentifier(msg);
    Serial.print("Device ID: "); Serial.println(msg);
    DW1000Ng::getPrintableExtendedUniqueIdentifier(msg);
    Serial.print("Unique ID: "); Serial.println(msg);
    DW1000Ng::getPrintableNetworkIdAndShortAddress(msg);
    Serial.print("Network ID & Device Address: "); Serial.println(msg);
    DW1000Ng::getPrintableDeviceMode(msg);
    Serial.print("Device mode: "); Serial.println(msg);

    receiver();
}

void loop() {
    if (millis() - lastActivity > 80) {
        transmitPoll();
        lastActivity = millis();
    }
    processMessages();
}

void receiver() {
    DW1000Ng::forceTRxOff();
    DW1000Ng::startReceive();
}

void transmitPoll() {
    DW1000Ng::forceTRxOff();
    msgBuffer[0] = 0x01;
    DW1000Ng::setTransmitData(msgBuffer, 1);
    DW1000Ng::startTransmit(TransmitMode::IMMEDIATE);
    
    uint32_t txStart = millis();
    while (!DW1000Ng::isTransmitDone()) {
        if (millis() - txStart > 100) break; 
    }
    DW1000Ng::clearTransmitStatus();
    timePollSent = DW1000Ng::getTransmitTimestamp();
    receiver();
}

void transmitFinal() {
    DW1000Ng::forceTRxOff();
    msgBuffer[0] = 0x03;
    
    uint64_t finalSendTime = DW1000Ng::getSystemTimestamp() + DW1000NgTime::microsecondsToUWBTime(10000);
    byte futureTimeBytes[LENGTH_TIMESTAMP];
    DW1000NgUtils::writeValueToBytes(futureTimeBytes, finalSendTime, LENGTH_TIMESTAMP);
    DW1000Ng::setDelayedTRX(futureTimeBytes);
    
    timeFinalSent = finalSendTime + DW1000Ng::getTxAntennaDelay();
    
    DW1000NgUtils::writeValueToBytes(msgBuffer + 1, timePollSent, LENGTH_TIMESTAMP);
    DW1000NgUtils::writeValueToBytes(msgBuffer + 6, timeResponseReceived, LENGTH_TIMESTAMP);
    DW1000NgUtils::writeValueToBytes(msgBuffer + 11, timeFinalSent, LENGTH_TIMESTAMP);
    
    DW1000Ng::setTransmitData(msgBuffer, 16);
    DW1000Ng::startTransmit(TransmitMode::DELAYED);
    
    uint32_t txStart = millis();
    while (!DW1000Ng::isTransmitDone()) {
        if (millis() - txStart > 100) break; 
    }
    DW1000Ng::clearTransmitStatus();
    receiver();
}

void processMessages() {
    if (!DW1000Ng::isReceiveDone()) return;
    uint64_t rxTimestamp = DW1000Ng::getReceiveTimestamp();
    
    int len = DW1000Ng::getReceivedDataLength();
    if (len > 128) len = 128; 
    DW1000Ng::getReceivedData(msgBuffer, len);
    DW1000Ng::clearReceiveStatus();

    if (msgBuffer[0] == 0x02) { 
        timeResponseReceived = rxTimestamp;
        transmitFinal();
    } 
    else if (msgBuffer[0] == 0x04) { 
        double distance = 0.0;
        memcpy(&distance, msgBuffer + 1, sizeof(double));
        Serial.print("현재 튜닝값("); Serial.print(Adelay);
        Serial.print(") -> 측정 거리: "); Serial.print(distance); Serial.println(" m");
        receiver();
    }
}