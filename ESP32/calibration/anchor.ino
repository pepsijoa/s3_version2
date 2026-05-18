#include <SPI.h>
#include <DW1000Ng.hpp>
#include <DW1000NgUtils.hpp>
#include <DW1000NgTime.hpp>
#include <DW1000NgConstants.hpp>
#include <DW1000NgRanging.hpp>

const uint8_t PIN_SS = 5;
const uint8_t PIN_RST = 22;

uint16_t Adelay = 16114; 


#define FILTER_SIZE 15
double distanceArray[FILTER_SIZE];
int filterIndex = 0;
bool filterFilled = false;

byte msgBuffer[128];
uint64_t timePollReceived;
uint64_t timeResponseSent;
uint64_t timeFinalReceived;

void setup() {
    Serial.begin(115200);
    Serial.println("--- UWB 캘리브레이션 앵커 ---");
    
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
    processMessages();
}

void receiver() {
    DW1000Ng::forceTRxOff();
    DW1000Ng::startReceive();
}

void transmitResponse() {
    DW1000Ng::forceTRxOff();
    msgBuffer[0] = 0x02;
    
    uint64_t responseTime = timePollReceived + DW1000NgTime::microsecondsToUWBTime(10000);
    byte futureTimeBytes[LENGTH_TIMESTAMP];
    DW1000NgUtils::writeValueToBytes(futureTimeBytes, responseTime, LENGTH_TIMESTAMP);
    DW1000Ng::setDelayedTRX(futureTimeBytes);
    
    timeResponseSent = responseTime + DW1000Ng::getTxAntennaDelay();
    
    DW1000Ng::setTransmitData(msgBuffer, 1);
    DW1000Ng::startTransmit(TransmitMode::DELAYED);
    
    uint32_t txStart = millis();
    while (!DW1000Ng::isTransmitDone()) {
        if (millis() - txStart > 100) break; 
    }
    DW1000Ng::clearTransmitStatus();
    receiver();
}

void transmitReport(double distance) {
    DW1000Ng::forceTRxOff();
    msgBuffer[0] = 0x04;
    memcpy(msgBuffer + 1, &distance, sizeof(double));
    DW1000Ng::setTransmitData(msgBuffer, 1 + sizeof(double));
    DW1000Ng::startTransmit(TransmitMode::IMMEDIATE);
    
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

    if (msgBuffer[0] == 0x01) {
        timePollReceived = rxTimestamp;
        transmitResponse();
    } 
    else if (msgBuffer[0] == 0x03) {
        timeFinalReceived = rxTimestamp;
        
        uint64_t pollTx = DW1000NgUtils::bytesAsValue(msgBuffer + 1, LENGTH_TIMESTAMP);
        uint64_t respRx = DW1000NgUtils::bytesAsValue(msgBuffer + 6, LENGTH_TIMESTAMP);
        uint64_t finalTx = DW1000NgUtils::bytesAsValue(msgBuffer + 11, LENGTH_TIMESTAMP);
        
        double distance = DW1000NgRanging::computeRangeAsymmetric(
            pollTx, timePollReceived, timeResponseSent, respRx, finalTx, timeFinalReceived
        );
        distance = DW1000NgRanging::correctRange(distance);
        Serial.printf("filterIndex : %d  distance : %.2f m\n", filterIndex, distance);
        if (distance > 0.0 && distance < 20.0) { // 쓰레기값 필터링
            distanceArray[filterIndex] = distance;
            filterIndex++;
            
            if (filterIndex >= FILTER_SIZE) {
                filterIndex = 0;
                filterFilled = true;
            }
            // 2. 배열이 다 찼을 때만 평균값 계산 및 출력
            if (filterFilled) {
                double sum = 0;
                for (int i = 0; i < FILTER_SIZE; i++) {
                    sum += distanceArray[i];
                }
                double smoothedDistance = sum / FILTER_SIZE; // 평균값 도출
                
                // RPi로 전송하거나 화면에 출력하는 부분
                transmitReport(smoothedDistance); 
            } else{
                receiver();
            }
        } else {
            receiver();
        }
    }
}