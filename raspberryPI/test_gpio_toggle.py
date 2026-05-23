#!/usr/bin/env python3
"""
GPIO4 토글 테스트 - USB-UART 어댑터로 신호 확인

USB-UART 연결:
  - USB-UART RX → RPi GPIO4 (물리 핀 7)
  - USB-UART GND → RPi GND (물리 핀 6)
  - USB-UART 터미널: 115200 baud

실행:
  python3 test_gpio_toggle.py

USB-UART 터미널에서 "UUUUUU" 반복 패턴이 보여야 합니다.
"""

import RPi.GPIO as GPIO
import time

GPIO_PIN = 4  # GPIO4 (물리 핀 7, UART2 TX)

print("GPIO4 토글 테스트")
print("=" * 60)
print(f"GPIO{GPIO_PIN}를 10Hz로 HIGH/LOW 토글합니다.")
print()
print("USB-UART 어댑터 (115200 baud)에서 확인:")
print("  - 노이즈 또는 'UUUUUU' 패턴이 보여야 합니다")
print("  - 아무것도 안 보이면 배선 또는 GND 문제입니다")
print()
print("Ctrl+C로 중단")
print("=" * 60)

GPIO.setmode(GPIO.BCM)
GPIO.setup(GPIO_PIN, GPIO.OUT)

try:
    count = 0
    while True:
        GPIO.output(GPIO_PIN, GPIO.HIGH)
        time.sleep(0.05)  # 50ms HIGH
        GPIO.output(GPIO_PIN, GPIO.LOW)
        time.sleep(0.05)  # 50ms LOW
        count += 1
        if count % 10 == 0:
            print(f"토글 {count}회 완료...")
except KeyboardInterrupt:
    print("\n중단")
finally:
    GPIO.cleanup()
    print("GPIO cleanup 완료")
