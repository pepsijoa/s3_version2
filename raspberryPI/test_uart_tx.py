#!/usr/bin/env python3
"""
UART 송신 테스트 - GPIO4(TX) 신호 확인용

별도 USB-UART 어댑터로 GPIO4를 모니터링하면서 실행:
  python3 test_uart_tx.py

USB-UART 어댑터 연결:
  - USB-UART RX → RPi GPIO4 (물리 핀 7)
  - USB-UART GND → RPi GND
  - USB-UART에서 115200 baud로 수신
"""

import serial
import time

PORT = "/dev/ttyAMA2"
BAUD = 115200

print(f"UART 송신 테스트: {PORT} @ {BAUD} baud")
print("=" * 60)

try:
    ser = serial.Serial(
        port=PORT,
        baudrate=BAUD,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=1.0,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False
    )
    print(f"✓ 포트 열림: {PORT}")
    print(f"  - baudrate: {ser.baudrate}")
    print(f"  - bytesize: {ser.bytesize}")
    print(f"  - parity:   {ser.parity}")
    print(f"  - stopbits: {ser.stopbits}")
    print()

    # 1. ASCII 문자열 전송
    print("1. ASCII 전송: 'HELLO\\n'")
    msg = b"HELLO\n"
    n = ser.write(msg)
    ser.flush()
    print(f"   → {n} bytes 전송")
    time.sleep(1)

    # 2. 바이너리 전송 (0x00~0xFF)
    print("2. 바이너리 전송: [0x00, 0x01, ..., 0xFF]")
    data = bytes(range(256))
    n = ser.write(data)
    ser.flush()
    print(f"   → {n} bytes 전송")
    time.sleep(1)

    # 3. 반복 전송 (10회, 1초 간격)
    print("3. 반복 전송: 'TEST %d\\n' × 10회")
    for i in range(10):
        msg = f"TEST {i}\n".encode('ascii')
        n = ser.write(msg)
        ser.flush()
        print(f"   [{i+1}/10] {n} bytes 전송")
        time.sleep(1)

    ser.close()
    print()
    print("=" * 60)
    print("✓ 테스트 완료")
    print()
    print("USB-UART 어댑터에서 데이터가 보이지 않으면:")
    print("  1. GPIO4 배선 확인 (물리 핀 7)")
    print("  2. GND 연결 확인")
    print("  3. USB-UART 수신 baudrate 확인 (115200)")
    print("  4. dtoverlay=uart2 설정 확인 (/boot/firmware/config.txt)")

except Exception as e:
    print(f"✗ 오류: {e}")
    import traceback
    traceback.print_exc()
