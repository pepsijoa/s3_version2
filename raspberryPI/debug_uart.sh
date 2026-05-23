#!/bin/bash
# UART2 커널 디버깅 스크립트

echo "=========================================="
echo "  UART2 (GPIO4/5) 커널 디버깅"
echo "=========================================="
echo

echo "1. UART 디바이스 목록:"
ls -l /dev/ttyAMA* 2>/dev/null || echo "  No ttyAMA devices"
echo

echo "2. UART2 커널 로그:"
dmesg | grep -i "ttyAMA2\|uart2\|serial@7e201400" | tail -10
echo

echo "3. UART2 디바이스 트리:"
cat /sys/class/tty/ttyAMA2/device/uevent 2>/dev/null || echo "  No uevent"
echo

echo "4. GPIO 핀 설정 (ALT 모드 확인):"
echo "  GPIO4 (TX): $(raspi-gpio get 4 2>/dev/null || echo 'raspi-gpio not installed')"
echo "  GPIO5 (RX): $(raspi-gpio get 5 2>/dev/null || echo 'raspi-gpio not installed')"
echo

echo "5. UART2 프로세스:"
lsof /dev/ttyAMA2 2>/dev/null || echo "  No process using ttyAMA2"
echo

echo "6. UART 통계 (strace 방식):"
echo "  다음 명령으로 raspi.py의 write() 호출 추적 가능:"
echo "  strace -e trace=write python3 raspi.py 2>&1 | grep ttyAMA2"
echo

echo "=========================================="
