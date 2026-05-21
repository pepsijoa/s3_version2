#!/bin/bash
# setup_cam_uart.sh  —  ESP32-CAM 직결을 위한 RPi UART5 활성화
#
# 실행:
#   sudo bash setup_cam_uart.sh
#
# 재부팅 후 /dev/ttyAMA5 로 ESP32-CAM 데이터 수신

set -e

CONFIG=/boot/firmware/config.txt

echo "=== RPi UART5 활성화 설정 ==="

# dtoverlay=uart5 가 이미 있는지 확인
if grep -q "dtoverlay=uart5" "$CONFIG"; then
    echo "[OK] dtoverlay=uart5 이미 설정됨"
else
    echo "dtoverlay=uart5" >> "$CONFIG"
    echo "[추가] $CONFIG 에 dtoverlay=uart5 추가됨"
fi

# dialout 그룹 권한 확인
if groups "$SUDO_USER" | grep -q dialout; then
    echo "[OK] $SUDO_USER 은 dialout 그룹에 이미 속함"
else
    usermod -aG dialout "$SUDO_USER"
    echo "[추가] $SUDO_USER 를 dialout 그룹에 추가함"
fi

echo ""
echo "=== 재부팅 후 확인 ==="
echo "  ls /dev/ttyAMA*          # ttyAMA5 존재 여부"
echo "  python3 cam_aruco.py     # ArUco 감지 시작"
echo ""
echo "재부팅하시겠습니까? (y/N)"
read -r ans
if [[ "$ans" == "y" || "$ans" == "Y" ]]; then
    reboot
fi
