#!/usr/bin/env python3
# =============================================================
#  cam_aruco.py  —  ESP32-CAM → RPi UART 직결 ArUco 감지
#
#  배선 (ESP32-CAM GPIO17 ── RPi GPIO15 직접 연결):
#    ESP32-CAM  GPIO17 (TX2)  ──→  RPi  Pin 10  (GPIO15, RXD5)
#    ESP32-CAM  GND           ───  RPi  Pin 6   (GND)
#
#  RPi /boot/firmware/config.txt 에 추가 후 재부팅:
#    dtoverlay=uart5
#
#  의존성 설치:
#    sudo apt install python3-opencv python3-numpy python3-serial
#    # 또는
#    pip3 install opencv-contrib-python pyserial numpy
#
#  실행:
#    python3 cam_aruco.py
#    python3 cam_aruco.py --port /dev/ttyAMA5 --baud 921600
#
#  종료: Ctrl+C
# =============================================================

import argparse
import sys
import signal
import time
import datetime

import serial
import cv2
import numpy as np

# ── 기본 설정 ─────────────────────────────────────────────────
DEFAULT_PORT = "/dev/ttyAMA5"   # dtoverlay=uart5 → GPIO14/15
DEFAULT_BAUD = 921600

# ArUco 사전 (ESP32-CAM 마커와 일치해야 함)
ARUCO_DICT_ID = cv2.aruco.DICT_4X4_50

# 마커 ID 의미
MARKER_INFO = {
    1: "보행자 감지  → PED_EXTEND + CAR_RED",
    2: "응급 차량   → EMERGENCY",
}

# 같은 마커 연속 감지 억제 간격 (초)
COOLDOWN_SEC = 3.0

# ── Ctrl+C 처리 ───────────────────────────────────────────────
_running = True
def _sig(signum, frame):
    global _running
    _running = False

signal.signal(signal.SIGINT,  _sig)
signal.signal(signal.SIGTERM, _sig)


def now_str() -> str:
    """HH:MM:SS.mmm 형식 현재 시각"""
    t = datetime.datetime.now()
    return t.strftime("%H:%M:%S.") + f"{t.microsecond // 1000:03d}"


def open_serial(port: str, baud: int) -> serial.Serial:
    try:
        ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0.05,       # 50ms 비블로킹 읽기
            xonxoff=False,
            rtscts=False,
        )
        return ser
    except serial.SerialException as e:
        print(f"[ERROR] 포트 열기 실패: {e}")
        print(f"  확인 사항:")
        print(f"  1) /boot/firmware/config.txt 에 dtoverlay=uart5 추가 후 재부팅")
        print(f"  2) sudo usermod -aG dialout $USER  (권한)")
        sys.exit(1)


def build_detector():
    """OpenCV 4.7+ ArucoDetector 생성"""
    dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT_ID)
    params     = cv2.aruco.DetectorParameters()
    return cv2.aruco.ArucoDetector(dictionary, params)


def process_frame(detector, jpeg_bytes: bytes, frame_no: int,
                  cooldown: dict) -> None:
    """JPEG 바이트 → ArUco 감지 → 로그 출력"""
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)
    if img is None:
        print(f"[{now_str()}] frame={frame_no}  JPEG 디코드 실패 ({len(jpeg_bytes)} bytes)")
        return

    corners, ids, _ = detector.detectMarkers(img)

    if ids is None or len(ids) == 0:
        # 10프레임마다 alive 출력
        if frame_no % 10 == 0:
            print(f"[{now_str()}] frame={frame_no}  마커 없음  ({img.shape[1]}×{img.shape[0]})")
            sys.stdout.flush()
        return

    now = time.time()
    for marker_id in ids.flatten():
        mid = int(marker_id)
        last = cooldown.get(mid, 0.0)
        if now - last < COOLDOWN_SEC:
            continue   # 쿨다운 중 — 중복 출력 억제
        cooldown[mid] = now

        desc = MARKER_INFO.get(mid, "알 수 없는 마커")
        print(f"[{now_str()}] ★ ARUCO  ID={mid:<3d}  frame={frame_no}  {img.shape[1]}×{img.shape[0]}")
        print(f"              → {desc}")
        sys.stdout.flush()


def parse_frames(buf: bytearray):
    """
    버퍼에서 완성된 JPEG 프레임 목록을 추출해 반환.
    소비된 바이트는 버퍼에서 제거.
    반환: list[bytes]
    """
    frames = []
    while True:
        # SOI(0xFFD8) 탐색
        soi = buf.find(b'\xff\xd8')
        if soi == -1:
            buf.clear()   # SOI가 없으면 버퍼 전체 버림
            break

        if soi > 0:
            del buf[:soi]  # SOI 이전 쓰레기 데이터 제거

        # EOI(0xFFD9) 탐색 (SOI 다음부터)
        eoi = buf.find(b'\xff\xd9', 2)
        if eoi == -1:
            # EOI 미도착 — 다음 수신 대기
            break

        eoi += 2  # EOI 2바이트 포함
        frames.append(bytes(buf[:eoi]))
        del buf[:eoi]

    return frames


def main():
    ap = argparse.ArgumentParser(description="ESP32-CAM → RPi ArUco 감지")
    ap.add_argument("--port", default=DEFAULT_PORT,
                    help=f"UART 포트 (기본: {DEFAULT_PORT})")
    ap.add_argument("--baud", type=int, default=DEFAULT_BAUD,
                    help=f"보드레이트 (기본: {DEFAULT_BAUD})")
    args = ap.parse_args()

    print("=" * 55)
    print("  ESP32-CAM → RPi  ArUco 감지")
    print(f"  포트  : {args.port}  @  {args.baud} baud")
    print(f"  배선  : ESP32-CAM GPIO17(TX) → RPi GPIO15(RX)")
    print(f"  마커  : DICT_4X4_50")
    for mid, desc in MARKER_INFO.items():
        print(f"    ID={mid}  {desc}")
    print("  종료  : Ctrl+C")
    print("=" * 55)

    ser      = open_serial(args.port, args.baud)
    detector = build_detector()
    print(f"[OK] 포트 열림: {args.port}\n")

    buf       = bytearray()
    frame_no  = 0
    cooldown  = {}          # {marker_id: last_trigger_time}

    while _running:
        chunk = ser.read(4096)
        if not chunk:
            continue

        buf.extend(chunk)

        for jpeg in parse_frames(buf):
            frame_no += 1
            process_frame(detector, jpeg, frame_no, cooldown)

    ser.close()
    print("\n[종료]")


if __name__ == "__main__":
    main()
