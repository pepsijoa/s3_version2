#!/usr/bin/env python3
# =============================================================
#  cam_aruco.py  —  ESP32-CAM ArUco 감지
#
#  두 가지 수신 모드:
#
#  [UART 모드] ESP32-CAM GPIO13 ─ RPi GPIO13(Pin 33) 직접 연결:
#    python3 cam_aruco.py
#    python3 cam_aruco.py --port /dev/ttyAMA5 --baud 921600
#
#  [TCP 모드] WiFi 네트워크 경유 (GPIO 배선 불필요):
#    python3 cam_aruco.py --tcp
#    python3 cam_aruco.py --tcp --tcp-port 5005
#
#  TCP 모드 설정:
#    ESP32-CAM에 WIFI_SSID/WIFI_PASS/RPI_HOST 설정 후 esp32cam_wifi.ino 업로드
#
#  의존성 설치:
#    sudo apt install python3-opencv python3-numpy python3-serial
#
#  종료: Ctrl+C
# =============================================================

import argparse
import sys
import signal
import time
import datetime
import os
import socket

import serial
import cv2
import numpy as np

# ── 기본 설정 ─────────────────────────────────────────────────
DEFAULT_PORT    = "/dev/ttyAMA5"   # dtoverlay=uart5 → GPIO12(TX)/GPIO13(RX)
DEFAULT_BAUD    = 921600
DEFAULT_TCP_PORT = 5005             # TCP 모드 수신 포트

# ArUco 사전 (ESP32-CAM 마커와 일치해야 함)
ARUCO_DICT_ID = cv2.aruco.DICT_4X4_50

# 마커 ID 의미
MARKER_INFO = {
    1: "보행자 감지  → PED_EXTEND + CAR_RED",
    2: "응급 차량   → EMERGENCY",
}

# 같은 마커 연속 감지 억제 간격 (초)
COOLDOWN_SEC = 3.0

# 수신 확인용 JPEG 저장 (0 이면 비활성)
SAVE_INTERVAL_SEC = 5.0
SAVE_DIR          = "saved_frames"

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


def open_tcp_server(port: int) -> tuple:
    """TCP 서버를 열고 ESP32-CAM 접속을 기다림"""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        srv.bind(('0.0.0.0', port))
    except OSError as e:
        print(f"[ERROR] TCP 포트 바인딩 실패: {e}")
        sys.exit(1)
    srv.listen(1)
    srv.settimeout(1.0)   # 1초마다 Ctrl+C 체크
    print(f"[TCP] {port} 포트 대기 중... (ESP32-CAM WiFi 접속 대기)")
    conn, addr = None, None
    while _running:
        try:
            conn, addr = srv.accept()
            break
        except socket.timeout:
            continue
    if not _running:
        srv.close()
        print("\n[종료]")
        sys.exit(0)
    conn.settimeout(2.0)  # recv 타임아웃 2초
    print(f"[TCP] 접속: {addr[0]}:{addr[1]}")
    return srv, conn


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
                  cooldown: dict, last_save: list) -> None:
    """JPEG 바이트 → ArUco 감지 → 로그 출력 + 주기적 파일 저장"""
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)
    if img is None:
        print(f"[{now_str()}] frame={frame_no}  JPEG 디코드 실패 ({len(jpeg_bytes)} bytes)")
        return

    # ── 주기적 JPEG 저장 ──────────────────────────────────────
    now_t = time.time()
    if SAVE_INTERVAL_SEC > 0 and now_t - last_save[0] >= SAVE_INTERVAL_SEC:
        last_save[0] = now_t
        os.makedirs(SAVE_DIR, exist_ok=True)
        ts   = datetime.datetime.now().strftime("%H%M%S")
        path = os.path.join(SAVE_DIR, f"frame_{frame_no:05d}_{ts}.jpg")
        with open(path, "wb") as f:
            f.write(jpeg_bytes)
        print(f"[{now_str()}] 📷 저장: {path}  ({len(jpeg_bytes)} bytes)")
        sys.stdout.flush()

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
    ap.add_argument("--tcp", action="store_true",
                    help="UART 대신 TCP 소켓 수신 모드")
    ap.add_argument("--tcp-port", type=int, default=DEFAULT_TCP_PORT,
                    help=f"TCP 수신 포트 (기본: {DEFAULT_TCP_PORT})")
    args = ap.parse_args()

    print("=" * 55)
    print("  ESP32-CAM → RPi  ArUco 감지")
    if args.tcp:
        print(f"  모드  : TCP 소켓  (WiFi)  포트 {args.tcp_port}")
    else:
        print(f"  모드  : UART  {args.port}  @  {args.baud} baud")
        print(f"  배선  : ESP32-CAM GPIO13(TX) → RPi GPIO13(RX)  [Pin 33]")
    print(f"  마커  : DICT_4X4_50")
    for mid, desc in MARKER_INFO.items():
        print(f"    ID={mid}  {desc}")
    if SAVE_INTERVAL_SEC > 0:
        print(f"  저장  : {SAVE_INTERVAL_SEC:.0f}초 간격 → ./{SAVE_DIR}/")
    print("  종료  : Ctrl+C")
    print("=" * 55)

    # 통신 소스 열기
    if args.tcp:
        srv, conn = open_tcp_server(args.tcp_port)
        def read_chunk():
            try:
                return conn.recv(4096)
            except socket.timeout:
                return b''
            except OSError:
                return None
        def close_src():
            conn.close(); srv.close()
        print(f"[OK] TCP 연결 수락\n")
    else:
        ser = open_serial(args.port, args.baud)
        def read_chunk():
            return ser.read(4096)
        def close_src():
            ser.close()
        print(f"[OK] 포트 열림: {args.port}\n")

    detector = build_detector()

    buf        = bytearray()
    frame_no   = 0
    cooldown   = {}          # {marker_id: last_trigger_time}
    last_save  = [0.0]       # 마지막 저장 시각
    total_rx   = 0           # 총 수신 바이트
    last_diag  = time.time() # 마지막 진단 출력 시각

    while _running:
        chunk = read_chunk()

        # ── 진단: 3초마다 수신 상황 출력 ─────────────────────
        now_d = time.time()
        if now_d - last_diag >= 3.0:
            last_diag = now_d
            if total_rx == 0:
                print(f"[{now_str()}] ⏳ 대기 중... 수신 바이트 없음  (배선/펌웨어 확인)")
            else:
                print(f"[{now_str()}] 📡 수신 중... 누적 {total_rx} bytes  frame={frame_no}")
            sys.stdout.flush()

        if not chunk:
            continue

        total_rx += len(chunk)
        buf.extend(chunk)

        for jpeg in parse_frames(buf):
            frame_no += 1
            process_frame(detector, jpeg, frame_no, cooldown, last_save)

    close_src()
    print("\n[종료]")


if __name__ == "__main__":
    main()
