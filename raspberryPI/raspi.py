#!/usr/bin/env python3
# =============================================================
#  raspi.py  —  ESP32-CAM Face Detection + node_signal 제어
#
#  동작:
#    1. ESP32-CAM이 WiFi TCP로 JPEG 스트림 전송 (esp32cam_wifi.ino)
#    2. RPi가 TCP 서버로 JPEG 수신
#    3. Face Detection (Haar Cascade) 수행
#    4. 얼굴 감지 시 node_signal에 UART로 명령 전송
#       - PED_EXTEND: 보행 초록 +3초
#       - C0: 차량 LED 빨간색 + DWM1000로 차량 속도 0
#
#  설정:
#    ESP32-CAM WiFi: SSID="GOODMILK", RPi IP=192.168.0.12
#    RPi TCP Port: 5005
#    node_signal UART: /dev/ttyAMA2 (115200 baud)
#
#  실행:
#    python3 raspi.py --tcp --tcp-port 5005
#
#  의존성:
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
DEFAULT_TCP_PORT = 5005              # ESP32-CAM TCP 수신 포트
SIG_PORT         = "/dev/ttyAMA2"    # node_signal UART
SIG_BAUD         = 115200

# Face Detection 설정
FACE_CASCADE_PATH = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
FACE_DETECTION_CONFIG = {
    'scaleFactor': 1.1,    # test.py와 동일
    'minNeighbors': 5,     # test.py와 동일
    'minSize': (30, 30),   # test.py와 동일
}

# 얼굴 감지 동작
FACE_ACTION = "보행자 감지 → PED_EXTEND + CAR_RED (차량 정지)"

# 같은 조건 연속 감지 억제 간격 (초)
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
    """node_signal UART 포트 열기"""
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
        print(f"  1) /boot/firmware/config.txt 에 dtoverlay=uart2 추가 후 재부팅")
        print(f"  2) sudo usermod -aG dialout $USER  (권한)")
        sys.exit(1)


def build_face_detector():
    """Haar Cascade Face Detector 생성"""
    detector = cv2.CascadeClassifier(FACE_CASCADE_PATH)
    if detector.empty():
        print(f"[ERROR] Haar Cascade 모델 로드 실패: {FACE_CASCADE_PATH}")
        sys.exit(1)
    return detector


def send_signal_cmd(sig_serial: serial.Serial, cmd: str):
    """node_signal 시리얼 명령 전송 (ASCII 명령)"""
    sig_serial.write((cmd + "\n").encode())
    print(f"[UART→signal] {cmd}")
    sys.stdout.flush()


def process_frame(face_detector, jpeg_bytes: bytes, frame_no: int,
                  last_action: list, last_save: list,
                  sig_serial: serial.Serial) -> None:
    """JPEG 바이트 → Face Detection → 명령 발령 + 주기적 파일 저장"""
    arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
    img = cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)  # 그레이스케일 변환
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

    # ── Face Detection 수행 ──────────────────────────
    faces = face_detector.detectMultiScale(
        img,
        scaleFactor=FACE_DETECTION_CONFIG['scaleFactor'],
        minNeighbors=FACE_DETECTION_CONFIG['minNeighbors'],
        minSize=FACE_DETECTION_CONFIG['minSize']
    )

    if len(faces) == 0:
        # 10프레임마다 alive 출력
        if frame_no % 10 == 0:
            print(f"[{now_str()}] frame={frame_no}  얼굴 없음  ({img.shape[1]}×{img.shape[0]})")
            sys.stdout.flush()
        return

    # ── 얼굴 감지 시 명령 발령 (Cooldown 적용) ──────
    now = time.time()
    if now - last_action[0] < COOLDOWN_SEC:
        return  # 쿨다운 중 — 중복 명령 억제
    last_action[0] = now

    print(f"[{now_str()}] ★ FACE  감지: {len(faces)}개  frame={frame_no}  {img.shape[1]}×{img.shape[0]}")
    print(f"              → {FACE_ACTION}")
    sys.stdout.flush()

    # ── node_signal 명령 발령 ────────────────────
    send_signal_cmd(sig_serial, "PED_EXTEND")  # 보행 초록 +3초
    send_signal_cmd(sig_serial, "C0")          # 차량 신호 RED 강제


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
    ap = argparse.ArgumentParser(description="ESP32-CAM → RPi Face Detection + node_signal 제어")
    ap.add_argument("--tcp", action="store_true", default=True,
                    help="WiFi TCP 소켓 수신 모드 (기본값)")
    ap.add_argument("--tcp-port", type=int, default=DEFAULT_TCP_PORT,
                    help=f"TCP 수신 포트 (기본: {DEFAULT_TCP_PORT})")
    ap.add_argument("--sig-port", default=SIG_PORT,
                    help=f"node_signal UART 포트 (기본: {SIG_PORT})")
    ap.add_argument("--sig-baud", type=int, default=SIG_BAUD,
                    help=f"node_signal 보드레이트 (기본: {SIG_BAUD})")
    args = ap.parse_args()

    print("=" * 70)
    print("  ESP32-CAM → RPi  Face Detection (보행자 감지)")
    print(f"  모드     : WiFi TCP  포트 {args.tcp_port}")
    print(f"  알고리즘 : Haar Cascade (haarcascade_frontalface_default.xml)")
    print(f"  동작     : 얼굴 감지 → {FACE_ACTION}")
    print(f"  node_signal: UART {args.sig_port} @ {args.sig_baud} baud")
    print(f"  응급차량 : node_car 버튼 → UWB → node_signal (카메라와 무관)")
    if SAVE_INTERVAL_SEC > 0:
        print(f"  저장     : {SAVE_INTERVAL_SEC:.0f}초 간격 → ./{SAVE_DIR}/")
    print("  종료     : Ctrl+C")
    print("=" * 70)

    # TCP 서버 열기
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

    # node_signal UART 열기
    sig_serial = open_serial(args.sig_port, args.sig_baud)
    print(f"[OK] node_signal UART 열림: {args.sig_port}\n")

    # Face Detector 생성
    face_detector = build_face_detector()
    print(f"[OK] Face Detector 로드 완료\n")

    buf        = bytearray()
    frame_no   = 0
    last_action = [0.0]       # 마지막 명령 발령 시각 (쿨다운용)
    last_save  = [0.0]        # 마지막 저장 시각
    total_rx   = 0            # 총 수신 바이트
    last_diag  = time.time()  # 마지막 진단 출력 시각

    while _running:
        chunk = read_chunk()

        # ── 진단: 3초마다 수신 상황 출력 ─────────────────────
        now_d = time.time()
        if now_d - last_diag >= 3.0:
            last_diag = now_d
            if total_rx == 0:
                print(f"[{now_str()}] ⏳ 대기 중... 수신 바이트 없음  (ESP32-CAM WiFi 확인)")
            else:
                print(f"[{now_str()}] 📡 수신 중... 누적 {total_rx} bytes  frame={frame_no}")
            sys.stdout.flush()

        if not chunk:
            continue

        total_rx += len(chunk)
        buf.extend(chunk)

        for jpeg in parse_frames(buf):
            frame_no += 1
            process_frame(face_detector, jpeg, frame_no, last_action, last_save, sig_serial)

    close_src()
    sig_serial.close()
    print("\n[종료]")


if __name__ == "__main__":
    main()
