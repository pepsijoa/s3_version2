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
from collections import deque

import serial
import cv2
import numpy as np

# ── 기본 설정 ─────────────────────────────────────────────────
DEFAULT_TCP_PORT = 5005              # ESP32-CAM TCP 수신 포트
SIG_PORT         = "/dev/ttyAMA3"    # node_signal UART (GPIO4/5 = UART3)
SIG_BAUD         = 115200

# ── 프로토콜 정의 (protocol.h 호환) ───────────────────────────
PROTO_STX      = 0x02  # Start of frame
PROTO_ETX      = 0x03  # End of frame
PROTO_DLE      = 0x10  # Data Link Escape (byte stuffing)
PROTO_DLE_XOR  = 0x20  # DLE stuffing XOR mask

CMD_CTRL_FWD   = 0x54  # RPi → ESP32 (제어 명령 전달)

# ── 명령 코드 매핑 (사용자 친화적 → 2바이트 코드) ──────────
CMD_MAP = {
    "PED_EXTEND": "P1",   # 보행자 초록 연장 (+3초)
    "PED_RED":    "P0",   # 보행자 빨간불 강제
    "CAR_RED":    "C0",   # 차량 빨간불 강제
    "CAR_GREEN":  "C1",   # 차량 초록불 강제
    "EMERGENCY":  "C9",   # 비상 모드
}

# Face Detection 설정
# 1. 로컬 파일 우선 (프로젝트 디렉토리)
# 2. cv2.data 속성 (pip 설치)
# 3. 시스템 경로 (/usr/share)
script_dir = os.path.dirname(os.path.abspath(__file__))
local_cascade = os.path.join(script_dir, 'haarcascade_frontalface_default.xml')

if os.path.exists(local_cascade):
    FACE_CASCADE_PATH = local_cascade
else:
    try:
        FACE_CASCADE_PATH = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
    except AttributeError:
        # Fallback: 시스템 경로에서 탐색
        possible_paths = [
            '/usr/share/opencv4/haarcascades/haarcascade_frontalface_default.xml',
            '/usr/local/share/opencv4/haarcascades/haarcascade_frontalface_default.xml',
            '/usr/share/opencv/haarcascades/haarcascade_frontalface_default.xml',
            '/usr/local/share/opencv/haarcascades/haarcascade_frontalface_default.xml',
        ]
        FACE_CASCADE_PATH = None
        for p in possible_paths:
            if os.path.exists(p):
                FACE_CASCADE_PATH = p
                break
        if FACE_CASCADE_PATH is None:
            print("[ERROR] Haar Cascade 파일을 찾을 수 없습니다.")
            print("  다운로드:")
            print("  wget -O haarcascade_frontalface_default.xml \\")
            print("    https://raw.githubusercontent.com/opencv/opencv/master/data/haarcascades/haarcascade_frontalface_default.xml")
            sys.exit(1)

FACE_DETECTION_CONFIG = {
    'scaleFactor': 1.15,    # 이미지 피라미드 스케일 (1.1 = 정밀, 1.15 = 균형, 1.2~1.3 = 고속)
    'minNeighbors': 5,      # 최소 이웃 개수 (↑ = False Positive 감소, ↓ = 감지율 증가)
    'minSize': (30, 30),    # 최소 얼굴 크기 (픽셀) — 작은 얼굴도 감지
}

# 연속 감지 필터 (시간적 필터링)
CONSECUTIVE_FRAMES = 3  # 연속 N개 프레임에서 얼굴 감지 시 명령 발령 (3 = 빠른 반응)

# 얼굴 감지 동작
FACE_ACTION = "보행자 감지 → PED_EXTEND + CAR_RED (차량 정지)"

# 같은 조건 연속 감지 억제 간격 (초)
COOLDOWN_SEC = 2.0  # 재감지 간격 단축 (2초)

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


# ── 프로토콜 함수 (protocol.cpp 호환) ─────────────────────────
# CRC-8 / SMBUS (poly=0x07) 256-byte 룩업 테이블
CRC8_TABLE = bytes([
    0x00, 0x07, 0x0E, 0x09, 0x1C, 0x1B, 0x12, 0x15,
    0x38, 0x3F, 0x36, 0x31, 0x24, 0x23, 0x2A, 0x2D,
    0x70, 0x77, 0x7E, 0x79, 0x6C, 0x6B, 0x62, 0x65,
    0x48, 0x4F, 0x46, 0x41, 0x54, 0x53, 0x5A, 0x5D,
    0xE0, 0xE7, 0xEE, 0xE9, 0xFC, 0xFB, 0xF2, 0xF5,
    0xD8, 0xDF, 0xD6, 0xD1, 0xC4, 0xC3, 0xCA, 0xCD,
    0x90, 0x97, 0x9E, 0x99, 0x8C, 0x8B, 0x82, 0x85,
    0xA8, 0xAF, 0xA6, 0xA1, 0xB4, 0xB3, 0xBA, 0xBD,
    0xC7, 0xC0, 0xC9, 0xCE, 0xDB, 0xDC, 0xD5, 0xD2,
    0xFF, 0xF8, 0xF1, 0xF6, 0xE3, 0xE4, 0xED, 0xEA,
    0xB7, 0xB0, 0xB9, 0xBE, 0xAB, 0xAC, 0xA5, 0xA2,
    0x8F, 0x88, 0x81, 0x86, 0x93, 0x94, 0x9D, 0x9A,
    0x27, 0x20, 0x29, 0x2E, 0x3B, 0x3C, 0x35, 0x32,
    0x1F, 0x18, 0x11, 0x16, 0x03, 0x04, 0x0D, 0x0A,
    0x57, 0x50, 0x59, 0x5E, 0x4B, 0x4C, 0x45, 0x42,
    0x6F, 0x68, 0x61, 0x66, 0x73, 0x74, 0x7D, 0x7A,
    0x89, 0x8E, 0x87, 0x80, 0x95, 0x92, 0x9B, 0x9C,
    0xB1, 0xB6, 0xBF, 0xB8, 0xAD, 0xAA, 0xA3, 0xA4,
    0xF9, 0xFE, 0xF7, 0xF0, 0xE5, 0xE2, 0xEB, 0xEC,
    0xC1, 0xC6, 0xCF, 0xC8, 0xDD, 0xDA, 0xD3, 0xD4,
    0x69, 0x6E, 0x67, 0x60, 0x75, 0x72, 0x7B, 0x7C,
    0x51, 0x56, 0x5F, 0x58, 0x4D, 0x4A, 0x43, 0x44,
    0x19, 0x1E, 0x17, 0x10, 0x05, 0x02, 0x0B, 0x0C,
    0x21, 0x26, 0x2F, 0x28, 0x3D, 0x3A, 0x33, 0x34,
    0x4E, 0x49, 0x40, 0x47, 0x52, 0x55, 0x5C, 0x5B,
    0x76, 0x71, 0x78, 0x7F, 0x6A, 0x6D, 0x64, 0x63,
    0x3E, 0x39, 0x30, 0x37, 0x22, 0x25, 0x2C, 0x2B,
    0x06, 0x01, 0x08, 0x0F, 0x1A, 0x1D, 0x14, 0x13,
    0xAE, 0xA9, 0xA0, 0xA7, 0xB2, 0xB5, 0xBC, 0xBB,
    0x96, 0x91, 0x98, 0x9F, 0x8A, 0x8D, 0x84, 0x83,
    0xDE, 0xD9, 0xD0, 0xD7, 0xC2, 0xC5, 0xCC, 0xCB,
    0xE6, 0xE1, 0xE8, 0xEF, 0xFA, 0xFD, 0xF4, 0xF3,
])

def proto_crc8(data: bytes) -> int:
    """CRC-8 계산 (protocol.cpp와 동일한 룩업 테이블)"""
    crc = 0x00
    for b in data:
        crc = CRC8_TABLE[crc ^ b]
    return crc


def proto_build_frame(payload: bytes) -> bytes:
    """
    바이너리 프레임 생성 (protocol.cpp proto_build_frame 호환)

    구조: [STX] [LEN] [PAYLOAD...] [CRC8] [ETX]
          + DLE 바이트 스터핑 (STX/ETX/DLE 발견 시 DLE + (byte ^ DLE_XOR) 변환)

    반환: 완성된 프레임 (bytes)
    """
    if len(payload) > 64:  # PROTO_MAX_PAYLOAD
        raise ValueError("Payload too large (max 64 bytes)")

    # raw_buf: [LEN][PAYLOAD...][CRC8]
    plen = len(payload)
    raw_buf = bytearray([plen])
    raw_buf.extend(payload)

    # CRC over [LEN] + [PAYLOAD]
    crc = proto_crc8(raw_buf)
    raw_buf.append(crc)

    # DLE 바이트 스터핑
    frame = bytearray([PROTO_STX])
    for b in raw_buf:
        if b in (PROTO_STX, PROTO_ETX, PROTO_DLE):
            frame.append(PROTO_DLE)
            frame.append(b ^ PROTO_DLE_XOR)
        else:
            frame.append(b)
    frame.append(PROTO_ETX)

    return bytes(frame)


def build_ctrl_fwd_payload(topic: str, data: bytes) -> bytes:
    """
    CMD_CTRL_FWD 페이로드 생성

    구조: [CMD_CTRL_FWD] [topic_len] [topic...] [data_len_HI] [data_len_LO] [data...]

    예:
        topic = "command/light"
        data  = b"P1"
        → [0x54][0x0D]['c','o',...,'t'][0x00][0x02]['P']['1']
    """
    topic_bytes = topic.encode('ascii')
    topic_len = len(topic_bytes)
    data_len = len(data)

    if topic_len > 31:
        raise ValueError("Topic too long (max 31 bytes)")
    if data_len > 255:
        raise ValueError("Data too long (max 255 bytes)")

    payload = bytearray([CMD_CTRL_FWD, topic_len])
    payload.extend(topic_bytes)
    payload.append((data_len >> 8) & 0xFF)  # data_len_HI
    payload.append(data_len & 0xFF)         # data_len_LO
    payload.extend(data)

    return bytes(payload)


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
    """
    node_signal 명령 전송 (바이너리 프로토콜)

    cmd: "PED_EXTEND", "CAR_RED", "CAR_GREEN", "EMERGENCY" 등
         또는 직접 2바이트 코드 ("P1", "C0", "C1", "C9", "P0")
         → command/light 토픽으로 전송
    """
    # 명령 매핑 (사용자 친화적 이름 → 2바이트 코드)
    actual_cmd = CMD_MAP.get(cmd, cmd)  # 매핑에 없으면 그대로 사용

    # 2바이트 코드만 전송
    if len(actual_cmd) != 2:
        print(f"[ERROR] 잘못된 명령 코드: {cmd} → {actual_cmd} (2바이트 필요)")
        return

    cmd_bytes = actual_cmd.encode('ascii')

    # CMD_CTRL_FWD 페이로드 생성
    payload = build_ctrl_fwd_payload("command/light", cmd_bytes)

    # 프레임 생성 (STX/ETX/CRC8/DLE 스터핑)
    frame = proto_build_frame(payload)

    # UART 전송
    sig_serial.write(frame)
    sig_serial.flush()

    print(f"[UART→signal] {cmd} → {actual_cmd}  ({len(frame)} bytes)")
    sys.stdout.flush()


def process_frame(face_detector, jpeg_bytes: bytes, frame_no: int,
                  last_action: list, last_save: list,
                  sig_serial: serial.Serial,
                  detection_history: deque) -> None:
    """
    JPEG 바이트 → Face Detection → 명령 발령 + 주기적 파일 저장

    연속 감지 필터:
      - 최근 CONSECUTIVE_FRAMES개 프레임에서 모두 얼굴 감지 시 명령 발령
      - 오검출(False Positive) 방지
    """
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
        # print(f"[{now_str()}] 📷 저장: {path}  ({len(jpeg_bytes)} bytes)")
        sys.stdout.flush()

    # ── Face Detection 수행 ──────────────────────────
    faces = face_detector.detectMultiScale(
        img,
        scaleFactor=FACE_DETECTION_CONFIG['scaleFactor'],
        minNeighbors=FACE_DETECTION_CONFIG['minNeighbors'],
        minSize=FACE_DETECTION_CONFIG['minSize']
    )

    # ── 감지 결과를 히스토리에 추가 ──────────────────────
    detected = len(faces) > 0
    detection_history.append(detected)

    # 디버그: 현재 감지 상태 출력 (선택적)
    if frame_no % 30 == 0:  # 30프레임마다 출력
        history_str = ''.join(['O' if d else 'X' for d in detection_history])
        print(f"[{now_str()}] 감지 히스토리 (최근 {len(detection_history)}): {history_str}")
        sys.stdout.flush()

    # ── 연속 감지 확인 ────────────────────────────────
    if len(detection_history) < CONSECUTIVE_FRAMES:
        # 아직 충분한 프레임이 쌓이지 않음
        return

    if not all(detection_history):
        # 연속 감지 조건 미충족 (중간에 미감지 프레임 있음)
        return

    # ── 명령 발령 (Cooldown 적용) ──────────────────────
    now = time.time()
    if now - last_action[0] < COOLDOWN_SEC:
        return  # 쿨다운 중 — 중복 명령 억제
    last_action[0] = now

    print(f"[{now_str()}] 🚨 FACE 연속 감지! (연속 {CONSECUTIVE_FRAMES}프레임)")
    print(f"              → {FACE_ACTION}")
    sys.stdout.flush()

    # 명령 발령 후 히스토리 초기화 (중복 방지)
    detection_history.clear()

    # ── node_signal 명령 발령 ────────────────────
    # P1: 보행자 초록 강제 + extraWalk +3초
    #     → phase=4 (PED_GREEN, 차량 자동 RED) + UWB 전송
    send_signal_cmd(sig_serial, "PED_EXTEND")  # P1 → 보행자 초록 + 차량 정지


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
    detection_history = deque(maxlen=CONSECUTIVE_FRAMES)  # 연속 감지 히스토리

    while _running:
        chunk = read_chunk()

        # ── 진단: 3초마다 수신 상황 출력 ─────────────────────
        now_d = time.time()
        if now_d - last_diag >= 3.0:
            last_diag = now_d
            # if total_rx == 0:
            #     print(f"[{now_str()}] ⏳ 대기 중... 수신 바이트 없음  (ESP32-CAM WiFi 확인)")
            # else:
            #     print(f"[{now_str()}] 📡 수신 중... 누적 {total_rx} bytes  frame={frame_no}")
            sys.stdout.flush()

        if not chunk:
            continue

        total_rx += len(chunk)
        buf.extend(chunk)

        for jpeg in parse_frames(buf):
            frame_no += 1
            process_frame(face_detector, jpeg, frame_no, last_action, last_save, sig_serial, detection_history)

    close_src()
    sig_serial.close()
    print("\n[종료]")


if __name__ == "__main__":
    main()
