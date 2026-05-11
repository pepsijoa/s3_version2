#!/usr/bin/env python3
# ============================================================
#  yolo_test.py
#  역할: /tmp/latest.jpg 읽어서 사람 감지되는지 확인
#
#  실행:
#    pip3 install ultralytics opencv-python
#    python3 yolo_test.py
# ============================================================

import cv2
import time
import os
from ultralytics import YOLO

IMAGE_PATH = "/tmp/latest.jpg"

# YOLOv8n (nano) — RPi에서 돌아가는 가장 가벼운 모델
model = YOLO("yolov8n.pt")

print("=== YOLO 사람 감지 테스트 ===")
print(f"이미지 경로: {IMAGE_PATH}")
print("Ctrl+C로 종료\n")

while True:
    # 파일 있는지 확인
    if not os.path.exists(IMAGE_PATH):
        print("[!] /tmp/latest.jpg 없음. ESP32-CAM 전송 대기 중...")
        time.sleep(1)
        continue

    # 이미지 읽기
    img = cv2.imread(IMAGE_PATH)
    if img is None:
        time.sleep(0.5)
        continue

    # YOLO 추론
    results = model(img, verbose=False)

    person_detected = False
    person_count = 0

    for r in results:
        for box in r.boxes:
            cls = int(box.cls[0])
            conf = float(box.conf[0])
            if cls == 0 and conf > 0.5:  # 0 = person
                person_detected = True
                person_count += 1
                x1, y1, x2, y2 = map(int, box.xyxy[0])
                print(f"[감지] 사람 {person_count}명  conf={conf:.2f}  box=({x1},{y1})-({x2},{y2})")

    if person_detected:
        print(f">>> 보행자 감지! 총 {person_count}명")
    else:
        print("[ ] 보행자 없음")

    time.sleep(0.5)
