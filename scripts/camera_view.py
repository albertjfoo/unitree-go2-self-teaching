"""
camera_view.py

Phase 03, Step 2: live camera feed from the Go2 with face detection.

Displays the front camera feed in a window.
Detected faces are highlighted with bounding boxes.

Run with:
    python scripts/camera_view.py

Press Q to quit.
"""

import sys
import os
import time
import numpy as np
import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from go2_connection import init_channel
from unitree_sdk2py.go2.video.video_client import VideoClient


def white_balance(frame):
    """Correct Go2 camera warm/yellow cast to match natural lighting.
    Tweak multipliers if colors still look off:
      B (blue):  increase to remove yellow, decrease if too blue
      G (green): usually fine at 1.05-1.1
      R (red):   decrease slightly to reduce orange cast
    """
    result = frame.astype(np.float32)
    result[:, :, 0] = result[:, :, 0] * 1.8   # boost blue channel
    result[:, :, 1] = result[:, :, 1] * 1.1   # slight green boost
    result[:, :, 2] = result[:, :, 2] * 0.75  # reduce red/orange cast
    return np.clip(result, 0, 255).astype(np.uint8)


def detect_faces(frame, detector):
    """Return frame with detected faces boxed."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    faces = detector.detectMultiScale(gray, scaleFactor=1.1, minNeighbors=5, minSize=(60, 60))
    for (x, y, w, h) in faces:
        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(frame, 'FACE', (x, y - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return frame, len(faces)


def detect_red(frame, raw):
    """Detect red using raw (pre-white-balance) frame, draw boxes on corrected frame."""
    hsv = cv2.cvtColor(raw, cv2.COLOR_BGR2HSV)
    mask1 = cv2.inRange(hsv, np.array([0, 160, 80]),   np.array([7, 255, 255]))
    mask2 = cv2.inRange(hsv, np.array([173, 160, 80]), np.array([180, 255, 255]))
    mask = cv2.bitwise_or(mask1, mask2)
    mask = cv2.erode(mask, None, iterations=2)
    mask = cv2.dilate(mask, None, iterations=2)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for cnt in contours:
        if cv2.contourArea(cnt) < 500:
            continue
        x, y, w, h = cv2.boundingRect(cnt)
        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 0, 255), 2)
        cv2.putText(frame, 'RED', (x, y - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    return frame


def main():
    print("Go2-W Camera Viewer")
    print("===================")
    print("Press Q in the video window to quit.\n")

    init_channel()

    client = VideoClient()
    client.SetTimeout(10.0)
    client.Init()

    # Load OpenCV's built-in face detector
    cascade_path = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
    detector = cv2.CascadeClassifier(cascade_path)

    print("[go2] VideoClient ready. Opening window...")

    fps_time = time.time()
    frame_count = 0

    while True:
        code, data = client.GetImageSample()
        if code != 0 or not data:
            print(f"[warn] GetImageSample failed (code {code}), retrying...")
            time.sleep(0.1)
            continue

        # Decode JPEG bytes → OpenCV image
        jpg = np.frombuffer(bytes(data), dtype=np.uint8)
        frame = cv2.imdecode(jpg, cv2.IMREAD_COLOR)
        if frame is None:
            continue

        # Fix white balance, detect faces and red objects
        raw = frame.copy()           # keep original for red detection
        frame = white_balance(frame)
        frame, num_faces = detect_faces(frame, detector)
        frame = detect_red(frame, raw)

        # FPS counter
        frame_count += 1
        elapsed = time.time() - fps_time
        if elapsed >= 1.0:
            fps = frame_count / elapsed
            frame_count = 0
            fps_time = time.time()
        else:
            fps = frame_count / max(elapsed, 0.001)

        cv2.putText(frame, f'FPS: {fps:.1f}', (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(frame, f'Faces: {num_faces}', (10, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(frame, 'Red detection ON', (10, 75),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        cv2.imshow('Go2 Front Camera', frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cv2.destroyAllWindows()
    print("Done.")


if __name__ == '__main__':
    main()
