"""
face_tracker.py

Phase 03, Step 3: face tracking — robot turns to keep a detected face centered.

Uses a proportional controller:
  - Measures how far the face center is from the image center (horizontal)
  - Sends a yaw velocity proportional to that error
  - Robot turns until the face is centered, then stops

Controls:
  Press Q in the video window to quit (sends StopMove before exiting).

Run with:
    python scripts/face_tracker.py
"""

import sys
import os
import time
import numpy as np
import cv2

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from go2_connection import init_channel
from unitree_sdk2py.go2.video.video_client import VideoClient
from unitree_sdk2py.go2.sport.sport_client import SportClient


# --- Tuning knobs -----------------------------------------------------------

# Proportional gain: how aggressively to turn per unit of error.
# Increase if the robot is too slow to track; decrease if it oscillates.
KP_YAW = 1.2

# Dead zone: fraction of frame width where we don't bother turning.
# Keeps the robot from jittering when the face is roughly centered.
DEAD_ZONE = 0.05   # 5% of frame width on each side

# Max yaw speed (rad/s). Go2 can do about 1.5 rad/s safely indoors.
MAX_YAW = 0.8

# Only track if the face bounding box is at least this many pixels wide.
# Filters out tiny false positives far in the background.
MIN_FACE_WIDTH = 60

# Seconds to wait after losing the face before sending StopMove.
LOST_TIMEOUT = 0.5

# ---------------------------------------------------------------------------


def white_balance(frame):
    result = frame.astype(np.float32)
    result[:, :, 0] *= 1.8
    result[:, :, 1] *= 1.1
    result[:, :, 2] *= 0.75
    return np.clip(result, 0, 255).astype(np.uint8)


def pick_best_face(faces):
    """Return the largest face (closest to camera) from a list of (x,y,w,h)."""
    if len(faces) == 0:
        return None
    return max(faces, key=lambda f: f[2] * f[3])


def draw_overlay(frame, face, error_frac, vyaw, tracking):
    h, w = frame.shape[:2]

    # Center crosshair
    cx, cy = w // 2, h // 2
    cv2.line(frame, (cx - 20, cy), (cx + 20, cy), (200, 200, 200), 1)
    cv2.line(frame, (cx, cy - 20), (cx, cy + 20), (200, 200, 200), 1)

    # Dead zone markers
    dz = int(DEAD_ZONE * w)
    cv2.line(frame, (cx - dz, 0), (cx - dz, h), (80, 80, 80), 1)
    cv2.line(frame, (cx + dz, 0), (cx + dz, h), (80, 80, 80), 1)

    if face is not None:
        x, y, fw, fh = face
        color = (0, 255, 0) if tracking else (0, 200, 255)
        cv2.rectangle(frame, (x, y), (x + fw, y + fh), color, 2)
        face_cx = x + fw // 2
        # Line from image center to face center
        cv2.line(frame, (cx, cy), (face_cx, cy), color, 1)
        label = f"FACE  err={error_frac:+.2f}  vyaw={vyaw:+.2f}"
        cv2.putText(frame, label, (x, y - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    status = "TRACKING" if tracking else "SEARCHING"
    cv2.putText(frame, status, (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                (0, 255, 0) if tracking else (0, 100, 255), 2)

    return frame


def main():
    print("Go2 Face Tracker")
    print("================")
    print("Robot will turn to keep detected faces centered.")
    print("Press Q to quit.\n")

    init_channel()

    video = VideoClient()
    video.SetTimeout(10.0)
    video.Init()

    sport = SportClient()
    sport.SetTimeout(5.0)
    sport.Init()

    cascade_path = cv2.data.haarcascades + 'haarcascade_frontalface_default.xml'
    detector = cv2.CascadeClassifier(cascade_path)

    print("[go2] Clients ready. Starting tracker...")

    last_seen = 0.0
    stopped = True

    while True:
        code, data = video.GetImageSample()
        if code != 0 or not data:
            time.sleep(0.05)
            continue

        jpg = np.frombuffer(bytes(data), dtype=np.uint8)
        frame = cv2.imdecode(jpg, cv2.IMREAD_COLOR)
        if frame is None:
            continue

        frame = white_balance(frame)
        h, w = frame.shape[:2]

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        raw_faces = detector.detectMultiScale(
            gray, scaleFactor=1.1, minNeighbors=5, minSize=(MIN_FACE_WIDTH, MIN_FACE_WIDTH)
        )
        faces = [f for f in raw_faces] if len(raw_faces) > 0 else []
        face = pick_best_face(faces)

        vyaw = 0.0
        error_frac = 0.0
        tracking = False

        if face is not None:
            last_seen = time.time()
            fx, fy, fw, fh = face
            face_cx = fx + fw / 2

            # Normalized horizontal error: -1 (left edge) to +1 (right edge)
            error_frac = (face_cx - w / 2) / (w / 2)

            if abs(error_frac) > DEAD_ZONE:
                # Negative because: face on right → positive error → turn right (negative yaw)
                vyaw = -KP_YAW * error_frac
                vyaw = max(-MAX_YAW, min(MAX_YAW, vyaw))
                sport.Move(0, 0, vyaw)
                stopped = False
                tracking = True
            else:
                # Face is centered — stop turning
                if not stopped:
                    sport.StopMove()
                    stopped = True
                tracking = True

        else:
            # No face detected
            elapsed_lost = time.time() - last_seen
            if elapsed_lost > LOST_TIMEOUT and not stopped:
                sport.StopMove()
                stopped = True

        frame = draw_overlay(frame, face, error_frac, vyaw, tracking)
        cv2.imshow('Go2 Face Tracker', frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    sport.StopMove()
    cv2.destroyAllWindows()
    print("Done.")


if __name__ == '__main__':
    main()
