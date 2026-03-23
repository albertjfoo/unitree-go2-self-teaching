"""
camera_node.py

ROS2 node: Go2 front camera with face and red object detection.

Publishes:
  /go2/camera  (sensor_msgs/Image) — white-balance corrected frame

Also opens a local OpenCV display window.

Run standalone:
    ros2 run go2_bridge camera_node

Or via launch file:
    ros2 launch go2_bridge robot.launch.py
"""

import sys
import os

sys.path.insert(0, os.path.expanduser('~/go2-workspace/src'))

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from go2_connection import init_channel
from unitree_sdk2py.go2.video.video_client import VideoClient


def white_balance(frame):
    result = frame.astype(np.float32)
    result[:, :, 0] = result[:, :, 0] * 1.8
    result[:, :, 1] = result[:, :, 1] * 1.1
    result[:, :, 2] = result[:, :, 2] * 0.75
    return np.clip(result, 0, 255).astype(np.uint8)


def detect_faces(frame, detector):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    faces = detector.detectMultiScale(gray, scaleFactor=1.1, minNeighbors=5, minSize=(60, 60))
    for (x, y, w, h) in faces:
        cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
        cv2.putText(frame, 'FACE', (x, y - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return frame, len(faces)


def detect_red(frame, raw):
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


class CameraNode(Node):

    def __init__(self):
        super().__init__('go2_camera')

        self.pub = self.create_publisher(Image, '/go2/camera', 10)
        self.bridge = CvBridge()
        self.detector = cv2.CascadeClassifier(
            cv2.data.haarcascades + 'haarcascade_frontalface_default.xml')

        self.get_logger().info('Initializing Go2 camera...')
        init_channel()

        self.client = VideoClient()
        self.client.SetTimeout(10.0)
        self.client.Init()

        # Poll camera at ~20 Hz
        self.create_timer(0.05, self.timer_callback)
        self.get_logger().info('Camera node ready. Publishing → /go2/camera')

    def timer_callback(self):
        code, data = self.client.GetImageSample()
        if code != 0 or not data:
            return

        jpg = np.frombuffer(bytes(data), dtype=np.uint8)
        frame = cv2.imdecode(jpg, cv2.IMREAD_COLOR)
        if frame is None:
            return

        raw = frame.copy()
        frame = white_balance(frame)
        frame, num_faces = detect_faces(frame, self.detector)
        frame = detect_red(frame, raw)

        cv2.putText(frame, f'Faces: {num_faces}', (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(frame, 'Red detection ON', (10, 50),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

        cv2.imshow('Go2 Front Camera', frame)
        cv2.waitKey(1)

        # Publish to ROS2 topic
        self.pub.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
