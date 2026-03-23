"""
obstacle_avoid.py

Phase 04, Step 2: walk forward and stop when the robot's built-in LiDAR
obstacle distance service detects something ahead.

The robot publishes pre-computed obstacle distances on rt/utlidar/range_info:
  point.x = front distance
  point.y = left distance
  point.z = right distance

Run with:
    python scripts/obstacle_avoid.py
"""

import sys
import os
import time
import threading

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from go2_connection import init_channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PointStamped_
from unitree_sdk2py.go2.sport.sport_client import SportClient

STOP_DISTANCE = 1.0   # metres — stop if front obstacle within this distance
CLEAR_HOLD    = 2.0   # seconds — stay stopped after last detection
WALK_SPEED    = 0.15  # m/s

front_dist    = float('inf')
lock          = threading.Lock()


def range_callback(msg):
    global front_dist
    with lock:
        front_dist = float(msg.point.x)


def main():
    print("Go2-W Obstacle Avoidance (range_info)")
    print("======================================")
    print(f"Stop distance: {STOP_DISTANCE}m")
    input("Press Enter to begin...\n")

    init_channel()

    sub = ChannelSubscriber('rt/utlidar/range_info', PointStamped_)
    sub.Init(range_callback, 10)
    print("[go2] Range sensor ready.")

    client = SportClient()
    client.SetTimeout(10.0)
    client.Init()
    print("[go2] SportClient ready.")

    print("\nStanding up...")
    client.StandUp()
    time.sleep(2)
    client.BalanceStand()
    time.sleep(2)

    print("Walking. Press Ctrl+C to stop.\n")
    stopped       = False
    last_detection = 0.0

    try:
        while True:
            with lock:
                dist = front_dist
            now = time.time()

            if dist < STOP_DISTANCE:
                last_detection = now
                if not stopped:
                    client.StopMove()
                    print(f"\n[STOP] Obstacle at {dist:.2f}m")
                    stopped = True

            if stopped and (now - last_detection) > CLEAR_HOLD:
                print("[GO]   Path clear")
                stopped = False

            if not stopped:
                client.Move(WALK_SPEED, 0.0, 0.0)
                print(f"  Walking... front: {dist:.2f}m", end='\r')

            time.sleep(0.05)

    except KeyboardInterrupt:
        print("\nStopping.")
        client.StopMove()


if __name__ == '__main__':
    main()
