"""
walk_square.py

Phase 03, Step 1: walk a 0.4m square and stop.

Each side: move forward at 0.3 m/s for ~1.3s → turn 90° → repeat x4

Run with:
    python scripts/walk_square.py

Make sure the robot has at least 0.6m clear space in all directions.
"""

import sys
import os
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from go2_connection import init_channel
from unitree_sdk2py.go2.sport.sport_client import SportClient

# Tuning constants — adjust if the square isn't accurate
SIDE_SPEED   = 0.15  # m/s forward (slow)
SIDE_TIME    = 2.67  # seconds → 0.15 * 2.67 ≈ 0.4m per side
TURN_SPEED   = 0.3   # rad/s (slow)
TURN_TIME    = 5.24  # seconds → 0.3 * 5.24 ≈ π/2 rad (90°)
PAUSE        = 0.5   # seconds between moves


def move(client, vx, vy, vyaw, duration):
    """Send a velocity command for a fixed duration, then stop."""
    end = time.time() + duration
    first = True
    while time.time() < end:
        code = client.Move(vx, vy, vyaw)
        if first:
            print(f"      Move({vx}, {vy}, {vyaw}) → code {code} ({'OK' if code == 0 else 'FAILED'})")
            first = False
        time.sleep(0.05)
    client.StopMove()
    time.sleep(PAUSE)


def main():
    print("Go2-W Walk Square")
    print("==================")
    print("Robot will walk a 0.4m square.")
    print("Make sure there is 0.6m clear space in all directions.")
    input("Press Enter to begin...\n")

    init_channel()

    client = SportClient()
    client.SetTimeout(10.0)
    client.Init()

    print("[go2] SportClient ready.")

    # Stand up, then switch to balance stand (dynamic walk-ready mode)
    print("\nStanding up...")
    client.StandUp()
    time.sleep(2)
    print("Switching to balance stand...")
    code = client.BalanceStand()
    print(f"  BalanceStand → code {code} ({'OK' if code == 0 else 'FAILED'})")
    time.sleep(2)

    # Walk 4 sides
    for side in range(1, 5):
        print(f"\n[{side}/4] Forward...")
        move(client, SIDE_SPEED, 0.0, 0.0, SIDE_TIME)

        print(f"[{side}/4] Turning 90°...")
        move(client, 0.0, 0.0, TURN_SPEED, TURN_TIME)

    print("\nSquare complete. Stopping.")
    client.StopMove()
    print("Done.")


if __name__ == '__main__':
    main()
