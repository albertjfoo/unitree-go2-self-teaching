"""
enable_obstacle_avoid.py

Switches the Go2 to AI/obstacle avoidance mode using the motion switcher,
then enables and tests the ObstaclesAvoidClient.

Run with:
    python scripts/enable_obstacle_avoid.py
"""

import sys
import os
import time
import json

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from go2_connection import init_channel
from unitree_sdk2py.rpc.client import Client
from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import ObstaclesAvoidClient


class MotionSwitcherClient(Client):
    """Minimal motion switcher to change robot mode."""
    def __init__(self):
        super().__init__("motion_switcher", False)

    def Init(self):
        self._SetApiVerson("1.0.0.0")
        self._RegistApi(1001, 0)  # GetMode
        self._RegistApi(1002, 0)  # SwitchMode

    def GetMode(self):
        code, data = self._Call(1001, json.dumps({}))
        if code == 0:
            return code, json.loads(data).get("name", "unknown")
        return code, None

    def SwitchMode(self, mode: str):
        code, data = self._Call(1002, json.dumps({"name": mode}))
        return code


def main():
    init_channel()
    time.sleep(1)

    # Check and switch mode
    switcher = MotionSwitcherClient()
    switcher.SetTimeout(10.0)
    switcher.Init()

    code, mode = switcher.GetMode()
    print(f"Current mode: {mode} (code {code})")

    if mode != "ai":
        print("Switching to AI mode...")
        code = switcher.SwitchMode("ai")
        print(f"SwitchMode → code {code} ({'OK' if code == 0 else 'FAILED'})")
        time.sleep(2)

        code, mode = switcher.GetMode()
        print(f"Mode is now: {mode}")

    # Try obstacle avoidance
    client = ObstaclesAvoidClient()
    client.SetTimeout(10.0)
    client.Init()

    code, enabled = client.SwitchGet()
    print(f"\nObstaclesAvoid SwitchGet → code {code}, enabled: {enabled}")

    if code == 0:
        print("Enabling obstacle avoidance...")
        code = client.SwitchSet(True)
        print(f"SwitchSet → code {code} ({'OK' if code == 0 else 'FAILED'})")


if __name__ == '__main__':
    main()
