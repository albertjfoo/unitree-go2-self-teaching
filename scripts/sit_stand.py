"""
sit_stand.py

Phase 02, Step 3: send your first commands to the Go2-W.

Sends: StandUp → wait 3s → Sit → wait 3s → StandUp

Run with:
    python scripts/sit_stand.py

Make sure the robot is standing and has clear space around it.
"""

import sys
import time
import os

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from go2_connection import init_channel
from unitree_sdk2py.go2.sport.sport_client import SportClient


def main():
    print("Go2-W Sit/Stand Command")
    print("========================")
    print("Make sure the robot is standing and has space around it.")
    input("Press Enter to begin...\n")

    # 1. Init DDS channel
    init_channel()

    # 2. Create the sport client and initialize it
    client = SportClient()
    client.SetTimeout(10.0)
    client.Init()

    print("[go2] SportClient ready.")

    # 3. Stand up (in case it isn't already)
    print("\n[1/3] Standing up...")
    code = client.StandUp()
    print(f"      StandUp → code {code} ({'OK' if code == 0 else 'FAILED'})")
    time.sleep(3)

    # 4. Sit
    print("[2/3] Sitting...")
    code = client.StandDown()
    print(f"      StandDown → code {code} ({'OK' if code == 0 else 'FAILED'})")
    time.sleep(3)

    # 5. Stand up again
    print("[3/3] Standing up again...")
    code = client.StandUp()
    print(f"      StandUp → code {code} ({'OK' if code == 0 else 'FAILED'})")

    print("\nDone.")


if __name__ == '__main__':
    main()
