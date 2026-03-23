"""
probe_range_obstacle.py
Print range_obstacle[4] from SportModeState to identify which index is front.
Move/place an obstacle in front of the robot and watch which index changes.
"""
import sys
import os
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))
from go2_connection import init_channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

latest = None

def on_state(msg):
    global latest
    latest = msg


init_channel()

sub = ChannelSubscriber('rt/lf/sportmodestate', SportModeState_)
sub.Init(on_state, 10)

print("Listening to range_obstacle on lf/sportmodestate")
print("Place obstacles around the robot to identify which index = front/rear/left/right")
print(f"{'[0]':>8} {'[1]':>8} {'[2]':>8} {'[3]':>8}   mode  gait")
print("-" * 55)

try:
    while True:
        if latest:
            r = latest.range_obstacle
            print(f"{r[0]:8.2f} {r[1]:8.2f} {r[2]:8.2f} {r[3]:8.2f}   "
                  f"{latest.mode:4d}  {latest.gait_type:4d}", end='\r')
        time.sleep(0.1)
except KeyboardInterrupt:
    print("\nDone.")
