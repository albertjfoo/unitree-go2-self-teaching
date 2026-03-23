import sys
import time
sys.path.insert(0, '/home/albert-foo/go2-workspace/venv/lib/python3.12/site-packages')

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.robot_state.robot_state_client import RobotStateClient

NETWORK_INTERFACE = "wlp0s20f3"

print(f"Connecting via interface: {NETWORK_INTERFACE}")
print("Initializing DDS channel...")

ChannelFactoryInitialize(0, NETWORK_INTERFACE)

client = RobotStateClient()
client.Init()

print("Waiting for robot response (5 seconds)...")
time.sleep(5)

code, state = client.ServiceList()
if code == 0:
    print("SUCCESS: Connected to robot!")
    print(f"Services available: {len(state)}")
else:
    print(f"No response from robot (code: {code})")
    print("Make sure the robot is powered on and on the same WiFi network.")
