"""
go2_connection.py

Handles initializing the DDS channel to the Unitree Go2-W.
Import this module in any script that needs to talk to the robot.

The Go2 uses CycloneDDS as its communication middleware. Everything —
commands and sensor data — flows over DDS topics on the same network.
"""

import os
import sys
from dotenv import load_dotenv

# Load config from config/robot.env
_env_path = os.path.join(os.path.dirname(__file__), '..', 'config', 'robot.env')
load_dotenv(_env_path)

NETWORK_INTERFACE = os.getenv('ROBOT_NETWORK_INTERFACE', 'eth0')
ROBOT_IP = os.getenv('ROBOT_IP', '192.168.123.161')


def init_channel():
    """
    Initialize the DDS communication channel to the robot.

    Must be called once before creating any SDK clients or subscribers.
    Binds to the network interface specified in config/robot.env.
    """
    print(f"[go2] Initializing DDS channel on interface: {NETWORK_INTERFACE}")
    try:
        # Set CYCLONEDDS_URI before importing the SDK channel module to avoid
        # a buffer overflow bug when passing the XML config string directly.
        os.environ['CYCLONEDDS_URI'] = (
            f'<CycloneDDS><Domain Id="any">'
            f'<General><Interfaces>'
            f'<NetworkInterface name="{NETWORK_INTERFACE}" multicast="true"/>'
            f'</Interfaces></General>'
            f'<Discovery>'
            f'<Peers><Peer address="{ROBOT_IP}"/></Peers>'
            f'<ParticipantIndex>auto</ParticipantIndex>'
            f'</Discovery>'
            f'</Domain></CycloneDDS>'
        )
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        ChannelFactoryInitialize(0)
        print("[go2] Channel initialized successfully.")
    except Exception as e:
        print(f"[go2] ERROR: Failed to initialize channel — {e}")
        print("[go2] Check that ROBOT_NETWORK_INTERFACE in config/robot.env matches")
        print("[go2] the interface connected to your Go2 (run `ip link` to list them).")
        sys.exit(1)
