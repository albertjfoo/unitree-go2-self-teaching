"""
connect_test.py

Step 2 of the study plan: verify the connection to the Go2-W and
print live robot state data to the terminal.

Run with:
    python scripts/connect_test.py

What it does:
    1. Initializes the DDS channel (the communication layer to the robot)
    2. Subscribes to the Go2's SportModeState topic
    3. Prints position, velocity, and battery info as it arrives
    4. Runs until you press Ctrl+C
"""

import sys
import time
import os

# Make sure src/ is importable when running from the project root
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from rich.console import Console
from rich.table import Table
from rich import box

from go2_connection import init_channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

console = Console()

# Latest state received from the robot
latest_state = {}


def sport_state_callback(msg: SportModeState_):
    """Called every time the robot publishes a new SportModeState message."""
    latest_state['position_x'] = round(msg.position[0], 4)
    latest_state['position_y'] = round(msg.position[1], 4)
    latest_state['position_z'] = round(msg.position[2], 4)
    latest_state['velocity_x'] = round(msg.velocity[0], 4)
    latest_state['velocity_y'] = round(msg.velocity[1], 4)
    latest_state['yaw_speed']  = round(msg.yaw_speed, 4)
    latest_state['gait_type']  = msg.gait_type
    latest_state['foot_raise_height'] = round(msg.foot_raise_height, 4)


def print_state():
    table = Table(title="Go2-W Live State", box=box.SIMPLE_HEAVY, show_header=True)
    table.add_column("Field", style="cyan", min_width=20)
    table.add_column("Value", style="white")

    if not latest_state:
        table.add_row("status", "[yellow]waiting for data…[/yellow]")
    else:
        for k, v in latest_state.items():
            table.add_row(k, str(v))

    console.clear()
    console.print(table)


def main():
    console.print("[bold cyan]Go2-W Connection Test[/bold cyan]")
    console.print("Initializing…\n")

    # 1. Init DDS channel
    init_channel()

    # 2. Subscribe to sport mode state
    sub = ChannelSubscriber("rt/lf/sportmodestate", SportModeState_)
    sub.Init(sport_state_callback, 10)

    console.print("[green]Subscribed to rt/lf/sportmodestate[/green]")
    console.print("Receiving data — press [bold]Ctrl+C[/bold] to stop.\n")

    # 3. Print loop
    try:
        while True:
            print_state()
            time.sleep(0.2)
    except KeyboardInterrupt:
        console.print("\n[yellow]Stopped.[/yellow]")


if __name__ == '__main__':
    main()
