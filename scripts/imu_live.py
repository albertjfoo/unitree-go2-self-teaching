"""
imu_live.py

Phase 02, Steps 1+2: subscribe to the Go2's low-level state topic,
print accelerometer and gyroscope values in real time, and log all
readings to a timestamped CSV file.

Run with:
    python scripts/imu_live.py

Tilt or move the robot while it's running — watch the numbers change.
CSV is written to logs/imu_<timestamp>.csv
"""

import sys
import time
import os
import csv
from datetime import datetime

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from rich.console import Console
from rich.table import Table
from rich import box

from go2_connection import init_channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_

console = Console()
latest_imu = {}

FIELDS = ['timestamp', 'accel_x', 'accel_y', 'accel_z',
          'gyro_x', 'gyro_y', 'gyro_z', 'roll', 'pitch', 'yaw']


def low_state_callback(msg: LowState_):
    imu = msg.imu_state
    latest_imu['accel_x'] = round(imu.accelerometer[0], 4)
    latest_imu['accel_y'] = round(imu.accelerometer[1], 4)
    latest_imu['accel_z'] = round(imu.accelerometer[2], 4)
    latest_imu['gyro_x']  = round(imu.gyroscope[0], 4)
    latest_imu['gyro_y']  = round(imu.gyroscope[1], 4)
    latest_imu['gyro_z']  = round(imu.gyroscope[2], 4)
    latest_imu['roll']    = round(imu.rpy[0], 4)
    latest_imu['pitch']   = round(imu.rpy[1], 4)
    latest_imu['yaw']     = round(imu.rpy[2], 4)
    latest_imu['timestamp'] = datetime.now().isoformat(timespec='milliseconds')


def print_imu():
    table = Table(title="Go2-W IMU Live", box=box.SIMPLE_HEAVY, show_header=True)
    table.add_column("Field", style="cyan", min_width=12)
    table.add_column("Value", style="white", min_width=10)
    table.add_column("Unit", style="dim")

    units = {
        'accel_x': 'm/s²', 'accel_y': 'm/s²', 'accel_z': 'm/s²',
        'gyro_x':  'rad/s', 'gyro_y': 'rad/s', 'gyro_z': 'rad/s',
        'roll':    'rad',   'pitch':  'rad',    'yaw':    'rad',
    }

    if not latest_imu:
        table.add_row("status", "[yellow]waiting for data…[/yellow]", "")
    else:
        for k, v in latest_imu.items():
            table.add_row(k, str(v), units.get(k, ''))

    console.clear()
    console.print(table)


def main():
    console.print("[bold cyan]Go2-W IMU Live[/bold cyan]")
    console.print("Initializing…\n")

    init_channel()

    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(low_state_callback, 10)

    # Create logs/ directory and open a timestamped CSV file
    logs_dir = os.path.join(os.path.dirname(__file__), '..', 'logs')
    os.makedirs(logs_dir, exist_ok=True)
    csv_path = os.path.join(logs_dir, f"imu_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")

    console.print(f"[green]Subscribed to rt/lowstate[/green]")
    console.print(f"Logging to [cyan]{csv_path}[/cyan]")
    console.print("Move the robot — press [bold]Ctrl+C[/bold] to stop.\n")

    with open(csv_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()

        try:
            while True:
                print_imu()
                if latest_imu:
                    writer.writerow({k: latest_imu.get(k, '') for k in FIELDS})
                    f.flush()
                time.sleep(0.1)
        except KeyboardInterrupt:
            console.print(f"\n[yellow]Stopped. CSV saved to {csv_path}[/yellow]")


if __name__ == '__main__':
    main()
