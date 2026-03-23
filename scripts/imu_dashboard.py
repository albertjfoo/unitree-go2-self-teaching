"""
imu_dashboard.py

Subscribes to /go2/imu (ROS2) and displays a live rich dashboard.

Run in a second terminal while imu_node is running:
    source /opt/ros/jazzy/setup.bash
    python scripts/imu_dashboard.py
"""

import sys
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from rich.console import Console
from rich.table import Table
from rich.live import Live
from rich import box

console = Console()
latest = {}


def make_table():
    table = Table(title="Go2-W IMU via ROS2  (/go2/imu)", box=box.SIMPLE_HEAVY)
    table.add_column("Field",  style="cyan",  min_width=14)
    table.add_column("Value",  style="white", min_width=12)
    table.add_column("Unit",   style="dim")

    units = {
        'accel_x': 'm/s²', 'accel_y': 'm/s²', 'accel_z': 'm/s²',
        'gyro_x':  'rad/s', 'gyro_y': 'rad/s', 'gyro_z': 'rad/s',
    }

    if not latest:
        table.add_row("status", "[yellow]waiting for /go2/imu…[/yellow]", "")
    else:
        for k, v in latest.items():
            table.add_row(k, f"{v:+.4f}", units.get(k, ''))

    return table


class ImuDashboard(Node):

    def __init__(self):
        super().__init__('imu_dashboard')
        self.create_subscription(Imu, '/go2/imu', self.imu_callback, 10)

    def imu_callback(self, msg: Imu):
        latest['accel_x'] = msg.linear_acceleration.x
        latest['accel_y'] = msg.linear_acceleration.y
        latest['accel_z'] = msg.linear_acceleration.z
        latest['gyro_x']  = msg.angular_velocity.x
        latest['gyro_y']  = msg.angular_velocity.y
        latest['gyro_z']  = msg.angular_velocity.z


def main():
    rclpy.init()
    node = ImuDashboard()

    with Live(make_table(), console=console, refresh_per_second=10) as live:
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
                live.update(make_table())
        except KeyboardInterrupt:
            pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
