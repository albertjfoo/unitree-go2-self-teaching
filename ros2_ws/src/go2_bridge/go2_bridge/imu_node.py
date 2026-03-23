"""
imu_node.py

ROS2 node that bridges the Go2 SDK to ROS2.

Publishes:
  /go2/imu  (sensor_msgs/Imu)  — accelerometer, gyroscope, orientation

Subscribes:
  /go2/cmd  (std_msgs/String)  — accepts: "stand_up", "stand_down"

Run with:
    ros2 run go2_bridge imu_node
"""

import sys
import os

# Allow importing go2_connection from src/
sys.path.insert(0, os.path.expanduser('~/go2-workspace/src'))

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from go2_connection import init_channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
from unitree_sdk2py.go2.sport.sport_client import SportClient


class Go2BridgeNode(Node):

    def __init__(self):
        super().__init__('go2_bridge')

        # Publisher: IMU data
        self.imu_pub = self.create_publisher(Imu, '/go2/imu', 10)

        # Subscriber: commands
        self.cmd_sub = self.create_subscription(
            String, '/go2/cmd', self.cmd_callback, 10)

        # Init Go2 SDK
        self.get_logger().info('Initializing Go2 DDS channel...')
        init_channel()

        # Sport client for commands
        self.sport = SportClient()
        self.sport.SetTimeout(10.0)
        self.sport.Init()

        # Subscribe to lowstate for IMU
        self.sub = ChannelSubscriber('rt/lowstate', LowState_)
        self.sub.Init(self.lowstate_callback, 10)

        self.get_logger().info('Go2 bridge ready.')
        self.get_logger().info('Publishing IMU → /go2/imu')
        self.get_logger().info('Listening for commands → /go2/cmd  (stand_up | stand_down)')

    def lowstate_callback(self, msg: LowState_):
        imu = msg.imu_state
        ros_imu = Imu()
        ros_imu.header.stamp = self.get_clock().now().to_msg()
        ros_imu.header.frame_id = 'imu_link'

        ros_imu.linear_acceleration.x = float(imu.accelerometer[0])
        ros_imu.linear_acceleration.y = float(imu.accelerometer[1])
        ros_imu.linear_acceleration.z = float(imu.accelerometer[2])

        ros_imu.angular_velocity.x = float(imu.gyroscope[0])
        ros_imu.angular_velocity.y = float(imu.gyroscope[1])
        ros_imu.angular_velocity.z = float(imu.gyroscope[2])

        # Mark covariances as unknown
        ros_imu.orientation_covariance[0] = -1.0

        self.imu_pub.publish(ros_imu)

    def cmd_callback(self, msg: String):
        cmd = msg.data.strip().lower()
        self.get_logger().info(f'Command received: {cmd}')
        if cmd == 'stand_up':
            code = self.sport.StandUp()
            self.get_logger().info(f'StandUp → code {code}')
        elif cmd == 'stand_down':
            code = self.sport.StandDown()
            self.get_logger().info(f'StandDown → code {code}')
        else:
            self.get_logger().warn(f'Unknown command: {cmd}')


def main(args=None):
    rclpy.init(args=args)
    node = Go2BridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
