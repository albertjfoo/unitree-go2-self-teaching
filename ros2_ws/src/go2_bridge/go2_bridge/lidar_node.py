"""
lidar_node.py

ROS2 node: bridges Go2 lidar to ROS2 topics.

Publishes:
  /go2/lidar  (sensor_msgs/PointCloud2) — raw point cloud
  /go2/pose   (geometry_msgs/PoseStamped) — robot pose in world frame

Run via launch file:
    ros2 launch go2_bridge robot.launch.py
"""

import sys
import os

sys.path.insert(0, os.path.expanduser('~/go2-workspace/src'))

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header
import numpy as np

from go2_connection import init_channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_ as Go2PointCloud2
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseStamped_ as Go2PoseStamped


class LidarNode(Node):

    def __init__(self):
        super().__init__('go2_lidar')

        self.lidar_pub = self.create_publisher(PointCloud2, '/go2/lidar', 10)
        self.pose_pub  = self.create_publisher(PoseStamped, '/go2/pose', 10)

        self.get_logger().info('Initializing Go2 lidar bridge...')
        init_channel()

        ChannelSubscriber('rt/utlidar/cloud', Go2PointCloud2).Init(self.lidar_callback, 10)
        ChannelSubscriber('rt/utlidar/robot_pose', Go2PoseStamped).Init(self.pose_callback, 10)

        self.get_logger().info('Lidar node ready.')
        self.get_logger().info('Publishing: /go2/lidar  /go2/pose')

    def lidar_callback(self, msg):
        ros_msg = PointCloud2()
        ros_msg.header = Header()
        ros_msg.header.stamp = self.get_clock().now().to_msg()
        ros_msg.header.frame_id = 'odom'

        ros_msg.height     = msg.height
        ros_msg.width      = msg.width
        ros_msg.point_step = msg.point_step
        ros_msg.row_step   = msg.row_step
        ros_msg.is_dense   = msg.is_dense
        ros_msg.data       = bytes(msg.data)

        # Copy field definitions
        for f in msg.fields:
            field = PointField()
            field.name     = f.name
            field.offset   = f.offset
            field.datatype = f.datatype
            field.count    = f.count
            ros_msg.fields.append(field)

        self.lidar_pub.publish(ros_msg)

    def pose_callback(self, msg):
        ros_msg = PoseStamped()
        ros_msg.header.stamp    = self.get_clock().now().to_msg()
        ros_msg.header.frame_id = 'odom'

        ros_msg.pose.position.x = msg.pose.position.x
        ros_msg.pose.position.y = msg.pose.position.y
        ros_msg.pose.position.z = msg.pose.position.z

        ros_msg.pose.orientation.x = msg.pose.orientation.x
        ros_msg.pose.orientation.y = msg.pose.orientation.y
        ros_msg.pose.orientation.z = msg.pose.orientation.z
        ros_msg.pose.orientation.w = msg.pose.orientation.w

        self.pose_pub.publish(ros_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
