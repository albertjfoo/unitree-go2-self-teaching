"""
robot.launch.py

Starts all Go2 bridge nodes with one command:
    ros2 launch go2_bridge robot.launch.py

Nodes started:
  - imu_node    → publishes IMU data to /go2/imu
  - camera_node → publishes camera feed to /go2/camera, opens display window
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='go2_bridge',
            executable='imu_node',
            name='go2_imu',
            output='screen',
        ),
        Node(
            package='go2_bridge',
            executable='camera_node',
            name='go2_camera',
            output='screen',
        ),
        Node(
            package='go2_bridge',
            executable='lidar_node',
            name='go2_lidar',
            output='screen',
        ),
    ])
