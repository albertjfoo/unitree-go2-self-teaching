"""
obstacle_avoidance.launch.py

Launches the full obstacle avoidance pipeline:
  1. point_cloud_processor  (Stages 2 & 3)
  2. traversability_map     (Stage 4)
  3. obstacle_detector      (Stage 5)
  4. navigation_node        (Stages 6 & 7)

Optionally:
  - Nav2 bringup (global + local planners)
  - Rviz2 with pre-configured display

Usage:
  ros2 launch obstacle_avoidance obstacle_avoidance.launch.py

  # With Nav2:
  ros2 launch obstacle_avoidance obstacle_avoidance.launch.py launch_nav2:=true

  # With Rviz:
  ros2 launch obstacle_avoidance obstacle_avoidance.launch.py launch_rviz:=true
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                             IncludeLaunchDescription, LogInfo)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, LifecycleNode


def generate_launch_description():
    pkg = get_package_share_directory('obstacle_avoidance')
    nav2_pkg = get_package_share_directory('nav2_bringup')

    # ── Launch arguments ─────────────────────────────────────────────────────
    launch_nav2 = LaunchConfiguration('launch_nav2')
    launch_rviz = LaunchConfiguration('launch_rviz')
    lidar_topic = LaunchConfiguration('lidar_topic')
    imu_topic   = LaunchConfiguration('imu_topic')
    use_sim_time = LaunchConfiguration('use_sim_time')

    declare_args = [
        DeclareLaunchArgument('launch_nav2',  default_value='false',
                              description='Launch Nav2 stack'),
        DeclareLaunchArgument('launch_rviz',  default_value='false',
                              description='Launch Rviz2'),
        DeclareLaunchArgument('lidar_topic',  default_value='/livox/lidar',
                              description='LiDAR PointCloud2 topic'),
        DeclareLaunchArgument('imu_topic',    default_value='/imu/data',
                              description='IMU topic'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use simulation time'),
    ]

    # ── Node parameters ───────────────────────────────────────────────────────
    pcp_params = {
        'lidar_topic':      lidar_topic,
        'imu_topic':        imu_topic,
        'output_frame':     'odom',
        'robot_frame':      'base_link',
        'voxel_leaf_size':  0.05,
        'ransac_max_iter':  100,
        'ransac_dist_thresh': 0.05,
        'ransac_min_inliers': 200,
        'map_resolution':   0.05,
        'map_size_x':       6.0,
        'map_size_y':       6.0,
        'slope_ok_deg':     20.0,
        'slope_bad_deg':    40.0,
        'step_ok_m':        0.10,
        'step_bad_m':       0.25,
        'rough_ok_m2':      0.01,
        'rough_bad_m2':     0.05,
        'obstacle_thresh':  0.30,
        'use_sim_time':     use_sim_time,
    }

    tmap_params = {
        'input_gridmap_topic': '/point_cloud_processor/grid_map',
        'robot_radius':        0.35,
        'obstacle_threshold':  0.30,
        'publish_markers':     True,
        'use_sim_time':        use_sim_time,
    }

    od_params = {
        'filtered_cloud_topic': '/point_cloud_processor/filtered_cloud',
        'cluster_tolerance':    0.10,
        'min_cluster_size':     10,
        'max_cluster_size':     5000,
        'min_obstacle_height':  0.05,
        'marker_lifetime_s':    0.30,
        'use_sim_time':         use_sim_time,
    }

    nav_params = {
        'occupancy_topic':           '/traversability_map/occupancy_inflated',
        'traversability_topic':      '/traversability_map/traversability_map',
        'cmd_vel_input_topic':       '/cmd_vel',
        'cmd_vel_output_topic':      '/go2/cmd_vel',
        'forward_safe_dist':         0.50,
        'foothold_min_trav':         0.60,
        'max_vx':                    0.50,
        'max_vy':                    0.30,
        'max_vyaw':                  0.80,
        'publish_foothold_markers':  True,
        'use_sim_time':              use_sim_time,
    }

    # ── Nodes ──────────────────────────────────────────────────────────────────
    point_cloud_processor = Node(
        package='obstacle_avoidance',
        executable='point_cloud_processor',
        name='point_cloud_processor',
        output='screen',
        parameters=[pcp_params],
        remappings=[
            ('~/filtered_cloud',       '/point_cloud_processor/filtered_cloud'),
            ('~/ground_cloud',         '/point_cloud_processor/ground_cloud'),
            ('~/height_colored_cloud', '/point_cloud_processor/height_colored_cloud'),
            ('~/grid_map',             '/point_cloud_processor/grid_map'),
            ('~/occupancy_grid',       '/point_cloud_processor/occupancy_grid'),
        ],
    )

    traversability_map = Node(
        package='obstacle_avoidance',
        executable='traversability_map',
        name='traversability_map',
        output='screen',
        parameters=[tmap_params],
        remappings=[
            ('~/traversability_map',   '/traversability_map/traversability_map'),
            ('~/occupancy_inflated',   '/traversability_map/occupancy_inflated'),
            ('~/traversability_markers', '/traversability_map/traversability_markers'),
        ],
    )

    obstacle_detector = Node(
        package='obstacle_avoidance',
        executable='obstacle_detector',
        name='obstacle_detector',
        output='screen',
        parameters=[od_params],
        remappings=[
            ('~/obstacle_bboxes',   '/obstacle_detector/obstacle_bboxes'),
            ('~/obstacle_clusters', '/obstacle_detector/obstacle_clusters'),
            ('~/obstacle_centroids','/obstacle_detector/obstacle_centroids'),
        ],
    )

    navigation_node = Node(
        package='obstacle_avoidance',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[nav_params],
        remappings=[
            ('~/safety_stop_active', '/navigation/safety_stop_active'),
            ('~/foothold_markers',   '/navigation/foothold_markers'),
            ('~/costmap',            '/navigation/costmap'),
        ],
    )

    # ── Optional Nav2 ─────────────────────────────────────────────────────────
    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file':  os.path.join(pkg, 'config', 'nav2_params.yaml'),
            'map_subscribe_transient_local': 'true',
        }.items(),
        condition=IfCondition(launch_nav2),
    )

    # ── Optional Rviz2 ────────────────────────────────────────────────────────
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(launch_rviz),
    )

    return LaunchDescription(
        declare_args + [
            LogInfo(msg="Starting obstacle_avoidance pipeline..."),
            point_cloud_processor,
            traversability_map,
            obstacle_detector,
            navigation_node,
            nav2_bringup,
            rviz_node,
        ]
    )
