"""
lidar_3d.py

Real-time 3D point cloud visualizer for the Go2-W lidar.

Points are colored by height (Z), matching the Go2 app style:
  green = ground level, yellow = mid, red/purple = tall objects

Controls:
  Mouse drag     — rotate view
  Scroll wheel   — zoom
  Ctrl+C         — quit

Run with:
    python scripts/lidar_3d.py
"""

import sys
import os
import time
import threading
import numpy as np
import open3d as o3d

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from go2_connection import init_channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_

# Height color range
Z_MIN = -0.5
Z_MAX =  1.5

latest_xyz = np.zeros((1, 3))
lock = threading.Lock()


def height_to_color(z_values):
    """Map Z height to RGB color: green (low) → yellow → orange → purple (high)."""
    t = np.clip((z_values - Z_MIN) / (Z_MAX - Z_MIN), 0, 1)
    # Green → Yellow → Orange → Red → Purple
    colors = np.zeros((len(t), 3))
    colors[:, 0] = np.clip(2 * t, 0, 1)           # R increases
    colors[:, 1] = np.clip(2 * (1 - t), 0, 1)     # G decreases
    colors[:, 2] = np.clip(2 * t - 1, 0, 1) * 0.8 # B for purple at top
    return colors


def lidar_callback(msg):
    global latest_xyz
    data = bytes(msg.data)
    step = msg.point_step
    num = msg.width
    pts = np.frombuffer(data, dtype=np.float32).reshape(num, step // 4)
    xyz = pts[:, :3].copy()

    with lock:
        latest_xyz = xyz


def main():
    print("Go2-W 3D Lidar Visualizer")
    print("=========================")
    print("Drag to rotate, scroll to zoom, Ctrl+C to quit.\n")

    init_channel()

    sub = ChannelSubscriber('rt/utlidar/cloud', PointCloud2_)
    sub.Init(lidar_callback, 10)
    print("[go2] Lidar subscriber ready.")

    # Create Open3D point cloud and visualizer
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(latest_xyz)

    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name='Go2-W 3D Lidar', width=1024, height=768)
    vis.add_geometry(pcd)

    # Add robot body as a small box at origin
    robot_box = o3d.geometry.TriangleMesh.create_box(0.6, 0.3, 0.2)
    robot_box.translate([-0.3, -0.15, -0.1])
    robot_box.paint_uniform_color([0.2, 0.4, 1.0])
    vis.add_geometry(robot_box)

    # Coordinate frame at origin
    frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.5)
    vis.add_geometry(frame)

    # Render settings
    opt = vis.get_render_option()
    opt.background_color = np.array([0.05, 0.05, 0.1])
    opt.point_size = 2.0

    print("Window open. Showing live 3D point cloud...\n")

    try:
        while vis.poll_events():
            with lock:
                xyz = latest_xyz.copy()

            if len(xyz) > 0:
                colors = height_to_color(xyz[:, 2])
                pcd.points = o3d.utility.Vector3dVector(xyz)
                pcd.colors = o3d.utility.Vector3dVector(colors)
                vis.update_geometry(pcd)

            vis.update_renderer()
            time.sleep(0.05)

    except KeyboardInterrupt:
        pass

    vis.destroy_window()
    print("Done.")


if __name__ == '__main__':
    main()
