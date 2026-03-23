"""
lidar_map.py

Real-time persistent 3D lidar map for the Go2-W.

Accumulates point cloud scans in world coordinates as the robot moves.
Points are colored by height (green → yellow → orange → purple).

Controls:
  Mouse drag   — rotate
  Scroll       — zoom
  Ctrl+C       — quit

Run with:
    DISPLAY=:1 XDG_SESSION_TYPE=x11 python scripts/lidar_map.py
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
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseStamped_

# Map settings
Z_MIN        = -0.5    # height color range (m)
Z_MAX        =  1.5
MAX_POINTS   = 500_000 # max points before oldest are dropped
VOXEL_SIZE   = 0.05    # downsample resolution (m) — smaller = more detail

# Shared state
global_xyz    = np.zeros((0, 3))
current_pose  = {'pos': np.zeros(3), 'quat': np.array([0, 0, 0, 1.0])}
lock          = threading.Lock()


def quat_to_rotation_matrix(q):
    """Convert quaternion [x, y, z, w] to 3x3 rotation matrix."""
    x, y, z, w = q
    return np.array([
        [1 - 2*(y*y + z*z),   2*(x*y - z*w),       2*(x*z + y*w)],
        [2*(x*y + z*w),       1 - 2*(x*x + z*z),   2*(y*z - x*w)],
        [2*(x*z - y*w),       2*(y*z + x*w),       1 - 2*(x*x + y*y)],
    ])


def pose_callback(msg):
    p = msg.pose.position
    o = msg.pose.orientation
    with lock:
        current_pose['pos']  = np.array([p.x, p.y, p.z])
        current_pose['quat'] = np.array([o.x, o.y, o.z, o.w])


def cloud_callback(msg):
    global global_xyz

    data = bytes(msg.data)
    step = msg.point_step
    num  = msg.width
    pts  = np.frombuffer(data, dtype=np.float32).reshape(num, step // 4)
    xyz  = pts[:, :3].copy()

    valid = np.isfinite(xyz).all(axis=1)
    xyz = xyz[valid]

    # Transform from robot frame → world frame using current pose
    with lock:
        pos  = current_pose['pos'].copy()
        quat = current_pose['quat'].copy()

    R = quat_to_rotation_matrix(quat)
    xyz_world = (R @ xyz.T).T + pos

    with lock:
        global_xyz = np.vstack([global_xyz, xyz_world])
        if len(global_xyz) > MAX_POINTS:
            global_xyz = global_xyz[-MAX_POINTS:]


def height_to_color(z_values):
    """Green (low) → Yellow → Orange → Purple (high)."""
    t = np.clip((z_values - Z_MIN) / (Z_MAX - Z_MIN), 0, 1)
    colors = np.zeros((len(t), 3))
    colors[:, 0] = np.clip(2 * t, 0, 1)
    colors[:, 1] = np.clip(2 * (1 - t), 0, 1)
    colors[:, 2] = np.clip(2 * t - 1, 0, 1) * 0.8
    return colors


def main():
    print("Go2-W 3D Lidar Map")
    print("==================")
    print("Move the robot around to build the map.")
    print("Drag to rotate, scroll to zoom, Ctrl+C to quit.\n")

    init_channel()

    ChannelSubscriber('rt/utlidar/robot_pose', PoseStamped_).Init(pose_callback, 10)
    ChannelSubscriber('rt/utlidar/cloud', PointCloud2_).Init(cloud_callback, 10)
    print("[go2] Subscribers ready. Building map...\n")

    # Open3D setup
    pcd = o3d.geometry.PointCloud()

    vis = o3d.visualization.Visualizer()
    vis.create_window(window_name='Go2-W 3D Lidar Map', width=1280, height=800)
    vis.add_geometry(pcd)

    # World origin frame
    origin_frame = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.5)
    vis.add_geometry(origin_frame)

    # -45° correction: lidar frame is rotated -45° relative to robot pose frame
    angle_corr = -np.pi / 4
    cc, sc = np.cos(angle_corr), np.sin(angle_corr)
    R_corr = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]])

    # Robot body — box rotated to align with lidar frame
    robot_body = o3d.geometry.TriangleMesh.create_box(0.6, 0.3, 0.25)
    robot_body.translate([-0.3, -0.15, -0.05])
    robot_body.rotate(R_corr, center=[0, 0, 0])
    robot_body.paint_uniform_color([0.2, 0.5, 1.0])

    # Arrow: Z-up → X-forward, then apply -45° correction
    robot_arrow = o3d.geometry.TriangleMesh.create_arrow(
        cylinder_radius=0.04, cone_radius=0.08,
        cylinder_height=0.4, cone_height=0.15)
    robot_arrow.paint_uniform_color([1.0, 1.0, 0.0])  # yellow = forward
    angle_y = np.pi / 2
    cy, sy = np.cos(angle_y), np.sin(angle_y)
    R_y = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    robot_arrow.rotate(R_corr @ R_y, center=[0, 0, 0])
    robot_arrow.translate([0.21, -0.21, 0.1])

    vis.add_geometry(robot_body)
    vis.add_geometry(robot_arrow)

    opt = vis.get_render_option()
    opt.background_color = np.array([0.05, 0.05, 0.1])
    opt.point_size = 5.0

    # Set fixed top-down camera so the map stays still and the robot moves through it
    ctr = vis.get_view_control()
    ctr.set_zoom(0.4)
    ctr.set_front([0, 0, 1])
    ctr.set_up([0, 1, 0])
    ctr.set_lookat([0, 0, 0])

    geo_added = False
    last_pos  = np.zeros(3)
    last_quat = np.array([0, 0, 0, 1.0])

    try:
        while vis.poll_events():
            with lock:
                xyz  = global_xyz.copy()
                pos  = current_pose['pos'].copy()
                quat = current_pose['quat'].copy()

            # Update robot body and arrow pose
            R = quat_to_rotation_matrix(quat)
            T = np.eye(4)
            T[:3, :3] = R
            T[:3, 3]  = pos

            R_last = quat_to_rotation_matrix(last_quat)
            T_last = np.eye(4)
            T_last[:3, :3] = R_last
            T_last[:3, 3]  = last_pos

            T_delta = T @ np.linalg.inv(T_last)
            robot_body.transform(T_delta)
            robot_arrow.transform(T_delta)
            vis.update_geometry(robot_body)
            vis.update_geometry(robot_arrow)

            last_pos  = pos
            last_quat = quat

            if len(xyz) > 100:
                tmp = o3d.geometry.PointCloud()
                tmp.points = o3d.utility.Vector3dVector(xyz)
                tmp = tmp.voxel_down_sample(VOXEL_SIZE)
                xyz_down = np.asarray(tmp.points)

                colors = height_to_color(xyz_down[:, 2])
                pcd.points = o3d.utility.Vector3dVector(xyz_down)
                pcd.colors = o3d.utility.Vector3dVector(colors)

                if not geo_added:
                    vis.add_geometry(pcd, reset_bounding_box=False)
                    geo_added = True
                else:
                    vis.update_geometry(pcd)

            vis.update_renderer()
            time.sleep(0.1)

    except KeyboardInterrupt:
        pass

    vis.destroy_window()
    print("Done.")


if __name__ == '__main__':
    main()
