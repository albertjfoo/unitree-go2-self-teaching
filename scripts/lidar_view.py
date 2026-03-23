"""
lidar_view.py

Real-time top-down 2D lidar visualizer for the Go2-W.

Shows a live map of lidar points around the robot.
Robot is at the center, facing right (positive X).
Red zone = within 0.5m stop threshold.

Run with:
    python scripts/lidar_view.py

Press Ctrl+C or close the window to quit.
"""

import sys
import os
import time
import struct
import threading
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as patches

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from go2_connection import init_channel
from unitree_sdk2py.core.channel import ChannelSubscriber
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_

STOP_DISTANCE = 0.5   # meters — red zone radius
VIEW_RANGE    = 3.0   # meters — how far to show on the map

latest_points = np.zeros((0, 3))  # X, Y, Z
lock = threading.Lock()


def lidar_callback(msg):
    global latest_points
    data = bytes(msg.data)
    step = msg.point_step
    num = msg.width
    pts = np.frombuffer(data, dtype=np.float32).reshape(num, step // 4)
    xyz = pts[:, :3]  # X, Y, Z columns

    with lock:
        latest_points = xyz.copy()


def main():
    print("Go2-W Lidar Visualizer")
    print("======================")
    print("Robot is at center, facing right (→).")
    print("Red circle = 0.5m stop zone.\n")

    init_channel()

    sub = ChannelSubscriber('rt/utlidar/cloud', PointCloud2_)
    sub.Init(lidar_callback, 10)
    print("[go2] Lidar subscriber ready.\n")

    # Height color range (matches Go2 app style)
    Z_MIN = -0.5   # ground level
    Z_MAX =  1.5   # max height to color

    fig, ax = plt.subplots(figsize=(9, 9), facecolor='#0a0a0a')
    ax.set_facecolor('#0a0a0a')
    plt.title('Go2-W Lidar Map', color='white', fontsize=14, pad=12)

    # Grid lines
    for r in np.arange(0.5, VIEW_RANGE + 0.5, 0.5):
        c = plt.Circle((0, 0), r, color='#1a1a2e', fill=False, linewidth=0.5)
        ax.add_patch(c)
    ax.axhline(0, color='#1a1a2e', linewidth=0.5)
    ax.axvline(0, color='#1a1a2e', linewidth=0.5)

    # Distance labels
    for r in [1.0, 2.0, 3.0]:
        ax.annotate(f'{r}m', (0, r + 0.05), color='#444466', fontsize=8, ha='center')

    # Stop zone
    stop_circle = plt.Circle((0, 0), STOP_DISTANCE, color='#ff000033',
                              fill=True, linestyle='--', linewidth=1.5, edgecolor='red')
    ax.add_patch(stop_circle)
    ax.annotate(f'{STOP_DISTANCE}m\nstop', (STOP_DISTANCE + 0.05, 0),
                color='red', fontsize=8, va='center')

    # Robot body
    robot = patches.FancyBboxPatch((-0.15, -0.1), 0.3, 0.2,
                                    boxstyle='round,pad=0.02',
                                    facecolor='#4488ff', edgecolor='white', linewidth=1.5)
    ax.add_patch(robot)
    ax.annotate('→', (0.18, 0), color='white', fontsize=16, va='center')

    # Point cloud scatter — colored by height using Go2 app colormap
    scatter = ax.scatter([], [], s=3, c=[], cmap='RdYlGn_r', vmin=Z_MIN, vmax=Z_MAX, alpha=0.8)
    cbar = plt.colorbar(scatter, ax=ax, fraction=0.03, pad=0.02)
    cbar.set_label('Height (m)', color='gray')
    cbar.ax.yaxis.set_tick_params(color='gray')
    plt.setp(cbar.ax.yaxis.get_ticklabels(), color='gray')

    ax.set_xlim(-VIEW_RANGE, VIEW_RANGE)
    ax.set_ylim(-VIEW_RANGE, VIEW_RANGE)
    ax.tick_params(colors='#444466')
    ax.set_xlabel('X — forward →', color='gray')
    ax.set_ylabel('Y — left / right', color='gray')
    ax.set_aspect('equal')
    for spine in ax.spines.values():
        spine.set_edgecolor('#222222')

    plt.ion()
    plt.show()

    try:
        while plt.fignum_exists(fig.number):
            with lock:
                pts = latest_points.copy()

            if len(pts) > 0:
                scatter.set_offsets(pts[:, :2])
                scatter.set_array(pts[:, 2])  # color by Z height

            fig.canvas.draw_idle()
            fig.canvas.flush_events()
            time.sleep(0.05)

    except KeyboardInterrupt:
        pass

    plt.close()
    print("Done.")


if __name__ == '__main__':
    main()
