#!/bin/bash
# Install all ROS Jazzy dependencies for obstacle_avoidance package
# Run: sudo bash install_deps.sh

set -e

apt-get install -y \
  ros-jazzy-pcl-ros \
  ros-jazzy-pcl-conversions \
  ros-jazzy-grid-map \
  ros-jazzy-grid-map-ros \
  ros-jazzy-grid-map-core \
  ros-jazzy-grid-map-msgs \
  ros-jazzy-grid-map-cv \
  ros-jazzy-grid-map-pcl \
  ros-jazzy-nav2-costmap-2d \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-msgs \
  ros-jazzy-nav2-navfn-planner \
  ros-jazzy-nav2-dwb-controller \
  ros-jazzy-nav2-smac-planner \
  ros-jazzy-nav2-mppi-controller \
  ros-jazzy-nav2-behaviors \
  ros-jazzy-nav2-bt-navigator \
  ros-jazzy-nav2-lifecycle-manager \
  ros-jazzy-nav2-planner \
  ros-jazzy-nav2-controller \
  ros-jazzy-tf2-sensor-msgs \
  libpcl-dev

echo "All dependencies installed."
echo ""
echo "Now build:"
echo "  source /opt/ros/jazzy/setup.bash"
echo "  cd /home/albert-foo/go2-workspace/ros2_ws"
echo "  colcon build --packages-select obstacle_avoidance --cmake-args -DCMAKE_BUILD_TYPE=Release"
