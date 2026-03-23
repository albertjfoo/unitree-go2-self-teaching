cmake_minimum_required(VERSION 3.8)
project(obstacle_avoidance)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O2)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── Dependencies ──────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)

find_package(PCL REQUIRED COMPONENTS common filters segmentation kdtree search)
find_package(pcl_conversions REQUIRED)
# Note: pcl_ros omitted — its CMake export has a broken libusb::libusb dependency
# in Jazzy. We use pcl_conversions directly for fromROSMsg/toROSMsg.

find_package(grid_map_ros REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_msgs REQUIRED)

find_package(nav2_costmap_2d REQUIRED)

# ── Common deps list (reused across targets) ───────────────────────────────────
set(COMMON_DEPS
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  geometry_msgs
  visualization_msgs
  nav_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  tf2_sensor_msgs
  message_filters
  pcl_conversions
  grid_map_ros
  grid_map_core
  grid_map_msgs
)

# ── Include dirs ──────────────────────────────────────────────────────────────
include_directories(
  include
  ${PCL_INCLUDE_DIRS}
)

# ─────────────────────────────────────────────────────────────────────────────
# 1. point_cloud_processor  (Stages 2 & 3: filter + height map)
# ─────────────────────────────────────────────────────────────────────────────
add_executable(point_cloud_processor
  src/point_cloud_processor.cpp
)
ament_target_dependencies(point_cloud_processor ${COMMON_DEPS})
target_link_libraries(point_cloud_processor ${PCL_LIBRARIES})

# ─────────────────────────────────────────────────────────────────────────────
# 2. traversability_map  (Stage 4: scoring)
# ─────────────────────────────────────────────────────────────────────────────
add_executable(traversability_map
  src/traversability_map.cpp
)
ament_target_dependencies(traversability_map ${COMMON_DEPS})
target_link_libraries(traversability_map ${PCL_LIBRARIES})

# ─────────────────────────────────────────────────────────────────────────────
# 3. obstacle_detector  (Stage 5: Euclidean clustering)
# ─────────────────────────────────────────────────────────────────────────────
add_executable(obstacle_detector
  src/obstacle_detector.cpp
)
ament_target_dependencies(obstacle_detector ${COMMON_DEPS})
target_link_libraries(obstacle_detector ${PCL_LIBRARIES})

# ─────────────────────────────────────────────────────────────────────────────
# 4. navigation_node  (Stages 6 & 7: planning + commands)
# ─────────────────────────────────────────────────────────────────────────────
add_executable(navigation_node
  src/navigation_node.cpp
)
ament_target_dependencies(navigation_node
  ${COMMON_DEPS}
  nav2_costmap_2d
)
target_link_libraries(navigation_node ${PCL_LIBRARIES})

# ── Install ───────────────────────────────────────────────────────────────────
install(TARGETS
  point_cloud_processor
  traversability_map
  obstacle_detector
  navigation_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
