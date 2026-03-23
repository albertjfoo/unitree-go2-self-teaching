/**
 * point_cloud_processor.cpp
 *
 * Stage 2 — Point Cloud Preprocessing
 *   1. Voxel downsampling (pcl::VoxelGrid, 0.05 m leaf)
 *   2. Deskewing via IMU integration (simple linear interpolation)
 *   3. Ground plane removal via RANSAC (pcl::SACSegmentation)
 *
 * Stage 3 — 2.5D Height Map
 *   - grid_map with 0.05 m resolution, 6×6 m window centred on robot
 *   - Layers: min_z, max_z, height, slope, roughness, point_count
 *   - Publishes coloured PointCloud2 for Rviz (green→yellow→red)
 *   - Publishes nav_msgs/OccupancyGrid for Nav2
 *   - Publishes grid_map_msgs/GridMap for downstream nodes
 */

#include <chrono>
#include <deque>
#include <memory>
#include <string>
#include <vector>
#include <cmath>
#include <algorithm>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "std_msgs/msg/header.hpp"

#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs/tf2_sensor_msgs.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/common/common.h>

#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>

#include "obstacle_avoidance/traversability_map.hpp"

using namespace std::chrono_literals;
using PointT   = pcl::PointXYZI;
using CloudT   = pcl::PointCloud<PointT>;
using LifecycleNode = rclcpp_lifecycle::LifecycleNode;
using CallbackReturn  = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace obstacle_avoidance
{

// ─────────────────────────────────────────────────────────────────────────────
// IMU buffer entry
// ─────────────────────────────────────────────────────────────────────────────
struct ImuSample
{
  rclcpp::Time stamp;
  double ax, ay, az;   // linear acceleration (world frame if available)
  double wx, wy, wz;   // angular velocity
};

// ─────────────────────────────────────────────────────────────────────────────
// PointCloudProcessor — Lifecycle node
// ─────────────────────────────────────────────────────────────────────────────
class PointCloudProcessor : public LifecycleNode
{
public:
  explicit PointCloudProcessor(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions{})
  : LifecycleNode("point_cloud_processor", opts)
  {
    // Declare all parameters with defaults
    declare_parameter("lidar_topic",      "/livox/lidar");
    declare_parameter("imu_topic",        "/imu/data");
    declare_parameter("output_frame",     "odom");
    declare_parameter("robot_frame",      "base_link");

    // Voxel filter
    declare_parameter("voxel_leaf_size",  0.05);

    // RANSAC ground removal
    declare_parameter("ransac_max_iter",       100);
    declare_parameter("ransac_dist_thresh",    0.05);
    declare_parameter("ransac_min_inliers",    200);

    // Height map
    declare_parameter("map_resolution",  0.05);
    declare_parameter("map_size_x",      6.0);
    declare_parameter("map_size_y",      6.0);

    // Traversability (passed to scorer)
    declare_parameter("slope_ok_deg",    20.0);
    declare_parameter("slope_bad_deg",   40.0);
    declare_parameter("step_ok_m",       0.10);
    declare_parameter("step_bad_m",      0.25);
    declare_parameter("rough_ok_m2",     0.01);
    declare_parameter("rough_bad_m2",    0.05);
    declare_parameter("obstacle_thresh", 0.3);
  }

  // ── Lifecycle callbacks ─────────────────────────────────────────────────
  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    load_params();

    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Subscribers
    lidar_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      lidar_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) { lidar_cb(msg); });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::Imu::SharedPtr msg) { imu_cb(msg); });

    // Publishers (created here, activated in on_activate)
    filtered_pub_   = create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/filtered_cloud", rclcpp::SensorDataQoS());
    ground_pub_     = create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/ground_cloud", rclcpp::SensorDataQoS());
    colored_pub_    = create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/height_colored_cloud", rclcpp::SensorDataQoS());
    gridmap_pub_    = create_publisher<grid_map_msgs::msg::GridMap>(
      "~/grid_map", rclcpp::QoS(1).transient_local());
    occupancy_pub_  = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "~/occupancy_grid", rclcpp::QoS(1).transient_local());

    RCLCPP_INFO(get_logger(), "Configured — listening on %s", lidar_topic_.c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    filtered_pub_->on_activate();
    ground_pub_->on_activate();
    colored_pub_->on_activate();
    gridmap_pub_->on_activate();
    occupancy_pub_->on_activate();
    RCLCPP_INFO(get_logger(), "Activated");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    filtered_pub_->on_deactivate();
    ground_pub_->on_deactivate();
    colored_pub_->on_deactivate();
    gridmap_pub_->on_deactivate();
    occupancy_pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    lidar_sub_.reset();
    imu_sub_.reset();
    tf_listener_.reset();
    tf_buffer_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    return CallbackReturn::SUCCESS;
  }

private:
  // ── Parameters ───────────────────────────────────────────────────────────
  void load_params()
  {
    lidar_topic_      = get_parameter("lidar_topic").as_string();
    imu_topic_        = get_parameter("imu_topic").as_string();
    output_frame_     = get_parameter("output_frame").as_string();
    robot_frame_      = get_parameter("robot_frame").as_string();
    voxel_leaf_       = get_parameter("voxel_leaf_size").as_double();
    ransac_max_iter_  = get_parameter("ransac_max_iter").as_int();
    ransac_dist_      = get_parameter("ransac_dist_thresh").as_double();
    ransac_min_in_    = get_parameter("ransac_min_inliers").as_int();
    map_res_          = get_parameter("map_resolution").as_double();
    map_size_x_       = get_parameter("map_size_x").as_double();
    map_size_y_       = get_parameter("map_size_y").as_double();

    trav_cfg_.slope_ok_deg        = get_parameter("slope_ok_deg").as_double();
    trav_cfg_.slope_bad_deg       = get_parameter("slope_bad_deg").as_double();
    trav_cfg_.step_ok_m           = get_parameter("step_ok_m").as_double();
    trav_cfg_.step_bad_m          = get_parameter("step_bad_m").as_double();
    trav_cfg_.rough_ok_m2         = get_parameter("rough_ok_m2").as_double();
    trav_cfg_.rough_bad_m2        = get_parameter("rough_bad_m2").as_double();
    trav_cfg_.obstacle_threshold  = get_parameter("obstacle_thresh").as_double();
  }

  // ── IMU callback — buffer samples for deskewing ──────────────────────────
  void imu_cb(const sensor_msgs::msg::Imu::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(imu_mutex_);
    ImuSample s;
    s.stamp = rclcpp::Time(msg->header.stamp);
    s.ax = msg->linear_acceleration.x;
    s.ay = msg->linear_acceleration.y;
    s.az = msg->linear_acceleration.z;
    s.wx = msg->angular_velocity.x;
    s.wy = msg->angular_velocity.y;
    s.wz = msg->angular_velocity.z;
    imu_buf_.push_back(s);
    // Keep ~0.5 s of history
    while (imu_buf_.size() > 500) imu_buf_.pop_front();
  }

  // ── LiDAR callback — main pipeline ───────────────────────────────────────
  void lidar_cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    rclcpp::Time scan_time(msg->header.stamp);

    // ── Convert ROS→PCL ──────────────────────────────────────────────────
    CloudT::Ptr raw(new CloudT);
    pcl::fromROSMsg(*msg, *raw);

    if (raw->empty()) return;

    // ── Stage 2a: Voxel downsampling ─────────────────────────────────────
    CloudT::Ptr downsampled = voxel_filter(raw);
    RCLCPP_DEBUG(get_logger(), "Voxel: %zu → %zu pts",
                 raw->size(), downsampled->size());

    // ── Stage 2b: Deskewing via IMU ──────────────────────────────────────
    CloudT::Ptr deskewed = deskew(downsampled, scan_time);

    // ── Transform to output frame ─────────────────────────────────────────
    CloudT::Ptr in_odom = transform_to_frame(deskewed, msg->header.frame_id,
                                             output_frame_, scan_time);
    if (!in_odom) return;

    // ── Stage 2c: RANSAC ground removal ───────────────────────────────────
    CloudT::Ptr ground(new CloudT);
    CloudT::Ptr obstacles(new CloudT);
    Eigen::Vector4f ground_plane;
    remove_ground(in_odom, ground, obstacles, ground_plane);

    RCLCPP_DEBUG(get_logger(), "Ground: %zu pts | Obstacles: %zu pts",
                 ground->size(), obstacles->size());

    // Publish filtered (non-ground) cloud for downstream nodes
    if (filtered_pub_->is_activated()) {
      auto out = cloud_to_msg(obstacles, output_frame_, scan_time);
      filtered_pub_->publish(out);
    }
    if (ground_pub_->is_activated()) {
      auto out = cloud_to_msg(ground, output_frame_, scan_time);
      ground_pub_->publish(out);
    }

    // ── Stage 3: Build 2.5D height map ───────────────────────────────────
    // Get robot position in odom frame to centre the map
    auto robot_pos = get_robot_position(scan_time);
    build_height_map(in_odom, robot_pos, scan_time);
  }

  // ── Voxel downsampling ────────────────────────────────────────────────────
  CloudT::Ptr voxel_filter(const CloudT::ConstPtr & in)
  {
    CloudT::Ptr out(new CloudT);
    pcl::VoxelGrid<PointT> vg;
    vg.setInputCloud(in);
    vg.setLeafSize(
      static_cast<float>(voxel_leaf_),
      static_cast<float>(voxel_leaf_),
      static_cast<float>(voxel_leaf_));
    vg.filter(*out);
    return out;
  }

  // ── Deskewing: compensate for angular velocity during scan ────────────────
  //   Simple approach: linearly interpolate rotation from IMU buffer.
  //   FAST-LIO2 does this internally; this is the standalone fallback.
  CloudT::Ptr deskew(const CloudT::ConstPtr & in, const rclcpp::Time & scan_end)
  {
    std::lock_guard<std::mutex> lk(imu_mutex_);

    if (imu_buf_.empty() || in->empty()) return std::make_shared<CloudT>(*in);

    // Estimate scan duration from typical LiDAR frequency (~10 Hz for Mid-360)
    const double scan_duration_s = 0.1;
    rclcpp::Time scan_start = scan_end - rclcpp::Duration::from_seconds(scan_duration_s);

    // Find IMU samples bracketing the scan window
    // Compute mean angular velocity over that window
    double wx = 0, wy = 0, wz = 0;
    int count = 0;
    for (const auto & s : imu_buf_) {
      if (s.stamp >= scan_start && s.stamp <= scan_end) {
        wx += s.wx; wy += s.wy; wz += s.wz;
        ++count;
      }
    }
    if (count == 0) return std::make_shared<CloudT>(*in);
    wx /= count; wy /= count; wz /= count;

    CloudT::Ptr out(new CloudT);
    out->reserve(in->size());

    // For each point, assume linear time distribution across scan window
    // and apply a proportional rotation correction.
    const float N = static_cast<float>(in->size());
    for (std::size_t i = 0; i < in->size(); ++i) {
      const PointT & p = (*in)[i];
      float t = static_cast<float>(i) / N * static_cast<float>(scan_duration_s);

      // Rotation angle increments over time t
      float droll  = static_cast<float>(wx) * t;
      float dpitch = static_cast<float>(wy) * t;
      float dyaw   = static_cast<float>(wz) * t;

      // Small-angle rotation matrix (Rz * Ry * Rx)
      float cr = std::cos(droll),  sr = std::sin(droll);
      float cp = std::cos(dpitch), sp = std::sin(dpitch);
      float cy = std::cos(dyaw),   sy = std::sin(dyaw);

      // Full rotation matrix R = Rz(dyaw)*Ry(dpitch)*Rx(droll)
      float r00 = cy*cp, r01 = cy*sp*sr - sy*cr, r02 = cy*sp*cr + sy*sr;
      float r10 = sy*cp, r11 = sy*sp*sr + cy*cr, r12 = sy*sp*cr - cy*sr;
      float r20 = -sp,   r21 = cp*sr,             r22 = cp*cr;

      PointT q;
      q.x = r00*p.x + r01*p.y + r02*p.z;
      q.y = r10*p.x + r11*p.y + r12*p.z;
      q.z = r20*p.x + r21*p.y + r22*p.z;
      q.intensity = p.intensity;
      out->push_back(q);
    }

    out->header = in->header;
    return out;
  }

  // ── RANSAC ground plane removal ──────────────────────────────────────────
  void remove_ground(
    const CloudT::ConstPtr & in,
    CloudT::Ptr & ground_out,
    CloudT::Ptr & obstacle_out,
    Eigen::Vector4f & plane_coeffs)
  {
    pcl::SACSegmentation<PointT> seg;
    seg.setOptimizeCoefficients(true);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(ransac_max_iter_);
    seg.setDistanceThreshold(ransac_dist_);
    seg.setInputCloud(in);

    pcl::ModelCoefficients::Ptr coeffs(new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    seg.segment(*inliers, *coeffs);

    if (static_cast<int>(inliers->indices.size()) < ransac_min_in_) {
      // No convincing ground plane found — treat everything as obstacles
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "RANSAC: only %zu ground inliers (min %d) — skipping removal",
        inliers->indices.size(), ransac_min_in_);
      ground_out   = std::make_shared<CloudT>();
      obstacle_out = std::make_shared<CloudT>(*in);
      plane_coeffs = Eigen::Vector4f::Zero();
      return;
    }

    plane_coeffs = Eigen::Vector4f(
      coeffs->values[0], coeffs->values[1],
      coeffs->values[2], coeffs->values[3]);

    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud(in);
    extract.setIndices(inliers);

    extract.setNegative(false);
    extract.filter(*ground_out);

    extract.setNegative(true);
    extract.filter(*obstacle_out);

    RCLCPP_DEBUG(get_logger(),
      "Ground plane: [%.3f %.3f %.3f %.3f] | inliers=%zu",
      plane_coeffs[0], plane_coeffs[1], plane_coeffs[2], plane_coeffs[3],
      inliers->indices.size());
  }

  // ── TF transform helper ───────────────────────────────────────────────────
  CloudT::Ptr transform_to_frame(
    const CloudT::ConstPtr & cloud,
    const std::string & from_frame,
    const std::string & to_frame,
    const rclcpp::Time & stamp)
  {
    if (from_frame == to_frame) return std::make_shared<CloudT>(*cloud);

    sensor_msgs::msg::PointCloud2 in_msg, out_msg;
    pcl::toROSMsg(*cloud, in_msg);
    in_msg.header.frame_id = from_frame;
    in_msg.header.stamp    = stamp;

    try {
      auto tf = tf_buffer_->lookupTransform(
        to_frame, from_frame, stamp, 100ms);
      tf2::doTransform(in_msg, out_msg, tf);
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "TF lookup failed (%s→%s): %s", from_frame.c_str(), to_frame.c_str(), e.what());
      return nullptr;
    }

    CloudT::Ptr out(new CloudT);
    pcl::fromROSMsg(out_msg, *out);
    return out;
  }

  // ── Get robot XY position in odom frame ───────────────────────────────────
  std::pair<double,double> get_robot_position(const rclcpp::Time & stamp)
  {
    try {
      auto tf = tf_buffer_->lookupTransform(
        output_frame_, robot_frame_, stamp, 100ms);
      return {tf.transform.translation.x, tf.transform.translation.y};
    } catch (...) {
      return {0.0, 0.0};  // default to origin if TF unavailable
    }
  }

  // ── Stage 3: 2.5D Height Map ──────────────────────────────────────────────
  void build_height_map(
    const CloudT::ConstPtr & cloud,
    const std::pair<double,double> & robot_xy,
    const rclcpp::Time & stamp)
  {
    // Initialise or re-centre map
    grid_map::GridMap map;
    map.setFrameId(output_frame_);
    map.setGeometry(
      grid_map::Length(map_size_x_, map_size_y_),
      map_res_,
      grid_map::Position(robot_xy.first, robot_xy.second));

    map.add(layers::MIN_Z,      std::numeric_limits<float>::infinity());
    map.add(layers::MAX_Z,     -std::numeric_limits<float>::infinity());
    map.add(layers::POINT_COUNT, 0.0f);

    // ── Accumulate per-cell statistics ────────────────────────────────────
    // We do two passes: first min/max, then variance (roughness)
    // Accumulate sum and sum² for variance computation
    map.add("sum_z",  0.0f);
    map.add("sum_z2", 0.0f);

    for (const auto & p : cloud->points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;

      grid_map::Position pos(p.x, p.y);
      grid_map::Index idx;
      if (!map.getIndex(pos, idx)) continue;

      float & mn  = map.at(layers::MIN_Z,      idx);
      float & mx  = map.at(layers::MAX_Z,      idx);
      float & cnt = map.at(layers::POINT_COUNT, idx);
      float & sz  = map.at("sum_z",  idx);
      float & sz2 = map.at("sum_z2", idx);

      if (!std::isfinite(mn) || p.z < mn) mn = p.z;
      if (!std::isfinite(mx) || p.z > mx) mx = p.z;
      sz  += p.z;
      sz2 += p.z * p.z;
      cnt += 1.0f;
    }

    // ── Compute derived layers ────────────────────────────────────────────
    map.add(layers::HEIGHT,   std::numeric_limits<float>::quiet_NaN());
    map.add(layers::ROUGHNESS, std::numeric_limits<float>::quiet_NaN());
    map.add(layers::SLOPE,    std::numeric_limits<float>::quiet_NaN());

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index idx(*it);

      float cnt = map.at(layers::POINT_COUNT, idx);
      if (cnt < 2.0f) continue;

      float mn  = map.at(layers::MIN_Z, idx);
      float mx  = map.at(layers::MAX_Z, idx);
      float sz  = map.at("sum_z",  idx);
      float sz2 = map.at("sum_z2", idx);

      float step = mx - mn;
      float mean = sz / cnt;
      float var  = std::max(0.0f, sz2 / cnt - mean * mean);

      map.at(layers::HEIGHT,    idx) = step;
      map.at(layers::ROUGHNESS, idx) = var;
    }

    // Slope: estimate from finite differences of the height field
    compute_slope(map);

    // Remove temporaries
    map.erase("sum_z");
    map.erase("sum_z2");

    // ── Stage 4 traversability scoring ───────────────────────────────────
    score_traversability(map, trav_cfg_);

    // ── Publish ───────────────────────────────────────────────────────────
    rclcpp::Time ros_stamp = stamp;

    if (gridmap_pub_->is_activated()) {
      auto gm_msg = grid_map::GridMapRosConverter::toMessage(map);
      gm_msg->header.stamp    = ros_stamp;
      gm_msg->header.frame_id = output_frame_;
      gridmap_pub_->publish(std::move(gm_msg));
    }

    if (colored_pub_->is_activated()) {
      colored_pub_->publish(build_colored_cloud(map, stamp));
    }

    if (occupancy_pub_->is_activated()) {
      occupancy_pub_->publish(build_occupancy_grid(map, stamp));
    }
  }

  // ── Slope estimation from height finite differences ───────────────────────
  void compute_slope(grid_map::GridMap & map)
  {
    // We use the MAX_Z layer as a proxy for terrain height.
    // slope = max( |dZ/dx|, |dZ/dy| ) converted to degrees.
    const double inv_2res = 1.0 / (2.0 * map_res_);

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index idx(*it);

      // 4-neighbour finite differences
      grid_map::Index idx_xp(idx[0] - 1, idx[1]);  // +x neighbour
      grid_map::Index idx_xn(idx[0] + 1, idx[1]);  // -x neighbour
      grid_map::Index idx_yp(idx[0], idx[1] + 1);  // +y neighbour
      grid_map::Index idx_yn(idx[0], idx[1] - 1);  // -y neighbour

      auto valid = [&](const grid_map::Index & i) {
        return map.isValid(i, layers::MAX_Z);
      };

      if (!valid(idx)) continue;

      double dzdx = 0, dzdy = 0;
      bool   has_x = false, has_y = false;

      if (valid(idx_xp) && valid(idx_xn)) {
        dzdx  = (map.at(layers::MAX_Z, idx_xp) - map.at(layers::MAX_Z, idx_xn)) * inv_2res;
        has_x = true;
      }
      if (valid(idx_yp) && valid(idx_yn)) {
        dzdy  = (map.at(layers::MAX_Z, idx_yp) - map.at(layers::MAX_Z, idx_yn)) * inv_2res;
        has_y = true;
      }
      if (!has_x && !has_y) continue;

      double gradient = std::sqrt(dzdx*dzdx + dzdy*dzdy);
      map.at(layers::SLOPE, idx) = static_cast<float>(
        std::atan(gradient) * 180.0 / M_PI);
    }
  }

  // ── Build colour-coded PointCloud2 (green→yellow→red by height) ───────────
  sensor_msgs::msg::PointCloud2 build_colored_cloud(
    const grid_map::GridMap & map,
    const rclcpp::Time & stamp)
  {
    // Use XYZRGB
    struct PointXYZRGB {
      float x, y, z;
      uint8_t r, g, b;
      uint8_t pad;
    };
    std::vector<PointXYZRGB> pts;
    pts.reserve(map.getSize().prod());

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index idx(*it);

      if (!map.isValid(idx, layers::HEIGHT)) continue;

      grid_map::Position pos;
      map.getPosition(idx, pos);

      float h    = map.at(layers::HEIGHT, idx);
      float maxz = map.at(layers::MAX_Z,  idx);

      // Colour: green (h≈0) → yellow (h=0.1) → orange (h=0.2) → red (h≥0.25)
      uint8_t r, g, b;
      height_to_rgb(h, r, g, b);

      PointXYZRGB p;
      p.x = static_cast<float>(pos.x());
      p.y = static_cast<float>(pos.y());
      p.z = std::isfinite(maxz) ? maxz : 0.0f;
      p.r = r; p.g = g; p.b = b;
      pts.push_back(p);
    }

    sensor_msgs::msg::PointCloud2 out;
    out.header.stamp    = stamp;
    out.header.frame_id = output_frame_;
    out.height          = 1;
    out.width           = static_cast<uint32_t>(pts.size());
    out.is_dense        = false;
    out.point_step      = sizeof(PointXYZRGB);
    out.row_step        = out.point_step * out.width;

    // Fields
    auto add_field = [&](const std::string & name, uint32_t offset,
                         uint8_t datatype, uint32_t count)
    {
      sensor_msgs::msg::PointField f;
      f.name     = name;
      f.offset   = offset;
      f.datatype = datatype;
      f.count    = count;
      out.fields.push_back(f);
    };
    add_field("x", 0,  sensor_msgs::msg::PointField::FLOAT32, 1);
    add_field("y", 4,  sensor_msgs::msg::PointField::FLOAT32, 1);
    add_field("z", 8,  sensor_msgs::msg::PointField::FLOAT32, 1);
    add_field("r", 12, sensor_msgs::msg::PointField::UINT8,   1);
    add_field("g", 13, sensor_msgs::msg::PointField::UINT8,   1);
    add_field("b", 14, sensor_msgs::msg::PointField::UINT8,   1);

    out.data.resize(pts.size() * sizeof(PointXYZRGB));
    std::memcpy(out.data.data(), pts.data(), out.data.size());

    return out;
  }

  // ── Height → RGB (matching Unitree-style colourmap) ───────────────────────
  static void height_to_rgb(float h, uint8_t & r, uint8_t & g, uint8_t & b)
  {
    // Normalise to [0, 1] where 0 = floor, 1 = max obstacle height (0.5 m)
    float t = std::min(1.0f, std::max(0.0f, h / 0.5f));

    if (t < 0.25f) {
      // green → yellow
      float f = t / 0.25f;
      r = static_cast<uint8_t>(f * 255);
      g = 255;
      b = 0;
    } else if (t < 0.5f) {
      // yellow → orange
      float f = (t - 0.25f) / 0.25f;
      r = 255;
      g = static_cast<uint8_t>((1.0f - f * 0.5f) * 255);
      b = 0;
    } else if (t < 0.75f) {
      // orange → red
      float f = (t - 0.5f) / 0.25f;
      r = 255;
      g = static_cast<uint8_t>((0.5f - f * 0.5f) * 255);
      b = 0;
    } else {
      // deep red
      r = 220; g = 0; b = 0;
    }
  }

  // ── Build OccupancyGrid from traversability ───────────────────────────────
  nav_msgs::msg::OccupancyGrid build_occupancy_grid(
    const grid_map::GridMap & map,
    const rclcpp::Time & stamp)
  {
    nav_msgs::msg::OccupancyGrid og;
    og.header.stamp    = stamp;
    og.header.frame_id = output_frame_;

    const auto & size = map.getSize();
    og.info.resolution      = static_cast<float>(map_res_);
    og.info.width           = static_cast<uint32_t>(size(0));
    og.info.height          = static_cast<uint32_t>(size(1));

    // OccupancyGrid origin = bottom-left corner
    grid_map::Position origin_pos = map.getPosition() -
      0.5 * grid_map::Position(map_size_x_, map_size_y_);
    og.info.origin.position.x = origin_pos.x();
    og.info.origin.position.y = origin_pos.y();
    og.info.origin.position.z = 0.0;
    og.info.origin.orientation.w = 1.0;

    og.data.resize(size(0) * size(1), -1);  // -1 = unknown

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index idx(*it);

      if (!map.isValid(idx, layers::TRAVERSABILITY)) continue;

      float trav = map.at(layers::TRAVERSABILITY, idx);

      // Convert to ROS OccupancyGrid: 0=free, 100=occupied
      int8_t cell;
      if (trav >= trav_cfg_.obstacle_threshold) {
        cell = static_cast<int8_t>((1.0f - trav) * 100.0f);
      } else {
        cell = 100;  // obstacle
      }

      // grid_map row-major vs OccupancyGrid convention
      int linear = idx(0) * size(1) + idx(1);
      if (linear >= 0 && linear < static_cast<int>(og.data.size())) {
        og.data[linear] = cell;
      }
    }

    return og;
  }

  // ── Utility: PCL→ROS msg ─────────────────────────────────────────────────
  sensor_msgs::msg::PointCloud2 cloud_to_msg(
    const CloudT::ConstPtr & cloud,
    const std::string & frame,
    const rclcpp::Time & stamp)
  {
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*cloud, msg);
    msg.header.frame_id = frame;
    msg.header.stamp    = stamp;
    return msg;
  }

  // ── Members ───────────────────────────────────────────────────────────────
  // Parameters
  std::string lidar_topic_, imu_topic_, output_frame_, robot_frame_;
  double voxel_leaf_;
  int    ransac_max_iter_, ransac_min_in_;
  double ransac_dist_;
  double map_res_, map_size_x_, map_size_y_;
  TraversabilityConfig trav_cfg_;

  // TF
  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr         imu_sub_;

  // Publishers (lifecycle-managed)
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    filtered_pub_, ground_pub_, colored_pub_;
  rclcpp_lifecycle::LifecyclePublisher<grid_map_msgs::msg::GridMap>::SharedPtr
    gridmap_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr
    occupancy_pub_;

  // IMU buffer
  std::mutex           imu_mutex_;
  std::deque<ImuSample> imu_buf_;
};

}  // namespace obstacle_avoidance

// ── main ─────────────────────────────────────────────────────────────────────
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<obstacle_avoidance::PointCloudProcessor>();

  // Trigger configure + activate immediately (non-managed deployment)
  node->configure();
  node->activate();

  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
