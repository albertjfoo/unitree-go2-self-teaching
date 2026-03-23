/**
 * navigation_node.cpp
 *
 * Stages 6 & 7 — Path Planning + Command Output
 *
 * This node bridges the traversability / occupancy outputs to robot motion:
 *
 *   Stage 6:
 *     - Subscribes to the inflated occupancy grid from traversability_map
 *     - Subscribes to the traversability GridMap for foothold checking
 *     - Publishes a Nav2-compatible costmap topic (nav_msgs/OccupancyGrid)
 *       → Nav2 nav2_bringup handles global (A*) + local (DWA/TEB) planning
 *     - Quadruped foothold validation: checks 4 leg targets per step cycle
 *
 *   Stage 7:
 *     - Subscribes to /cmd_vel from Nav2
 *     - Applies safety stop: if no traversable path within forward_safe_dist,
 *       zeroes vx before forwarding
 *     - Re-publishes as /go2/cmd_vel (the Unitree Go2 command topic)
 *     - Publishes safety status on ~/safety_status
 *
 * Note: Nav2 itself (global + local planners) is launched separately via
 * nav2_bringup. This node is the "glue layer" and safety filter.
 */

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"

#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>

#include "obstacle_avoidance/traversability_map.hpp"

using namespace std::chrono_literals;
using LifecycleNode  = rclcpp_lifecycle::LifecycleNode;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace obstacle_avoidance
{

// ─────────────────────────────────────────────────────────────────────────────
// Quadruped foothold geometry (Go2 nominal stance, robot frame)
// ─────────────────────────────────────────────────────────────────────────────
struct FootholdTarget
{
  double x, y;   // offset from robot centre in body frame
  std::string name;
};

static const std::array<FootholdTarget, 4> kGo2Footholds = {{
  { 0.20,  0.15, "FL"},   // front-left
  { 0.20, -0.15, "FR"},   // front-right
  {-0.20,  0.15, "RL"},   // rear-left
  {-0.20, -0.15, "RR"},   // rear-right
}};

// ─────────────────────────────────────────────────────────────────────────────
// NavigationNode
// ─────────────────────────────────────────────────────────────────────────────
class NavigationNode : public LifecycleNode
{
public:
  explicit NavigationNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions{})
  : LifecycleNode("navigation_node", opts)
  {
    declare_parameter("occupancy_topic",         "/traversability_map/occupancy_inflated");
    declare_parameter("traversability_topic",    "/traversability_map/traversability_map");
    declare_parameter("cmd_vel_input_topic",     "/cmd_vel");          // from Nav2
    declare_parameter("cmd_vel_output_topic",    "/go2/cmd_vel");      // to Unitree
    declare_parameter("forward_safe_dist",       0.5);    // metres ahead to check
    declare_parameter("foothold_min_trav",       0.6);    // minimum foothold traversability
    declare_parameter("max_vx",                  0.5);    // m/s forward limit
    declare_parameter("max_vy",                  0.3);    // m/s lateral limit
    declare_parameter("max_vyaw",                0.8);    // rad/s yaw limit
    declare_parameter("publish_foothold_markers", true);
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    load_params();

    // Subscribers
    occupancy_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      occupancy_topic_, rclcpp::QoS(1).transient_local(),
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) { occupancy_cb(msg); });

    trav_map_sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
      traversability_topic_, rclcpp::QoS(1).transient_local(),
      [this](grid_map_msgs::msg::GridMap::SharedPtr msg) { trav_map_cb(msg); });

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_input_topic_, rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::SharedPtr msg) { cmd_vel_cb(msg); });

    // Publishers
    cmd_vel_pub_      = create_publisher<geometry_msgs::msg::Twist>(
      cmd_vel_output_topic_, rclcpp::QoS(10));
    safety_pub_       = create_publisher<std_msgs::msg::Bool>(
      "~/safety_stop_active", rclcpp::QoS(10));
    foothold_pub_     = create_publisher<visualization_msgs::msg::MarkerArray>(
      "~/foothold_markers", rclcpp::QoS(1));
    costmap_relay_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "~/costmap", rclcpp::QoS(1).transient_local());

    RCLCPP_INFO(get_logger(), "Configured — safety dist: %.2fm, foothold min trav: %.2f",
      forward_safe_dist_, foothold_min_trav_);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    cmd_vel_pub_->on_activate();
    safety_pub_->on_activate();
    foothold_pub_->on_activate();
    costmap_relay_pub_->on_activate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    // Safety: send zero velocity on deactivate
    send_zero_velocity();
    cmd_vel_pub_->on_deactivate();
    safety_pub_->on_deactivate();
    foothold_pub_->on_deactivate();
    costmap_relay_pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    occupancy_sub_.reset();
    trav_map_sub_.reset();
    cmd_vel_sub_.reset();
    latest_occupancy_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    send_zero_velocity();
    return CallbackReturn::SUCCESS;
  }

private:
  void load_params()
  {
    occupancy_topic_      = get_parameter("occupancy_topic").as_string();
    traversability_topic_ = get_parameter("traversability_topic").as_string();
    cmd_vel_input_topic_  = get_parameter("cmd_vel_input_topic").as_string();
    cmd_vel_output_topic_ = get_parameter("cmd_vel_output_topic").as_string();
    forward_safe_dist_    = get_parameter("forward_safe_dist").as_double();
    foothold_min_trav_    = get_parameter("foothold_min_trav").as_double();
    max_vx_               = get_parameter("max_vx").as_double();
    max_vy_               = get_parameter("max_vy").as_double();
    max_vyaw_             = get_parameter("max_vyaw").as_double();
    publish_foothold_markers_ = get_parameter("publish_foothold_markers").as_bool();
  }

  // ── Occupancy grid callback — store + relay to Nav2 ──────────────────────
  void occupancy_cb(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
  {
    latest_occupancy_ = msg;

    if (costmap_relay_pub_->is_activated()) {
      costmap_relay_pub_->publish(*msg);
    }
  }

  // ── Traversability map callback — store for foothold checking ────────────
  void trav_map_cb(const grid_map_msgs::msg::GridMap::SharedPtr msg)
  {
    latest_trav_msg_ = msg;
  }

  // ── cmd_vel from Nav2 — apply safety filter + velocity limits ────────────
  void cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    bool safety_stop = check_forward_safety();

    // Velocity clamping
    geometry_msgs::msg::Twist out;
    out.linear.x  = safety_stop ? 0.0 :
      std::clamp(msg->linear.x,  -max_vx_,   max_vx_);
    out.linear.y  = std::clamp(msg->linear.y,  -max_vy_,   max_vy_);
    out.linear.z  = 0.0;
    out.angular.z = std::clamp(msg->angular.z, -max_vyaw_, max_vyaw_);

    if (safety_stop) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 500,
        "SAFETY STOP: no traversable path within %.2fm — vx zeroed", forward_safe_dist_);
    }

    if (cmd_vel_pub_->is_activated())  cmd_vel_pub_->publish(out);

    // Publish safety flag
    if (safety_pub_->is_activated()) {
      std_msgs::msg::Bool flag;
      flag.data = safety_stop;
      safety_pub_->publish(flag);
    }

    // Foothold validation + visualisation
    if (publish_foothold_markers_ && foothold_pub_->is_activated()) {
      foothold_pub_->publish(build_foothold_markers(rclcpp::Clock().now()));
    }
  }

  // ── Safety check: is there any traversable cell in the forward corridor? ──
  bool check_forward_safety()
  {
    if (!latest_occupancy_) return false;  // no data yet — allow motion

    const auto & og = *latest_occupancy_;
    double res = og.info.resolution;
    int width  = static_cast<int>(og.info.width);
    int height = static_cast<int>(og.info.height);

    // Map origin in world frame
    double ox = og.info.origin.position.x;
    double oy = og.info.origin.position.y;

    // The robot is (approximately) at the centre of the map.
    // Check cells in a corridor 0→forward_safe_dist ahead (positive x),
    // ±robot_width/2 lateral (0.35 m).
    const double robot_half_width = 0.35;
    const double corridor_depth   = forward_safe_dist_;

    // Approximate robot centre in occupancy grid cell coordinates
    // (centre of the map since the map is robot-centred)
    double map_cx = ox + (width  / 2) * res;
    double map_cy = oy + (height / 2) * res;

    int blocked = 0, total = 0;

    for (double dx = 0.0; dx <= corridor_depth; dx += res) {
      for (double dy = -robot_half_width; dy <= robot_half_width; dy += res) {
        double wx = map_cx + dx;
        double wy = map_cy + dy;

        int col = static_cast<int>((wx - ox) / res);
        int row = static_cast<int>((wy - oy) / res);

        if (col < 0 || col >= width || row < 0 || row >= height) continue;
        int8_t cost = og.data[row * width + col];
        ++total;
        if (cost > 65) ++blocked;  // >65 = partially/fully occupied
      }
    }

    if (total == 0) return false;
    double blocked_ratio = static_cast<double>(blocked) / total;
    return blocked_ratio > 0.5;  // more than half the corridor is blocked
  }

  // ── Foothold validation ───────────────────────────────────────────────────
  // For each of the 4 Go2 leg targets, check traversability.
  // Returns a vector of {valid, trav_score} for each foot.
  struct FootholdResult { bool valid; float trav; std::string name; };
  std::vector<FootholdResult> validate_footholds()
  {
    std::vector<FootholdResult> results;

    if (!latest_trav_msg_) {
      for (const auto & f : kGo2Footholds) {
        results.push_back({true, 1.0f, f.name});  // unknown → assume ok
      }
      return results;
    }

    grid_map::GridMap map;
    grid_map::GridMapRosConverter::fromMessage(*latest_trav_msg_, map);

    for (const auto & foot : kGo2Footholds) {
      // Foot position in odom frame: robot is at map centre
      grid_map::Position center = map.getPosition();
      grid_map::Position foot_pos(center.x() + foot.x, center.y() + foot.y);

      grid_map::Index idx;
      FootholdResult r;
      r.name = foot.name;

      if (map.getIndex(foot_pos, idx) && map.isValid(idx, layers::TRAVERSABILITY)) {
        r.trav  = map.at(layers::TRAVERSABILITY, idx);
        r.valid = r.trav >= static_cast<float>(foothold_min_trav_);
      } else {
        r.trav  = 0.0f;
        r.valid = false;
      }
      results.push_back(r);
    }
    return results;
  }

  // ── Foothold visualisation markers ───────────────────────────────────────
  visualization_msgs::msg::MarkerArray build_foothold_markers(
    const rclcpp::Time & stamp)
  {
    visualization_msgs::msg::MarkerArray arr;
    auto foothold_results = validate_footholds();

    std::string frame = latest_trav_msg_
      ? latest_trav_msg_->header.frame_id
      : "odom";

    int id = 0;
    for (const auto & r : foothold_results) {
      visualization_msgs::msg::Marker m;
      m.header.stamp    = stamp;
      m.header.frame_id = frame;
      m.ns     = "footholds";
      m.id     = id++;
      m.type   = visualization_msgs::msg::Marker::CYLINDER;
      m.action = visualization_msgs::msg::Marker::ADD;
      m.lifetime = rclcpp::Duration::from_seconds(0.5);

      // Position at foothold target relative to map centre
      grid_map::Position ctr{0.0, 0.0};
      if (latest_trav_msg_) {
        grid_map::GridMap tmp;
        grid_map::GridMapRosConverter::fromMessage(*latest_trav_msg_, tmp);
        ctr = tmp.getPosition();
      }
      // Look up foot offset from kGo2Footholds by name
      for (const auto & f : kGo2Footholds) {
        if (f.name == r.name) {
          m.pose.position.x = ctr.x() + f.x;
          m.pose.position.y = ctr.y() + f.y;
          break;
        }
      }
      m.pose.position.z = 0.05;
      m.pose.orientation.w = 1.0;

      m.scale.x = 0.08; m.scale.y = 0.08; m.scale.z = 0.04;

      // Green = valid, red = invalid
      m.color.a = 0.9f;
      m.color.r = r.valid ? 0.0f : 1.0f;
      m.color.g = r.valid ? 1.0f : 0.0f;
      m.color.b = 0.0f;

      arr.markers.push_back(m);

      // Label
      visualization_msgs::msg::Marker lbl = m;
      lbl.id   = id++;
      lbl.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      lbl.pose.position.z = 0.15;
      lbl.scale.z = 0.08;
      lbl.text = r.name + ":" + std::to_string(static_cast<int>(r.trav * 100)) + "%";
      lbl.color.r = lbl.color.g = lbl.color.b = 1.0f;
      arr.markers.push_back(lbl);
    }

    // Log if any footholds are invalid
    bool any_invalid = false;
    for (const auto & r : foothold_results) {
      if (!r.valid) { any_invalid = true; break; }
    }
    if (any_invalid) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
        "One or more footholds have traversability < %.2f — consider replanning",
        foothold_min_trav_);
    }

    return arr;
  }

  void send_zero_velocity()
  {
    if (!cmd_vel_pub_ || !cmd_vel_pub_->is_activated()) return;
    geometry_msgs::msg::Twist zero;
    cmd_vel_pub_->publish(zero);
  }

  // ── Members ──────────────────────────────────────────────────────────────
  std::string occupancy_topic_, traversability_topic_;
  std::string cmd_vel_input_topic_, cmd_vel_output_topic_;
  double forward_safe_dist_, foothold_min_trav_;
  double max_vx_, max_vy_, max_vyaw_;
  bool   publish_foothold_markers_;

  nav_msgs::msg::OccupancyGrid::SharedPtr    latest_occupancy_;
  grid_map_msgs::msg::GridMap::SharedPtr     latest_trav_msg_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr    occupancy_sub_;
  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr     trav_map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr       cmd_vel_sub_;

  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr          cmd_vel_pub_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::Bool>::SharedPtr                safety_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr foothold_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr       costmap_relay_pub_;
};

}  // namespace obstacle_avoidance

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<obstacle_avoidance::NavigationNode>();
  node->configure();
  node->activate();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
