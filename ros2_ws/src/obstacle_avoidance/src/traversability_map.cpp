/**
 * traversability_map.cpp
 *
 * Stage 4 — Traversability Scoring
 *
 * Subscribes to the ~/grid_map published by point_cloud_processor.
 * Recomputes the traversability layer (in case params changed),
 * inflates obstacle cells by robot_radius, and re-publishes:
 *   - grid_map_msgs/GridMap with traversability layer
 *   - nav_msgs/OccupancyGrid (inflated, Nav2-ready)
 *   - visualization_msgs/MarkerArray showing traversability heat
 */

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "std_msgs/msg/color_rgba.hpp"

#include <grid_map_ros/grid_map_ros.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>

#include "obstacle_avoidance/traversability_map.hpp"

using LifecycleNode  = rclcpp_lifecycle::LifecycleNode;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace obstacle_avoidance
{

class TraversabilityMapNode : public LifecycleNode
{
public:
  explicit TraversabilityMapNode(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions{})
  : LifecycleNode("traversability_map", opts)
  {
    declare_parameter("input_gridmap_topic",  "/point_cloud_processor/grid_map");
    declare_parameter("robot_radius",         0.35);
    declare_parameter("obstacle_threshold",   0.3);
    declare_parameter("publish_markers",      true);
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    load_params();

    gridmap_sub_ = create_subscription<grid_map_msgs::msg::GridMap>(
      input_topic_, rclcpp::QoS(1).transient_local(),
      [this](grid_map_msgs::msg::GridMap::SharedPtr msg) { gridmap_cb(msg); });

    trav_pub_    = create_publisher<grid_map_msgs::msg::GridMap>(
      "~/traversability_map", rclcpp::QoS(1).transient_local());
    occupancy_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      "~/occupancy_inflated", rclcpp::QoS(1).transient_local());
    marker_pub_  = create_publisher<visualization_msgs::msg::MarkerArray>(
      "~/traversability_markers", rclcpp::QoS(1));

    RCLCPP_INFO(get_logger(), "Configured — listening on %s", input_topic_.c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    trav_pub_->on_activate();
    occupancy_pub_->on_activate();
    marker_pub_->on_activate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    trav_pub_->on_deactivate();
    occupancy_pub_->on_deactivate();
    marker_pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    gridmap_sub_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    return CallbackReturn::SUCCESS;
  }

private:
  void load_params()
  {
    input_topic_       = get_parameter("input_gridmap_topic").as_string();
    cfg_.robot_radius  = get_parameter("robot_radius").as_double();
    cfg_.obstacle_threshold = get_parameter("obstacle_threshold").as_double();
    publish_markers_   = get_parameter("publish_markers").as_bool();
  }

  void gridmap_cb(const grid_map_msgs::msg::GridMap::SharedPtr msg)
  {
    // Deserialise
    grid_map::GridMap map;
    grid_map::GridMapRosConverter::fromMessage(*msg, map);

    // Re-score traversability with current params (handles param changes)
    score_traversability(map, cfg_);

    rclcpp::Time stamp(msg->header.stamp);
    const std::string frame = msg->header.frame_id;

    // Inflate obstacles in occupancy grid by robot radius
    auto og = build_inflated_occupancy(map, stamp, frame);

    // Publish
    if (trav_pub_->is_activated()) {
      auto out = grid_map::GridMapRosConverter::toMessage(map);
      out->header = msg->header;
      trav_pub_->publish(std::move(out));
    }
    if (occupancy_pub_->is_activated()) {
      occupancy_pub_->publish(og);
    }
    if (marker_pub_->is_activated() && publish_markers_) {
      marker_pub_->publish(build_trav_markers(map, stamp, frame));
    }
  }

  // ── Inflated occupancy grid ────────────────────────────────────────────
  nav_msgs::msg::OccupancyGrid build_inflated_occupancy(
    const grid_map::GridMap & map,
    const rclcpp::Time & stamp,
    const std::string & frame)
  {
    nav_msgs::msg::OccupancyGrid og;
    og.header.stamp    = stamp;
    og.header.frame_id = frame;

    const auto & sz = map.getSize();
    double res = map.getResolution();
    og.info.resolution = static_cast<float>(res);
    og.info.width      = static_cast<uint32_t>(sz(0));
    og.info.height     = static_cast<uint32_t>(sz(1));

    grid_map::Position origin_pos =
      map.getPosition() - 0.5 * grid_map::Position(
        sz(0) * res, sz(1) * res);
    og.info.origin.position.x = origin_pos.x();
    og.info.origin.position.y = origin_pos.y();
    og.info.origin.orientation.w = 1.0;

    const int total = sz(0) * sz(1);
    og.data.assign(total, -1);

    // First pass: mark obstacle / free
    std::vector<bool> is_obstacle(total, false);

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index idx(*it);
      if (!map.isValid(idx, layers::TRAVERSABILITY)) continue;

      float trav = map.at(layers::TRAVERSABILITY, idx);
      int   lin  = idx(0) * sz(1) + idx(1);
      if (lin < 0 || lin >= total) continue;

      if (trav < static_cast<float>(cfg_.obstacle_threshold)) {
        is_obstacle[lin] = true;
      }
      og.data[lin] = (trav < static_cast<float>(cfg_.obstacle_threshold))
        ? 100
        : static_cast<int8_t>((1.0f - trav) * 100.0f);
    }

    // Second pass: inflate
    int inflation_cells = static_cast<int>(std::ceil(cfg_.robot_radius / res));

    for (int row = 0; row < sz(0); ++row) {
      for (int col = 0; col < sz(1); ++col) {
        if (!is_obstacle[row * sz(1) + col]) continue;

        // Mark neighbours within inflation radius as occupied
        for (int dr = -inflation_cells; dr <= inflation_cells; ++dr) {
          for (int dc = -inflation_cells; dc <= inflation_cells; ++dc) {
            if (dr*dr + dc*dc > inflation_cells*inflation_cells) continue;
            int nr = row + dr, nc = col + dc;
            if (nr < 0 || nr >= sz(0) || nc < 0 || nc >= sz(1)) continue;
            int nlin = nr * sz(1) + nc;
            if (og.data[nlin] != 100) {
              // Partial inflation cost — decreases with distance
              double dist = std::sqrt(double(dr*dr + dc*dc)) * res;
              double cost = 100.0 * std::max(0.0, 1.0 - dist / cfg_.robot_radius);
              if (cost > og.data[nlin]) {
                og.data[nlin] = static_cast<int8_t>(cost);
              }
            }
          }
        }
      }
    }

    return og;
  }

  // ── Traversability visualisation markers ────────────────────────────────
  visualization_msgs::msg::MarkerArray build_trav_markers(
    const grid_map::GridMap & map,
    const rclcpp::Time & stamp,
    const std::string & frame)
  {
    visualization_msgs::msg::MarkerArray arr;

    visualization_msgs::msg::Marker m;
    m.header.stamp    = stamp;
    m.header.frame_id = frame;
    m.ns     = "traversability";
    m.id     = 0;
    m.type   = visualization_msgs::msg::Marker::CUBE_LIST;
    m.action = visualization_msgs::msg::Marker::ADD;
    m.scale.x = map.getResolution() * 0.95;
    m.scale.y = m.scale.x;
    m.scale.z = 0.01;
    m.pose.orientation.w = 1.0;

    for (grid_map::GridMapIterator it(map); !it.isPastEnd(); ++it) {
      const grid_map::Index idx(*it);
      if (!map.isValid(idx, layers::TRAVERSABILITY)) continue;

      float trav = map.at(layers::TRAVERSABILITY, idx);
      grid_map::Position pos;
      map.getPosition(idx, pos);

      float maxz = map.isValid(idx, layers::MAX_Z)
        ? map.at(layers::MAX_Z, idx) : 0.0f;

      geometry_msgs::msg::Point pt;
      pt.x = pos.x(); pt.y = pos.y();
      pt.z = std::isfinite(maxz) ? maxz + 0.02 : 0.02;
      m.points.push_back(pt);

      // Colour: red (0.0) → yellow (0.5) → green (1.0)
      std_msgs::msg::ColorRGBA c;
      c.a = 0.7f;
      if (trav < 0.5f) {
        c.r = 1.0f;
        c.g = 2.0f * trav;
        c.b = 0.0f;
      } else {
        c.r = 2.0f * (1.0f - trav);
        c.g = 1.0f;
        c.b = 0.0f;
      }
      m.colors.push_back(c);
    }

    arr.markers.push_back(m);
    return arr;
  }

  // ── Members ───────────────────────────────────────────────────────────
  std::string input_topic_;
  TraversabilityConfig cfg_;
  bool publish_markers_{true};

  rclcpp::Subscription<grid_map_msgs::msg::GridMap>::SharedPtr gridmap_sub_;
  rclcpp_lifecycle::LifecyclePublisher<grid_map_msgs::msg::GridMap>::SharedPtr    trav_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::OccupancyGrid>::SharedPtr   occupancy_pub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
};

}  // namespace obstacle_avoidance

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<obstacle_avoidance::TraversabilityMapNode>();
  node->configure();
  node->activate();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
