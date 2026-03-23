/**
 * obstacle_detector.cpp
 *
 * Stage 5 — Obstacle Detection
 *
 * Subscribes to the filtered (non-ground) point cloud from point_cloud_processor.
 * Runs Euclidean cluster extraction and:
 *   - Publishes cluster bounding boxes as visualization_msgs/MarkerArray
 *   - Publishes a cluster-labelled PointCloud2 (each cluster a distinct colour)
 *   - Publishes obstacle centroids as geometry_msgs/PoseArray for Nav2
 */

#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <random>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "std_msgs/msg/color_rgba.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/search/kdtree.h>
#include <pcl/common/common.h>
#include <pcl/common/centroid.h>

using namespace std::chrono_literals;
using PointT  = pcl::PointXYZI;
using CloudT  = pcl::PointCloud<PointT>;
using LifecycleNode  = rclcpp_lifecycle::LifecycleNode;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace obstacle_avoidance
{

// Distinct colours for cluster visualisation (HSV wheel)
static std::array<std::array<float,3>, 12> kClusterColours = {{
  {1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f},
  {1.f, 1.f, 0.f}, {0.f, 1.f, 1.f}, {1.f, 0.f, 1.f},
  {1.f, 0.5f,0.f}, {0.5f,1.f, 0.f}, {0.f, 0.5f,1.f},
  {1.f, 0.f, 0.5f},{0.5f,0.f, 1.f}, {0.f, 1.f, 0.5f}
}};

class ObstacleDetector : public LifecycleNode
{
public:
  explicit ObstacleDetector(const rclcpp::NodeOptions & opts = rclcpp::NodeOptions{})
  : LifecycleNode("obstacle_detector", opts)
  {
    declare_parameter("filtered_cloud_topic",  "/point_cloud_processor/filtered_cloud");
    declare_parameter("cluster_tolerance",     0.10);
    declare_parameter("min_cluster_size",      10);
    declare_parameter("max_cluster_size",      5000);
    declare_parameter("min_obstacle_height",   0.05);  // metres — ignore tiny bumps
    declare_parameter("marker_lifetime_s",     0.3);
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    load_params();

    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      filtered_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::SharedPtr msg) { cloud_cb(msg); });

    bbox_pub_     = create_publisher<visualization_msgs::msg::MarkerArray>(
      "~/obstacle_bboxes", rclcpp::QoS(1));
    clusters_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "~/obstacle_clusters", rclcpp::SensorDataQoS());
    centroids_pub_ = create_publisher<geometry_msgs::msg::PoseArray>(
      "~/obstacle_centroids", rclcpp::QoS(10));

    RCLCPP_INFO(get_logger(), "Configured — listening on %s", filtered_topic_.c_str());
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    bbox_pub_->on_activate();
    clusters_pub_->on_activate();
    centroids_pub_->on_activate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    bbox_pub_->on_deactivate();
    clusters_pub_->on_deactivate();
    centroids_pub_->on_deactivate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    cloud_sub_.reset();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    return CallbackReturn::SUCCESS;
  }

private:
  void load_params()
  {
    filtered_topic_    = get_parameter("filtered_cloud_topic").as_string();
    cluster_tolerance_ = get_parameter("cluster_tolerance").as_double();
    min_cluster_size_  = get_parameter("min_cluster_size").as_int();
    max_cluster_size_  = get_parameter("max_cluster_size").as_int();
    min_obs_height_    = get_parameter("min_obstacle_height").as_double();
    marker_lifetime_   = rclcpp::Duration::from_seconds(
      get_parameter("marker_lifetime_s").as_double());
  }

  void cloud_cb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    CloudT::Ptr cloud(new CloudT);
    pcl::fromROSMsg(*msg, *cloud);

    if (cloud->empty()) return;

    // ── Euclidean cluster extraction ─────────────────────────────────────
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    tree->setInputCloud(cloud);

    pcl::EuclideanClusterExtraction<PointT> ece;
    ece.setClusterTolerance(cluster_tolerance_);
    ece.setMinClusterSize(min_cluster_size_);
    ece.setMaxClusterSize(max_cluster_size_);
    ece.setSearchMethod(tree);
    ece.setInputCloud(cloud);

    std::vector<pcl::PointIndices> cluster_indices;
    ece.extract(cluster_indices);

    RCLCPP_DEBUG(get_logger(), "Found %zu clusters", cluster_indices.size());

    rclcpp::Time stamp(msg->header.stamp);
    const std::string frame = msg->header.frame_id;

    visualization_msgs::msg::MarkerArray bbox_arr;
    geometry_msgs::msg::PoseArray centroids;
    centroids.header.stamp    = stamp;
    centroids.header.frame_id = frame;

    // Coloured cluster cloud
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored(
      new pcl::PointCloud<pcl::PointXYZRGB>);

    // Marker to clear previous frame's markers
    {
      visualization_msgs::msg::Marker del;
      del.action = visualization_msgs::msg::Marker::DELETEALL;
      del.header.stamp    = stamp;
      del.header.frame_id = frame;
      bbox_arr.markers.push_back(del);
    }

    int cluster_id = 0;
    for (const auto & indices : cluster_indices) {
      CloudT::Ptr cluster(new CloudT);
      pcl::copyPointCloud(*cloud, indices, *cluster);

      // Bounding box
      PointT min_pt, max_pt;
      pcl::getMinMax3D(*cluster, min_pt, max_pt);

      double obs_height = max_pt.z - min_pt.z;
      if (obs_height < min_obs_height_) { ++cluster_id; continue; }

      // Centroid
      Eigen::Vector4f centroid;
      pcl::compute3DCentroid(*cluster, centroid);

      // ── Bounding box marker (CUBE) ─────────────────────────────────
      auto & col = kClusterColours[cluster_id % kClusterColours.size()];

      visualization_msgs::msg::Marker box;
      box.header.stamp    = stamp;
      box.header.frame_id = frame;
      box.ns     = "obstacle_bbox";
      box.id     = cluster_id;
      box.type   = visualization_msgs::msg::Marker::CUBE;
      box.action = visualization_msgs::msg::Marker::ADD;
      box.lifetime = marker_lifetime_;

      box.pose.position.x = centroid[0];
      box.pose.position.y = centroid[1];
      box.pose.position.z = (min_pt.z + max_pt.z) / 2.0;
      box.pose.orientation.w = 1.0;

      box.scale.x = std::max(0.05, double(max_pt.x - min_pt.x));
      box.scale.y = std::max(0.05, double(max_pt.y - min_pt.y));
      box.scale.z = std::max(0.05, obs_height);

      box.color.r = col[0]; box.color.g = col[1]; box.color.b = col[2];
      box.color.a = 0.4f;
      bbox_arr.markers.push_back(box);

      // ── Text label ────────────────────────────────────────────────
      visualization_msgs::msg::Marker txt = box;
      txt.ns   = "obstacle_label";
      txt.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      txt.pose.position.z = max_pt.z + 0.1;
      txt.scale.z = 0.12;
      txt.color.a = 1.0f;
      txt.text = "obs#" + std::to_string(cluster_id) +
                 "\nh=" + std::to_string(static_cast<int>(obs_height * 100)) + "cm";
      bbox_arr.markers.push_back(txt);

      // ── Centroid pose ──────────────────────────────────────────────
      geometry_msgs::msg::Pose pose;
      pose.position.x = centroid[0];
      pose.position.y = centroid[1];
      pose.position.z = centroid[2];
      pose.orientation.w = 1.0;
      centroids.poses.push_back(pose);

      // ── Coloured cluster cloud ─────────────────────────────────────
      for (const auto & pt : cluster->points) {
        pcl::PointXYZRGB cp;
        cp.x = pt.x; cp.y = pt.y; cp.z = pt.z;
        cp.r = static_cast<uint8_t>(col[0] * 255);
        cp.g = static_cast<uint8_t>(col[1] * 255);
        cp.b = static_cast<uint8_t>(col[2] * 255);
        colored->push_back(cp);
      }

      ++cluster_id;
    }

    // ── Publish ──────────────────────────────────────────────────────────
    if (bbox_pub_->is_activated())      bbox_pub_->publish(bbox_arr);
    if (centroids_pub_->is_activated()) centroids_pub_->publish(centroids);

    if (clusters_pub_->is_activated() && !colored->empty()) {
      sensor_msgs::msg::PointCloud2 out;
      pcl::toROSMsg(*colored, out);
      out.header.stamp    = stamp;
      out.header.frame_id = frame;
      clusters_pub_->publish(out);
    }
  }

  // ── Members ─────────────────────────────────────────────────────────────
  std::string filtered_topic_;
  double cluster_tolerance_;
  int    min_cluster_size_, max_cluster_size_;
  double min_obs_height_;
  rclcpp::Duration marker_lifetime_{0, 0};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp_lifecycle::LifecyclePublisher<visualization_msgs::msg::MarkerArray>::SharedPtr bbox_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr         clusters_pub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseArray>::SharedPtr          centroids_pub_;
};

}  // namespace obstacle_avoidance

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<obstacle_avoidance::ObstacleDetector>();
  node->configure();
  node->activate();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
