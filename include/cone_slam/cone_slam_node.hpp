#pragma once

#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "cone_slam/types.hpp"
#include "cone_slam/graph_slam.hpp"
#include "cone_slam/sliding_window.hpp"
#include "cone_slam/cone_manager.hpp"
#include "cone_slam/msg/cone_array.hpp"
#include "cone_slam/msg/cone_map_stamped.hpp"

#include <mutex>
#include <memory>

namespace cone_slam {

class ConeSlamNode : public rclcpp::Node {
public:
  ConeSlamNode();

private:
  // ── ROS subscribers ────────────────────────
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<cone_slam::msg::ConeArray>::SharedPtr cone_sub_;

  // ── ROS publishers ─────────────────────────
  rclcpp::Publisher<cone_slam::msg::ConeMapStamped>::SharedPtr map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr viz_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;

  rclcpp::TimerBase::SharedPtr publish_timer_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // ── SLAM components ────────────────────────
  SlamConfig config_;
  std::unique_ptr<GraphSlam> graph_slam_;
  std::unique_ptr<SlidingWindow> sliding_window_;
  std::unique_ptr<ConeManager> cone_manager_;

  // ── State ──────────────────────────────────
  Pose3D current_pose_;
  bool pose_initialized_{false};
  std::mutex slam_mutex_;

  // Track all keyframe poses for path publishing
  std::vector<std::pair<int, Pose3D>> keyframe_history_;

  // ── Callbacks ──────────────────────────────
  void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  void coneCallback(const cone_slam::msg::ConeArray::SharedPtr msg);
  void publishCallback();

  // ── Helpers ────────────────────────────────
  Pose3D odomToPose(const nav_msgs::msg::Odometry::SharedPtr& msg) const;
  void loadConfig();

  // ── Visualization ──────────────────────────
  visualization_msgs::msg::MarkerArray buildMarkers(
    const std::vector<ConeLandmark>& landmarks,
    const Pose3D& current_pose) const;

  nav_msgs::msg::Path buildPath() const;

  void broadcastTf(const Pose3D& pose, const rclcpp::Time& stamp);
};

}  // namespace cone_slam
