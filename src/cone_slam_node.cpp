#include "cone_slam/cone_slam_node.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace cone_slam {

// ─────────────────────────────────────────────────────────────
//  Constructor
// ─────────────────────────────────────────────────────────────
ConeSlamNode::ConeSlamNode()
  : Node("cone_slam_node")
{
  loadConfig();

  graph_slam_     = std::make_unique<GraphSlam>(config_);
  sliding_window_ = std::make_unique<SlidingWindow>(config_);
  cone_manager_   = std::make_unique<ConeManager>(config_);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  // ── Subscribers ───────────────────────────────────────────
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "/Odometry", 10,
    std::bind(&ConeSlamNode::odometryCallback, this, std::placeholders::_1));

  cone_sub_ = this->create_subscription<cone_slam::msg::ConeArray>(
    "/cone_detections", 10,
    std::bind(&ConeSlamNode::coneCallback, this, std::placeholders::_1));

  // ── Publishers ────────────────────────────────────────────
  map_pub_  = this->create_publisher<cone_slam::msg::ConeMapStamped>("/cone_map", 10);
  viz_pub_  = this->create_publisher<visualization_msgs::msg::MarkerArray>("/cone_slam/markers", 10);
  path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/cone_slam/path", 10);

  // Periodic publish timer (10 Hz)
  publish_timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&ConeSlamNode::publishCallback, this));

  RCLCPP_INFO(get_logger(), "ConeSLAM node started. Window size: %d, keyframe dist: %.2f m",
    config_.window_size, config_.keyframe_dist);
}

// ─────────────────────────────────────────────────────────────
//  Odometry callback  (from FAST-LIO2)
// ─────────────────────────────────────────────────────────────
void ConeSlamNode::odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(slam_mutex_);

  Pose3D new_pose = odomToPose(msg);

  if (!pose_initialized_) {
    // Fix first pose as origin
    int node_id = graph_slam_->addPoseVertex(new_pose, /*fixed=*/true);
    sliding_window_->addPose(node_id, new_pose);
    keyframe_history_.emplace_back(node_id, new_pose);
    current_pose_ = new_pose;
    pose_initialized_ = true;
    RCLCPP_INFO(get_logger(), "SLAM initialized at origin.");
    return;
  }

  // Only add as keyframe when displacement/rotation threshold met
  if (!sliding_window_->isKeyframe(new_pose)) {
    current_pose_ = new_pose;
    return;
  }

  // ── Add new pose vertex ────────────────────────────────
  int new_node_id = graph_slam_->addPoseVertex(new_pose, /*fixed=*/false);

  // ── Add odometry edge from previous keyframe ──────────
  auto prev_pose_opt = sliding_window_->getLatestPose();
  auto prev_ids      = sliding_window_->getWindowPoseIds();

  if (!prev_ids.empty() && prev_pose_opt) {
    graph_slam_->addOdometryEdge(
      prev_ids.back(), new_node_id,
      *prev_pose_opt, new_pose);
  }

  // ── Update sliding window ─────────────────────────────
  sliding_window_->addPose(new_node_id, new_pose);
  keyframe_history_.emplace_back(new_node_id, new_pose);
  current_pose_ = new_pose;

  RCLCPP_DEBUG(get_logger(), "Keyframe added. Node %d at (%.2f, %.2f, %.2f)",
    new_node_id, new_pose.x, new_pose.y, new_pose.z);
}

// ─────────────────────────────────────────────────────────────
//  Cone detection callback  (from camera)
// ─────────────────────────────────────────────────────────────
void ConeSlamNode::coneCallback(const cone_slam::msg::ConeArray::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(slam_mutex_);

  if (!pose_initialized_) return;

  double timestamp = rclcpp::Time(msg->header.stamp).seconds();

  // Pack detections
  std::vector<ConeDetection> detections;
  for (size_t i = 0; i < msg->positions.size(); ++i) {
    ConeDetection det;
    det.position = {msg->positions[i].x, msg->positions[i].y, msg->positions[i].z};
    det.color     = static_cast<ConeColor>(msg->colors.size() > i ? msg->colors[i] : 0);
    det.confidence = msg->confidences.size() > i ? msg->confidences[i] : 1.0f;
    det.timestamp  = timestamp;
    detections.push_back(det);
  }

  // Associate & update cone map
  auto associations = cone_manager_->processDections(detections, current_pose_, timestamp);

  // Get the latest pose node ID
  auto pose_ids = sliding_window_->getWindowPoseIds();
  if (pose_ids.empty()) return;
  int current_node_id = pose_ids.back();

  // Add observation edges to graph
  for (const auto& [lm_id, global_pos] : associations) {
    // Add landmark vertex to graph if new
    if (!graph_slam_->hasLandmarkVertex(lm_id)) {
      graph_slam_->addLandmarkVertex(lm_id, global_pos);
    }

    int lm_vertex_id = graph_slam_->getLandmarkVertexId(lm_id);

    // Measurement is in vehicle frame (local)
    // Find the matching detection
    for (const auto& det : detections) {
      // Use local (vehicle frame) position as measurement for EdgeSE3PointXYZ
      graph_slam_->addObservationEdge(current_node_id, lm_vertex_id, det.position);
      break;  // one edge per cone per frame
    }

    sliding_window_->addActiveLandmark(lm_id);
  }

  // ── Trigger sliding window optimization ───────────────
  auto active_pose_ids      = sliding_window_->getWindowPoseIds();
  auto& active_landmark_ids = sliding_window_->getActiveLandmarkIds();

  if (active_pose_ids.size() >= 2) {
    graph_slam_->optimize(active_pose_ids, active_landmark_ids);

    // Retrieve optimized landmark positions and update cone manager
    for (int lm_id : active_landmark_ids) {
      int vtx_id = graph_slam_->getLandmarkVertexId(lm_id);
      if (vtx_id >= 0) {
        try {
          Eigen::Vector3d opt_pos = graph_slam_->getOptimizedLandmark(vtx_id);
          cone_manager_->updateLandmarkPosition(lm_id, opt_pos);
        } catch (...) {}
      }
    }
  }
}

// ─────────────────────────────────────────────────────────────
//  Publish timer callback
// ─────────────────────────────────────────────────────────────
void ConeSlamNode::publishCallback() {
  std::lock_guard<std::mutex> lock(slam_mutex_);
  if (!pose_initialized_) return;

  auto now = this->now();

  // ── Publish cone map ───────────────────────────────────
  auto confirmed = cone_manager_->getConfirmedLandmarks();

  cone_slam::msg::ConeMapStamped map_msg;
  map_msg.header.stamp    = now;
  map_msg.header.frame_id = "map";

  for (const auto& lm : confirmed) {
    map_msg.ids.push_back(lm.id);
    geometry_msgs::msg::Point p;
    p.x = lm.position.x(); p.y = lm.position.y(); p.z = lm.position.z();
    map_msg.positions.push_back(p);
    map_msg.colors.push_back(static_cast<int>(lm.color));
    map_msg.observation_count.push_back(lm.observation_count);
  }

  map_pub_->publish(map_msg);

  // ── Publish visualization markers ─────────────────────
  auto markers = buildMarkers(confirmed, current_pose_);
  viz_pub_->publish(markers);

  // ── Publish vehicle path ───────────────────────────────
  auto path = buildPath();
  path_pub_->publish(path);

  // ── Broadcast TF: map → base_link ─────────────────────
  broadcastTf(current_pose_, now);
}

// ─────────────────────────────────────────────────────────────
//  Helpers
// ─────────────────────────────────────────────────────────────
Pose3D ConeSlamNode::odomToPose(const nav_msgs::msg::Odometry::SharedPtr& msg) const {
  Pose3D p;
  p.x = msg->pose.pose.position.x;
  p.y = msg->pose.pose.position.y;
  p.z = msg->pose.pose.position.z;
  p.timestamp = rclcpp::Time(msg->header.stamp).seconds();

  // Quaternion → RPY
  tf2::Quaternion q(
    msg->pose.pose.orientation.x,
    msg->pose.pose.orientation.y,
    msg->pose.pose.orientation.z,
    msg->pose.pose.orientation.w);
  tf2::Matrix3x3 m(q);
  m.getRPY(p.roll, p.pitch, p.yaw);
  return p;
}

void ConeSlamNode::loadConfig() {
  // All parameters can be set via ros2 param or YAML config
  config_.window_size                 = declare_parameter("window_size", 20);
  config_.keyframe_dist               = declare_parameter("keyframe_dist", 0.5);
  config_.keyframe_angle              = declare_parameter("keyframe_angle", 0.2);
  config_.association_dist_threshold  = declare_parameter("association_dist_threshold", 1.5);
  config_.mahalanobis_threshold       = declare_parameter("mahalanobis_threshold", 3.0);
  config_.min_observations_to_confirm = declare_parameter("min_observations_to_confirm", 3);
  config_.odom_noise_x                = declare_parameter("odom_noise_x", 0.05);
  config_.odom_noise_y                = declare_parameter("odom_noise_y", 0.05);
  config_.odom_noise_z                = declare_parameter("odom_noise_z", 0.02);
  config_.odom_noise_roll             = declare_parameter("odom_noise_roll", 0.01);
  config_.odom_noise_pitch            = declare_parameter("odom_noise_pitch", 0.01);
  config_.odom_noise_yaw              = declare_parameter("odom_noise_yaw", 0.03);
  config_.obs_noise_x                 = declare_parameter("obs_noise_x", 0.1);
  config_.obs_noise_y                 = declare_parameter("obs_noise_y", 0.1);
  config_.obs_noise_z                 = declare_parameter("obs_noise_z", 0.05);
  config_.g2o_iterations              = declare_parameter("g2o_iterations", 10);
  config_.use_robust_kernel           = declare_parameter("use_robust_kernel", true);
  config_.robust_kernel_delta         = declare_parameter("robust_kernel_delta", 0.5);
}

// ─────────────────────────────────────────────────────────────
//  Visualization helpers
// ─────────────────────────────────────────────────────────────
visualization_msgs::msg::MarkerArray ConeSlamNode::buildMarkers(
    const std::vector<ConeLandmark>& landmarks,
    const Pose3D& current_pose) const
{
  visualization_msgs::msg::MarkerArray arr;
  auto now = this->now();

  // Clear old markers
  visualization_msgs::msg::Marker clear_marker;
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  arr.markers.push_back(clear_marker);

  int idx = 1;
  for (const auto& lm : landmarks) {
    visualization_msgs::msg::Marker m;
    m.header.frame_id = "map";
    m.header.stamp    = now;
    m.ns              = "cones";
    m.id              = idx++;
    m.type            = visualization_msgs::msg::Marker::CYLINDER;
    m.action          = visualization_msgs::msg::Marker::ADD;
    m.pose.position.x = lm.position.x();
    m.pose.position.y = lm.position.y();
    m.pose.position.z = lm.position.z();
    m.pose.orientation.w = 1.0;
    m.scale.x = 0.3; m.scale.y = 0.3; m.scale.z = 0.5;

    // Color by cone type
    switch (lm.color) {
      case ConeColor::YELLOW:
        m.color.r=1.0f; m.color.g=1.0f; m.color.b=0.0f; break;
      case ConeColor::BLUE:
        m.color.r=0.0f; m.color.g=0.0f; m.color.b=1.0f; break;
      case ConeColor::ORANGE:
        m.color.r=1.0f; m.color.g=0.5f; m.color.b=0.0f; break;
      default:
        m.color.r=0.5f; m.color.g=0.5f; m.color.b=0.5f; break;
    }
    m.color.a = 0.9f;
    arr.markers.push_back(m);

    // Observation count text
    visualization_msgs::msg::Marker text_m;
    text_m.header = m.header;
    text_m.ns   = "cone_ids";
    text_m.id   = idx++;
    text_m.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text_m.action = visualization_msgs::msg::Marker::ADD;
    text_m.pose.position = m.pose.position;
    text_m.pose.position.z += 0.4;
    text_m.pose.orientation.w = 1.0;
    text_m.scale.z = 0.2;
    text_m.color.r = text_m.color.g = text_m.color.b = text_m.color.a = 1.0f;
    text_m.text = "C" + std::to_string(lm.id) + "(" + std::to_string(lm.observation_count) + ")";
    arr.markers.push_back(text_m);
  }

  // Current vehicle marker
  visualization_msgs::msg::Marker car_m;
  car_m.header.frame_id = "map";
  car_m.header.stamp    = now;
  car_m.ns   = "vehicle";
  car_m.id   = 0;
  car_m.type = visualization_msgs::msg::Marker::ARROW;
  car_m.action = visualization_msgs::msg::Marker::ADD;
  car_m.pose.position.x = current_pose.x;
  car_m.pose.position.y = current_pose.y;
  car_m.pose.position.z = current_pose.z;

  tf2::Quaternion q;
  q.setRPY(current_pose.roll, current_pose.pitch, current_pose.yaw);
  car_m.pose.orientation = tf2::toMsg(q);
  car_m.scale.x=1.0; car_m.scale.y=0.2; car_m.scale.z=0.2;
  car_m.color.r=0.0f; car_m.color.g=1.0f; car_m.color.b=0.0f; car_m.color.a=1.0f;
  arr.markers.push_back(car_m);

  return arr;
}

nav_msgs::msg::Path ConeSlamNode::buildPath() const {
  nav_msgs::msg::Path path;
  path.header.frame_id = "map";
  path.header.stamp    = this->now();

  for (const auto& [id, pose] : keyframe_history_) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = pose.x;
    ps.pose.position.y = pose.y;
    ps.pose.position.z = pose.z;
    tf2::Quaternion q;
    q.setRPY(pose.roll, pose.pitch, pose.yaw);
    ps.pose.orientation = tf2::toMsg(q);
    path.poses.push_back(ps);
  }
  return path;
}

void ConeSlamNode::broadcastTf(const Pose3D& pose, const rclcpp::Time& stamp) {
  geometry_msgs::msg::TransformStamped ts;
  ts.header.stamp    = stamp;
  ts.header.frame_id = "map";
  ts.child_frame_id  = "base_link";
  ts.transform.translation.x = pose.x;
  ts.transform.translation.y = pose.y;
  ts.transform.translation.z = pose.z;
  tf2::Quaternion q;
  q.setRPY(pose.roll, pose.pitch, pose.yaw);
  ts.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(ts);
}

}  // namespace cone_slam

// ─────────────────────────────────────────────────────────────
//  main
// ─────────────────────────────────────────────────────────────
int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<cone_slam::ConeSlamNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
