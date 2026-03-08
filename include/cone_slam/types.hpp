#pragma once

#include <Eigen/Dense>
#include <vector>
#include <map>
#include <optional>
#include <chrono>

namespace cone_slam {

// ─────────────────────────────────────────────
//  Pose: 6-DOF vehicle pose from FAST-LIO2
// ─────────────────────────────────────────────
struct Pose3D {
  double x{0}, y{0}, z{0};
  double roll{0}, pitch{0}, yaw{0};
  double timestamp{0};

  Eigen::Matrix4d toMatrix() const {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    Eigen::AngleAxisd Rz(yaw,   Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd Ry(pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rx(roll,  Eigen::Vector3d::UnitX());
    T.block<3,3>(0,0) = (Rz * Ry * Rx).toRotationMatrix();
    T(0,3) = x; T(1,3) = y; T(2,3) = z;
    return T;
  }

  Eigen::Matrix3d rotation() const {
    Eigen::AngleAxisd Rz(yaw,   Eigen::Vector3d::UnitZ());
    Eigen::AngleAxisd Ry(pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd Rx(roll,  Eigen::Vector3d::UnitX());
    return (Rz * Ry * Rx).toRotationMatrix();
  }

  Eigen::Vector3d translation() const {
    return {x, y, z};
  }
};

// ─────────────────────────────────────────────
//  Cone Color Enumeration
// ─────────────────────────────────────────────
enum class ConeColor : int {
  UNKNOWN = 0,
  YELLOW  = 1,
  BLUE    = 2,
  ORANGE  = 3
};

// ─────────────────────────────────────────────
//  Raw detection (vehicle/camera frame)
// ─────────────────────────────────────────────
struct ConeDetection {
  Eigen::Vector3d position;   // in vehicle frame
  ConeColor color{ConeColor::UNKNOWN};
  float confidence{1.0f};
  double timestamp{0};
};

// ─────────────────────────────────────────────
//  Landmark in global map
// ─────────────────────────────────────────────
struct ConeLandmark {
  int id{-1};
  Eigen::Vector3d position;    // global frame
  ConeColor color{ConeColor::UNKNOWN};
  int observation_count{0};
  double first_seen{0};
  double last_seen{0};

  // Covariance of position estimate
  Eigen::Matrix3d covariance{Eigen::Matrix3d::Identity() * 0.25};
};

// ─────────────────────────────────────────────
//  Graph node: pose or landmark
// ─────────────────────────────────────────────
enum class NodeType { POSE, LANDMARK };

struct GraphNode {
  int id{-1};
  NodeType type{NodeType::POSE};
  Eigen::VectorXd state;        // 6-vec for pose, 3-vec for landmark
  bool fixed{false};
};

// ─────────────────────────────────────────────
//  Graph edge
// ─────────────────────────────────────────────
enum class EdgeType { ODOMETRY, OBSERVATION, LOOP_CLOSURE };

struct GraphEdge {
  int from_id{-1};
  int to_id{-1};
  EdgeType type{EdgeType::ODOMETRY};
  Eigen::VectorXd measurement;
  Eigen::MatrixXd information;
};

// ─────────────────────────────────────────────
//  SLAM configuration parameters
// ─────────────────────────────────────────────
struct SlamConfig {
  // Sliding window
  int window_size{20};              // max pose nodes in window
  double keyframe_dist{0.5};        // meters between keyframes
  double keyframe_angle{0.2};       // radians (~11 deg)

  // Data association
  double association_dist_threshold{1.5};  // meters
  double mahalanobis_threshold{3.0};       // chi-square
  int min_observations_to_confirm{3};

  // Noise models (standard deviations)
  double odom_noise_x{0.05};
  double odom_noise_y{0.05};
  double odom_noise_z{0.02};
  double odom_noise_roll{0.01};
  double odom_noise_pitch{0.01};
  double odom_noise_yaw{0.03};

  double obs_noise_x{0.1};
  double obs_noise_y{0.1};
  double obs_noise_z{0.05};

  // Optimization
  int g2o_iterations{10};
  bool use_robust_kernel{true};
  double robust_kernel_delta{0.5};
};

}  // namespace cone_slam
