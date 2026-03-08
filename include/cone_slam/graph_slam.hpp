#pragma once

#include "cone_slam/types.hpp"
#include "cone_slam/sliding_window.hpp"
#include "cone_slam/cone_manager.hpp"

// g2o headers
#include <g2o/core/sparse_optimizer.h>
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/core/robust_kernel_impl.h>
#include <g2o/solvers/cholmod/linear_solver_cholmod.h>
#include <g2o/types/slam2d/types_slam2d.h>
#include <g2o/types/slam3d/types_slam3d.h>

#include <memory>
#include <map>
#include <vector>

namespace cone_slam {

// ─────────────────────────────────────────────
//  GraphSlam
//
//  Core Graph-Based SLAM engine.
//  - Maintains g2o optimizer
//  - Adds pose nodes and landmark nodes
//  - Adds odometry edges and observation edges
//  - Runs sliding window optimization
//  - Retrieves optimized poses and landmarks
// ─────────────────────────────────────────────
class GraphSlam {
public:
  explicit GraphSlam(const SlamConfig& cfg);
  ~GraphSlam() = default;

  // ── Node management ────────────────────────
  // Add a pose vertex; returns assigned node ID
  int addPoseVertex(const Pose3D& pose, bool fixed = false);

  // Add a landmark vertex; returns node ID
  int addLandmarkVertex(int landmark_id, const Eigen::Vector3d& pos);

  // ── Edge management ────────────────────────
  // Add odometry edge between two pose nodes
  void addOdometryEdge(int from_id, int to_id,
                       const Pose3D& from_pose, const Pose3D& to_pose);

  // Add observation edge: pose → landmark
  void addObservationEdge(int pose_node_id, int landmark_node_id,
                          const Eigen::Vector3d& measurement);

  // ── Optimization ───────────────────────────
  // Run g2o optimization on current window
  void optimize(const std::vector<int>& active_pose_ids,
                const std::set<int>& active_landmark_ids);

  // ── Result retrieval ───────────────────────
  Pose3D getOptimizedPose(int node_id) const;
  Eigen::Vector3d getOptimizedLandmark(int node_id) const;

  // Map: landmark_id → g2o vertex ID
  int getLandmarkVertexId(int landmark_id) const;
  bool hasLandmarkVertex(int landmark_id) const;

  int getPoseVertexCount() const { return next_pose_vertex_id_; }

private:
  SlamConfig cfg_;

  std::unique_ptr<g2o::SparseOptimizer> optimizer_;

  // Counters for unique vertex IDs
  int next_pose_vertex_id_{0};
  int next_landmark_vertex_id_{100000};  // offset to avoid collision

  // landmark_id → g2o vertex ID
  std::map<int, int> landmark_vertex_map_;

  // g2o pose vertex ID → node index
  std::map<int, int> pose_vertex_map_;

  void setupOptimizer();

  // Build information matrices from config noise
  Eigen::Matrix<double,6,6> buildOdomInformation() const;
  Eigen::Matrix3d buildObsInformation() const;
};

}  // namespace cone_slam
