#include "cone_slam/graph_slam.hpp"
#include <g2o/core/block_solver.h>
#include <g2o/core/optimization_algorithm_levenberg.h>
#include <g2o/solvers/cholmod/linear_solver_cholmod.h>
#include <g2o/types/slam3d/vertex_se3.h>
#include <g2o/types/slam3d/vertex_pointxyz.h>
#include <g2o/types/slam3d/edge_se3.h>
#include <g2o/types/slam3d/edge_se3_pointxyz.h>
#include <g2o/core/robust_kernel_impl.h>
#include <stdexcept>

namespace cone_slam {

// ─── Setup ────────────────────────────────────────────────

GraphSlam::GraphSlam(const SlamConfig& cfg) : cfg_(cfg) {
  setupOptimizer();
}

void GraphSlam::setupOptimizer() {
  optimizer_ = std::make_unique<g2o::SparseOptimizer>();
  optimizer_->setVerbose(false);

  // Block solver: SE3 poses (6 DOF) + PointXYZ landmarks (3 DOF)
  using BlockSolverType = g2o::BlockSolver<g2o::BlockSolverTraits<6, 3>>;
  using LinearSolverType = g2o::LinearSolverCholmod<BlockSolverType::PoseMatrixType>;

  auto linear_solver = std::make_unique<LinearSolverType>();
  linear_solver->setBlockOrdering(false);

  auto block_solver = std::make_unique<BlockSolverType>(std::move(linear_solver));
  auto algorithm    = new g2o::OptimizationAlgorithmLevenberg(std::move(block_solver));

  optimizer_->setAlgorithm(algorithm);
}

// ─── Node management ──────────────────────────────────────

int GraphSlam::addPoseVertex(const Pose3D& pose, bool fixed) {
  auto* v = new g2o::VertexSE3();
  int vid = next_pose_vertex_id_++;
  v->setId(vid);
  v->setFixed(fixed);

  // Convert Pose3D to Isometry3d
  Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
  iso.linear() = pose.rotation();
  iso.translation() = pose.translation();
  v->setEstimate(iso);

  optimizer_->addVertex(v);
  pose_vertex_map_[vid] = vid;
  return vid;
}

int GraphSlam::addLandmarkVertex(int landmark_id, const Eigen::Vector3d& pos) {
  auto* v = new g2o::VertexPointXYZ();
  int vid = next_landmark_vertex_id_++;
  v->setId(vid);
  v->setFixed(false);
  v->setMarginalized(true);   // marginalize landmarks in Schur complement
  v->setEstimate(pos);

  optimizer_->addVertex(v);
  landmark_vertex_map_[landmark_id] = vid;
  return vid;
}

// ─── Edge management ──────────────────────────────────────

void GraphSlam::addOdometryEdge(
    int from_id, int to_id,
    const Pose3D& from_pose, const Pose3D& to_pose)
{
  auto* e = new g2o::EdgeSE3();
  e->setVertex(0, optimizer_->vertex(from_id));
  e->setVertex(1, optimizer_->vertex(to_id));

  // Relative transform: T_rel = T_from^{-1} * T_to
  Eigen::Isometry3d T_from = Eigen::Isometry3d::Identity();
  T_from.linear()      = from_pose.rotation();
  T_from.translation() = from_pose.translation();

  Eigen::Isometry3d T_to = Eigen::Isometry3d::Identity();
  T_to.linear()      = to_pose.rotation();
  T_to.translation() = to_pose.translation();

  Eigen::Isometry3d T_rel = T_from.inverse() * T_to;
  e->setMeasurement(T_rel);
  e->setInformation(buildOdomInformation());

  optimizer_->addEdge(e);
}

void GraphSlam::addObservationEdge(
    int pose_node_id, int landmark_node_id,
    const Eigen::Vector3d& measurement)
{
  auto* e = new g2o::EdgeSE3PointXYZ();
  e->setVertex(0, optimizer_->vertex(pose_node_id));
  e->setVertex(1, optimizer_->vertex(landmark_node_id));
  e->setMeasurement(measurement);
  e->setInformation(buildObsInformation());

  // Robust Huber kernel to handle outlier detections
  if (cfg_.use_robust_kernel) {
    auto* rk = new g2o::RobustKernelHuber();
    rk->setDelta(cfg_.robust_kernel_delta);
    e->setRobustKernel(rk);
  }

  optimizer_->addEdge(e);
}

// ─── Optimization ─────────────────────────────────────────

void GraphSlam::optimize(
    const std::vector<int>& active_pose_ids,
    const std::set<int>& active_landmark_ids)
{
  // Mark which vertices are active in this window
  for (auto* v : optimizer_->activeVertices()) {
    v->setFixed(true);
  }

  // Unfix window poses
  for (int id : active_pose_ids) {
    auto* v = optimizer_->vertex(id);
    if (v) v->setFixed(false);
  }

  // Unfix active landmarks
  for (int lm_id : active_landmark_ids) {
    auto it = landmark_vertex_map_.find(lm_id);
    if (it != landmark_vertex_map_.end()) {
      auto* v = optimizer_->vertex(it->second);
      if (v) v->setFixed(false);
    }
  }

  // Fix anchor (oldest pose in window) to prevent gauge freedom
  if (!active_pose_ids.empty()) {
    auto* anchor = optimizer_->vertex(active_pose_ids.front());
    if (anchor) anchor->setFixed(true);
  }

  optimizer_->initializeOptimization();
  optimizer_->optimize(cfg_.g2o_iterations);
}

// ─── Result retrieval ─────────────────────────────────────

Pose3D GraphSlam::getOptimizedPose(int node_id) const {
  auto* v = dynamic_cast<g2o::VertexSE3*>(optimizer_->vertex(node_id));
  if (!v) throw std::runtime_error("Pose vertex not found: " + std::to_string(node_id));

  const Eigen::Isometry3d& iso = v->estimate();
  Pose3D p;
  p.x = iso.translation().x();
  p.y = iso.translation().y();
  p.z = iso.translation().z();

  Eigen::Vector3d euler = iso.rotation().eulerAngles(2, 1, 0);  // ZYX
  p.yaw   = euler(0);
  p.pitch = euler(1);
  p.roll  = euler(2);
  return p;
}

Eigen::Vector3d GraphSlam::getOptimizedLandmark(int node_id) const {
  auto* v = dynamic_cast<g2o::VertexPointXYZ*>(optimizer_->vertex(node_id));
  if (!v) throw std::runtime_error("Landmark vertex not found");
  return v->estimate();
}

int GraphSlam::getLandmarkVertexId(int landmark_id) const {
  auto it = landmark_vertex_map_.find(landmark_id);
  if (it == landmark_vertex_map_.end()) return -1;
  return it->second;
}

bool GraphSlam::hasLandmarkVertex(int landmark_id) const {
  return landmark_vertex_map_.count(landmark_id) > 0;
}

// ─── Information matrices ─────────────────────────────────

Eigen::Matrix<double,6,6> GraphSlam::buildOdomInformation() const {
  Eigen::Matrix<double,6,6> info = Eigen::Matrix<double,6,6>::Zero();
  info(0,0) = 1.0 / (cfg_.odom_noise_x     * cfg_.odom_noise_x);
  info(1,1) = 1.0 / (cfg_.odom_noise_y     * cfg_.odom_noise_y);
  info(2,2) = 1.0 / (cfg_.odom_noise_z     * cfg_.odom_noise_z);
  info(3,3) = 1.0 / (cfg_.odom_noise_roll  * cfg_.odom_noise_roll);
  info(4,4) = 1.0 / (cfg_.odom_noise_pitch * cfg_.odom_noise_pitch);
  info(5,5) = 1.0 / (cfg_.odom_noise_yaw   * cfg_.odom_noise_yaw);
  return info;
}

Eigen::Matrix3d GraphSlam::buildObsInformation() const {
  Eigen::Matrix3d info = Eigen::Matrix3d::Zero();
  info(0,0) = 1.0 / (cfg_.obs_noise_x * cfg_.obs_noise_x);
  info(1,1) = 1.0 / (cfg_.obs_noise_y * cfg_.obs_noise_y);
  info(2,2) = 1.0 / (cfg_.obs_noise_z * cfg_.obs_noise_z);
  return info;
}

}  // namespace cone_slam
