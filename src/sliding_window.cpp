#include "cone_slam/sliding_window.hpp"
#include <cmath>

namespace cone_slam {

SlidingWindow::SlidingWindow(const SlamConfig& cfg)
  : cfg_(cfg) {}

bool SlidingWindow::addPose(int node_id, const Pose3D& pose) {
  if (!isKeyframe(pose) && !window_.empty()) {
    return false;  // Not a keyframe; skip
  }

  WindowEntry entry{node_id, pose};
  window_.push_back(entry);

  // Evict oldest pose if window exceeds max size
  if (static_cast<int>(window_.size()) > cfg_.window_size) {
    window_.pop_front();
  }

  return true;
}

bool SlidingWindow::isKeyframe(const Pose3D& pose) const {
  if (window_.empty()) return true;

  const Pose3D& last = window_.back().pose;
  double dist  = poseDist(pose, last);
  double angle = poseAngleDiff(pose, last);

  return (dist >= cfg_.keyframe_dist) || (angle >= cfg_.keyframe_angle);
}

std::vector<int> SlidingWindow::getWindowPoseIds() const {
  std::vector<int> ids;
  ids.reserve(window_.size());
  for (const auto& entry : window_) {
    ids.push_back(entry.node_id);
  }
  return ids;
}

int SlidingWindow::getAnchorId() const {
  if (window_.empty()) return -1;
  return window_.front().node_id;
}

std::optional<Pose3D> SlidingWindow::getLatestPose() const {
  if (window_.empty()) return std::nullopt;
  return window_.back().pose;
}

std::optional<Pose3D> SlidingWindow::getPose(int node_id) const {
  for (const auto& e : window_) {
    if (e.node_id == node_id) return e.pose;
  }
  return std::nullopt;
}

// ─── private ──────────────────────────────────────────────

double SlidingWindow::poseDist(const Pose3D& a, const Pose3D& b) const {
  double dx = a.x - b.x;
  double dy = a.y - b.y;
  return std::sqrt(dx*dx + dy*dy);
}

double SlidingWindow::poseAngleDiff(const Pose3D& a, const Pose3D& b) const {
  double diff = a.yaw - b.yaw;
  // Normalize to [-pi, pi]
  while (diff >  M_PI) diff -= 2*M_PI;
  while (diff < -M_PI) diff += 2*M_PI;
  return std::abs(diff);
}

}  // namespace cone_slam
