#pragma once

#include "cone_slam/types.hpp"
#include <deque>
#include <set>
#include <vector>

namespace cone_slam {

// ─────────────────────────────────────────────
//  SlidingWindow
//
//  Maintains a bounded window of recent pose
//  nodes for local graph optimization.
//  Marginalizes old poses out of the window.
// ─────────────────────────────────────────────
class SlidingWindow {
public:
  explicit SlidingWindow(const SlamConfig& cfg);

  // Add a new pose node. Returns true if it qualifies as keyframe.
  bool addPose(int node_id, const Pose3D& pose);

  // Check if we should add a new keyframe
  bool isKeyframe(const Pose3D& pose) const;

  // Get all pose node IDs currently in window
  std::vector<int> getWindowPoseIds() const;

  // Get the oldest pose ID in window (anchor / marginalized)
  int getAnchorId() const;

  // Get the latest pose
  std::optional<Pose3D> getLatestPose() const;

  // Get pose by node ID
  std::optional<Pose3D> getPose(int node_id) const;

  // Number of poses in current window
  int size() const { return static_cast<int>(window_.size()); }

  bool empty() const { return window_.empty(); }

  // Get all active landmark IDs visible from window poses
  std::set<int>& getActiveLandmarkIds() { return active_landmark_ids_; }
  void addActiveLandmark(int id) { active_landmark_ids_.insert(id); }

private:
  SlamConfig cfg_;

  struct WindowEntry {
    int node_id;
    Pose3D pose;
  };

  std::deque<WindowEntry> window_;
  std::set<int> active_landmark_ids_;

  double poseDist(const Pose3D& a, const Pose3D& b) const;
  double poseAngleDiff(const Pose3D& a, const Pose3D& b) const;
};

}  // namespace cone_slam
