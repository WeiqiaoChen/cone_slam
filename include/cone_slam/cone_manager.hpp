#pragma once

#include "cone_slam/types.hpp"
#include "cone_slam/data_association.hpp"
#include <map>
#include <vector>

namespace cone_slam {

// ─────────────────────────────────────────────
//  ConeManager
//
//  Maintains the global cone landmark map.
//  Handles creation, update, and retrieval.
// ─────────────────────────────────────────────
class ConeManager {
public:
  explicit ConeManager(const SlamConfig& cfg);

  // Project detections into global frame and associate/add landmarks.
  // Returns list of (landmark_id, global_position) pairs for graph edges.
  std::vector<std::pair<int, Eigen::Vector3d>> processDections(
    const std::vector<ConeDetection>& detections,
    const Pose3D& vehicle_pose,
    double timestamp);

  // Get confirmed landmarks only (observed >= min_observations)
  std::vector<ConeLandmark> getConfirmedLandmarks() const;

  // Get all landmarks (including tentative)
  const std::map<int, ConeLandmark>& getAllLandmarks() const { return landmarks_; }

  // Get landmark by ID
  std::optional<ConeLandmark> getLandmark(int id) const;

  // Update landmark position after graph optimization
  void updateLandmarkPosition(int id, const Eigen::Vector3d& new_pos);

  int landmarkCount() const { return static_cast<int>(landmarks_.size()); }

private:
  SlamConfig cfg_;
  DataAssociation associator_;
  std::map<int, ConeLandmark> landmarks_;
  int next_landmark_id_{0};

  Eigen::Vector3d projectToGlobal(
    const Eigen::Vector3d& local_pos,
    const Pose3D& pose) const;
};

}  // namespace cone_slam
