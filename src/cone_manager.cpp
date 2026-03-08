#include "cone_slam/cone_manager.hpp"
#include <cmath>

namespace cone_slam {

ConeManager::ConeManager(const SlamConfig& cfg)
  : cfg_(cfg), associator_(cfg) {}

std::vector<std::pair<int, Eigen::Vector3d>> ConeManager::processDections(
    const std::vector<ConeDetection>& detections,
    const Pose3D& vehicle_pose,
    double timestamp)
{
  std::vector<std::pair<int, Eigen::Vector3d>> result;

  // Observation noise matrix
  Eigen::Matrix3d obs_noise = Eigen::Matrix3d::Zero();
  obs_noise(0,0) = cfg_.obs_noise_x * cfg_.obs_noise_x;
  obs_noise(1,1) = cfg_.obs_noise_y * cfg_.obs_noise_y;
  obs_noise(2,2) = cfg_.obs_noise_z * cfg_.obs_noise_z;

  for (const auto& det : detections) {
    // 1. Project detection to global frame
    Eigen::Vector3d global_pos = projectToGlobal(det.position, vehicle_pose);

    // 2. Associate with existing landmarks
    auto assoc = associator_.associate(global_pos, det.color, landmarks_);

    int lm_id = -1;

    if (assoc.is_new) {
      // 3a. Create new landmark
      ConeLandmark lm;
      lm.id = next_landmark_id_++;
      lm.position = global_pos;
      lm.color = det.color;
      lm.observation_count = 1;
      lm.first_seen = timestamp;
      lm.last_seen = timestamp;
      // Initial covariance: high uncertainty
      lm.covariance = obs_noise * 4.0;

      landmarks_[lm.id] = lm;
      lm_id = lm.id;
    } else {
      // 3b. Update existing landmark
      lm_id = assoc.landmark_id;
      auto& lm = landmarks_[lm_id];
      DataAssociation::updateLandmark(lm, global_pos, obs_noise);

      // Update color if was unknown
      if (lm.color == ConeColor::UNKNOWN && det.color != ConeColor::UNKNOWN) {
        lm.color = det.color;
      }
      lm.last_seen = timestamp;
    }

    result.emplace_back(lm_id, global_pos);
  }

  return result;
}

std::vector<ConeLandmark> ConeManager::getConfirmedLandmarks() const {
  std::vector<ConeLandmark> confirmed;
  for (const auto& [id, lm] : landmarks_) {
    if (lm.observation_count >= cfg_.min_observations_to_confirm) {
      confirmed.push_back(lm);
    }
  }
  return confirmed;
}

std::optional<ConeLandmark> ConeManager::getLandmark(int id) const {
  auto it = landmarks_.find(id);
  if (it != landmarks_.end()) return it->second;
  return std::nullopt;
}

void ConeManager::updateLandmarkPosition(int id, const Eigen::Vector3d& new_pos) {
  auto it = landmarks_.find(id);
  if (it != landmarks_.end()) {
    it->second.position = new_pos;
  }
}

// ─── private ──────────────────────────────────────────────

Eigen::Vector3d ConeManager::projectToGlobal(
    const Eigen::Vector3d& local_pos,
    const Pose3D& pose) const
{
  // T_global = R * p_local + t
  return pose.rotation() * local_pos + pose.translation();
}

}  // namespace cone_slam
