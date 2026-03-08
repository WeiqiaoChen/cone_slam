#pragma once

#include "cone_slam/types.hpp"
#include <vector>
#include <map>
#include <optional>

namespace cone_slam {

// ─────────────────────────────────────────────
//  Result of one data association query
// ─────────────────────────────────────────────
struct AssociationResult {
  int landmark_id{-1};       // -1 means new landmark
  double distance{0.0};
  bool is_new{false};
};

// ─────────────────────────────────────────────
//  DataAssociation
//
//  Nearest-neighbor with Mahalanobis gating.
//  Optionally color-gated: won't match YELLOW
//  cone to BLUE landmark, etc.
// ─────────────────────────────────────────────
class DataAssociation {
public:
  explicit DataAssociation(const SlamConfig& cfg);

  // Associate a detection (in global frame) to existing landmarks.
  // Returns the best match or marks as new.
  AssociationResult associate(
    const Eigen::Vector3d& global_pos,
    ConeColor color,
    const std::map<int, ConeLandmark>& landmarks);

  // Update landmark position with new observation (EKF-style update)
  static void updateLandmark(
    ConeLandmark& lm,
    const Eigen::Vector3d& obs,
    const Eigen::Matrix3d& obs_noise);

private:
  SlamConfig cfg_;

  double mahalanobisDistance(
    const Eigen::Vector3d& obs,
    const ConeLandmark& lm) const;

  bool colorCompatible(ConeColor obs_color, ConeColor lm_color) const;
};

}  // namespace cone_slam
