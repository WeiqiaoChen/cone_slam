#include "cone_slam/data_association.hpp"
#include <cmath>
#include <limits>

namespace cone_slam {

DataAssociation::DataAssociation(const SlamConfig& cfg)
  : cfg_(cfg) {}

AssociationResult DataAssociation::associate(
    const Eigen::Vector3d& global_pos,
    ConeColor color,
    const std::map<int, ConeLandmark>& landmarks)
{
  AssociationResult result;
  result.is_new = true;

  double best_dist = std::numeric_limits<double>::max();

  for (const auto& [id, lm] : landmarks) {
    // Color gating: skip incompatible color pairs
    if (!colorCompatible(color, lm.color)) continue;

    // Euclidean pre-filter (fast reject)
    double eucl = (global_pos - lm.position).norm();
    if (eucl > cfg_.association_dist_threshold) continue;

    // Mahalanobis distance (proper gating)
    double mah = mahalanobisDistance(global_pos, lm);
    if (mah < cfg_.mahalanobis_threshold && mah < best_dist) {
      best_dist = mah;
      result.landmark_id = id;
      result.distance = eucl;
      result.is_new = false;
    }
  }

  return result;
}

void DataAssociation::updateLandmark(
    ConeLandmark& lm,
    const Eigen::Vector3d& obs,
    const Eigen::Matrix3d& obs_noise)
{
  // EKF update step:  P_new = (I - K*H) * P,  x_new = x + K*(z - x)
  // For a direct position observation, H = I
  Eigen::Matrix3d S = lm.covariance + obs_noise;
  Eigen::Matrix3d K = lm.covariance * S.inverse();

  lm.position = lm.position + K * (obs - lm.position);
  lm.covariance = (Eigen::Matrix3d::Identity() - K) * lm.covariance;
  lm.observation_count++;
}

// ─── private helpers ───────────────────────────────────────

double DataAssociation::mahalanobisDistance(
    const Eigen::Vector3d& obs,
    const ConeLandmark& lm) const
{
  Eigen::Vector3d diff = obs - lm.position;
  // Use only x-y for distance (z is less reliable from camera)
  Eigen::Matrix2d cov2d = lm.covariance.block<2,2>(0,0);
  Eigen::Vector2d diff2d = diff.head<2>();

  // Add small regularizer for numerical stability
  Eigen::Matrix2d S = cov2d + Eigen::Matrix2d::Identity() * 1e-6;
  double mah_sq = diff2d.transpose() * S.inverse() * diff2d;
  return std::sqrt(std::max(0.0, mah_sq));
}

bool DataAssociation::colorCompatible(ConeColor obs_color, ConeColor lm_color) const {
  // UNKNOWN is always compatible (could be anything)
  if (obs_color == ConeColor::UNKNOWN || lm_color == ConeColor::UNKNOWN) return true;
  return obs_color == lm_color;
}

}  // namespace cone_slam
