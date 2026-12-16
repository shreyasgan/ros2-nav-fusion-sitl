#include "nav/ekf.hpp"

#include <cmath>

namespace nav {

namespace {

Mat5 identity5() {
  Mat5 I{};
  for (size_t i = 0; i < kStateDim; ++i) {
    I[i][i] = 1.0;
  }
  return I;
}

Mat5 matmul5(const Mat5& A, const Mat5& B) {
  Mat5 C{};
  for (size_t i = 0; i < kStateDim; ++i) {
    for (size_t k = 0; k < kStateDim; ++k) {
      const double aik = A[i][k];
      if (aik == 0.0) continue;
      for (size_t j = 0; j < kStateDim; ++j) {
        C[i][j] += aik * B[k][j];
      }
    }
  }
  return C;
}

Mat5 transpose5(const Mat5& A) {
  Mat5 T{};
  for (size_t i = 0; i < kStateDim; ++i) {
    for (size_t j = 0; j < kStateDim; ++j) {
      T[i][j] = A[j][i];
    }
  }
  return T;
}

}  // namespace

Ekf2D::Ekf2D(const EkfConfig& config) : cfg_(config) {
  reset(Pose2D{});
}

void Ekf2D::reset(const Pose2D& initial_pose, double initial_v, double initial_bias) {
  x_ = {initial_pose.x, initial_pose.y, wrap_angle(initial_pose.theta), initial_v, initial_bias};
  P_ = {};
  P_[0][0] = 0.05;
  P_[1][1] = 0.05;
  P_[2][2] = 0.02;
  P_[3][3] = 0.10;
  P_[4][4] = 0.05;
  last_imu_yaw_rate_ = 0.0;
  has_imu_ = false;
  stats_ = {};
}

void Ekf2D::predict(double dt, double imu_yaw_rate) {
  if (!is_finite(dt) || !is_finite(imu_yaw_rate) || dt <= 0.0) {
    ++stats_.rejected_invalid_samples;
    return;
  }

  last_imu_yaw_rate_ = imu_yaw_rate;
  has_imu_ = true;

  const double theta = x_[2];
  const double v = x_[3];
  const double b_omega = x_[4];
  const double omega = imu_yaw_rate - b_omega;
  const double theta_mid = theta + 0.5 * omega * dt;
  const double c = std::cos(theta_mid);
  const double s = std::sin(theta_mid);

  // Midpoint kinematic propagation
  x_[0] += v * c * dt;
  x_[1] += v * s * dt;
  x_[2] = wrap_angle(x_[2] + omega * dt);

  // Jacobian F = d(f)/d(x)
  Mat5 F = identity5();
  F[0][2] = -v * s * dt;
  F[0][3] = c * dt;
  F[0][4] = 0.5 * v * s * dt * dt;

  F[1][2] = v * c * dt;
  F[1][3] = s * dt;
  F[1][4] = -0.5 * v * c * dt * dt;

  F[2][4] = -dt;

  // P = F P F^T + Q
  const Mat5 FP = matmul5(F, P_);
  P_ = matmul5(FP, transpose5(F));

  P_[0][0] += cfg_.sigma_pos * cfg_.sigma_pos * dt;
  P_[1][1] += cfg_.sigma_pos * cfg_.sigma_pos * dt;
  P_[2][2] += (cfg_.sigma_theta * cfg_.sigma_theta + cfg_.sigma_imu_omega * cfg_.sigma_imu_omega * dt) * dt;
  P_[3][3] += cfg_.sigma_v * cfg_.sigma_v * dt;
  P_[4][4] += cfg_.sigma_gyro_bias * cfg_.sigma_gyro_bias * dt;

  ++stats_.predict_count;
}

void Ekf2D::scalar_update(const Vec5& H, double innovation, double R) {
  Vec5 PHt{};
  for (size_t i = 0; i < kStateDim; ++i) {
    double sum = 0.0;
    for (size_t j = 0; j < kStateDim; ++j) {
      sum += P_[i][j] * H[j];
    }
    PHt[i] = sum;
  }

  double S = R;
  for (size_t i = 0; i < kStateDim; ++i) {
    S += H[i] * PHt[i];
  }
  if (!is_finite(S) || S <= 1e-12) {
    return;
  }

  Vec5 K{};
  for (size_t i = 0; i < kStateDim; ++i) {
    K[i] = PHt[i] / S;
    x_[i] += K[i] * innovation;
  }
  x_[2] = wrap_angle(x_[2]);

  // Joseph-form covariance update: P = (I - K H) P (I - K H)^T + K R K^T
  Mat5 I_KH = identity5();
  for (size_t i = 0; i < kStateDim; ++i) {
    for (size_t j = 0; j < kStateDim; ++j) {
      I_KH[i][j] -= K[i] * H[j];
    }
  }
  Mat5 P_new = matmul5(matmul5(I_KH, P_), transpose5(I_KH));
  for (size_t i = 0; i < kStateDim; ++i) {
    for (size_t j = 0; j < kStateDim; ++j) {
      P_new[i][j] += K[i] * R * K[j];
    }
  }
  P_ = P_new;
}

bool Ekf2D::update_odom(const OdomSample& odom) {
  if (!is_finite(odom.v) || !is_finite(odom.omega)) {
    ++stats_.rejected_invalid_samples;
    return false;
  }

  // Update linear velocity state v
  const Vec5 H_v = {0.0, 0.0, 0.0, 1.0, 0.0};
  scalar_update(H_v, odom.v - x_[3], cfg_.sigma_odom_v * cfg_.sigma_odom_v);

  // Observe gyro bias using (imu_yaw_rate - odom.omega) when IMU is active
  if (has_imu_) {
    const Vec5 H_b = {0.0, 0.0, 0.0, 0.0, 1.0};
    const double z_bias = last_imu_yaw_rate_ - odom.omega;
    const double R_bias =
        cfg_.sigma_odom_omega * cfg_.sigma_odom_omega + cfg_.sigma_imu_omega * cfg_.sigma_imu_omega;
    scalar_update(H_b, z_bias - x_[4], R_bias);
  }

  ++stats_.odom_updates;
  return true;
}

bool Ekf2D::update_lidar_landmark(const LidarLandmarkObs& obs, const Landmark& landmark) {
  if (!is_finite(obs.range) || !is_finite(obs.bearing) || !is_finite(landmark.x) ||
      !is_finite(landmark.y)) {
    ++stats_.rejected_invalid_samples;
    return false;
  }
  if (obs.range < cfg_.min_lidar_range || obs.range > cfg_.max_lidar_range) {
    ++stats_.rejected_invalid_samples;
    return false;
  }

  const double dx = landmark.x - x_[0];
  const double dy = landmark.y - x_[1];
  const double q = dx * dx + dy * dy;
  if (q < 1e-6) {
    return false;
  }
  const double r_pred = std::sqrt(q);
  const double b_pred = wrap_angle(std::atan2(dy, dx) - x_[2]);

  // 2x5 measurement Jacobian
  std::array<Vec5, 2> H{};
  H[0] = {-dx / r_pred, -dy / r_pred, 0.0, 0.0, 0.0};
  H[1] = {dy / q, -dx / q, -1.0, 0.0, 0.0};

  const double y0 = obs.range - r_pred;
  const double y1 = wrap_angle(obs.bearing - b_pred);

  // PHt (5x2)
  double PHt[kStateDim][2]{};
  for (size_t i = 0; i < kStateDim; ++i) {
    for (size_t r = 0; r < 2; ++r) {
      double sum = 0.0;
      for (size_t j = 0; j < kStateDim; ++j) {
        sum += P_[i][j] * H[r][j];
      }
      PHt[i][r] = sum;
    }
  }

  // S = H P H^T + R (2x2)
  const double R00 = cfg_.sigma_lidar_range * cfg_.sigma_lidar_range;
  const double R11 = cfg_.sigma_lidar_bearing * cfg_.sigma_lidar_bearing;
  double S00 = R00;
  double S01 = 0.0;
  double S11 = R11;
  for (size_t j = 0; j < kStateDim; ++j) {
    S00 += H[0][j] * PHt[j][0];
    S01 += H[0][j] * PHt[j][1];
    S11 += H[1][j] * PHt[j][1];
  }

  const double det = S00 * S11 - S01 * S01;
  if (!is_finite(det) || det <= 1e-12) {
    ++stats_.rejected_invalid_samples;
    return false;
  }
  const double invS00 = S11 / det;
  const double invS01 = -S01 / det;
  const double invS11 = S00 / det;

  // Mahalanobis distance squared
  const double d2 = y0 * (invS00 * y0 + invS01 * y1) + y1 * (invS01 * y0 + invS11 * y1);
  if (!is_finite(d2) || d2 > cfg_.mahalanobis_gate_chi2) {
    ++stats_.rejected_lidar_outliers;
    return false;
  }

  // Kalman gain K = P H^T S^{-1} (5x2)
  double K[kStateDim][2]{};
  for (size_t i = 0; i < kStateDim; ++i) {
    K[i][0] = PHt[i][0] * invS00 + PHt[i][1] * invS01;
    K[i][1] = PHt[i][0] * invS01 + PHt[i][1] * invS11;
    x_[i] += K[i][0] * y0 + K[i][1] * y1;
  }
  x_[2] = wrap_angle(x_[2]);

  // Joseph-form covariance update
  Mat5 I_KH = identity5();
  for (size_t i = 0; i < kStateDim; ++i) {
    for (size_t j = 0; j < kStateDim; ++j) {
      I_KH[i][j] -= K[i][0] * H[0][j] + K[i][1] * H[1][j];
    }
  }
  Mat5 P_new = matmul5(matmul5(I_KH, P_), transpose5(I_KH));
  for (size_t i = 0; i < kStateDim; ++i) {
    for (size_t j = 0; j < kStateDim; ++j) {
      P_new[i][j] += K[i][0] * R00 * K[j][0] + K[i][1] * R11 * K[j][1];
    }
  }
  P_ = P_new;

  ++stats_.lidar_updates;
  return true;
}

}  // namespace nav
