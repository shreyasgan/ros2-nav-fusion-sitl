#pragma once

#include <array>
#include <cstddef>
#include "nav/types.hpp"

namespace nav {

constexpr size_t kStateDim = 5;  // [x, y, theta, v, b_omega]

using Vec5 = std::array<double, kStateDim>;
using Mat5 = std::array<std::array<double, kStateDim>, kStateDim>;

struct EkfConfig {
  // Process noise std devs
  double sigma_pos = 0.01;        // m / sqrt(s)
  double sigma_theta = 0.005;     // rad / sqrt(s)
  double sigma_v = 0.15;          // (m/s) / sqrt(s)
  double sigma_gyro_bias = 0.002; // (rad/s) / sqrt(s)

  // Measurement noise std devs
  double sigma_odom_v = 0.05;     // m/s
  double sigma_odom_omega = 0.04; // rad/s
  double sigma_imu_omega = 0.015; // rad/s
  double sigma_lidar_range = 0.08;   // m
  double sigma_lidar_bearing = 0.02; // rad

  // Mahalanobis chi-square gate for 2-DOF LiDAR landmark update (99% = 9.21)
  double mahalanobis_gate_chi2 = 9.21;

  // Valid LiDAR range bounds (m)
  double min_lidar_range = 0.15;
  double max_lidar_range = 25.0;
};

struct EkfStats {
  size_t predict_count = 0;
  size_t odom_updates = 0;
  size_t lidar_updates = 0;
  size_t rejected_lidar_outliers = 0;
  size_t rejected_invalid_samples = 0;
};

class Ekf2D {
 public:
  explicit Ekf2D(const EkfConfig& config = EkfConfig{});

  void reset(const Pose2D& initial_pose, double initial_v = 0.0, double initial_bias = 0.0);

  // Propagate state using IMU yaw-rate measurement over timestep dt (seconds).
  void predict(double dt, double imu_yaw_rate);

  // Fuse wheel odometry linear and angular velocity.
  bool update_odom(const OdomSample& odom);

  // Fuse a 2D LiDAR landmark range/bearing observation with Mahalanobis gating.
  bool update_lidar_landmark(const LidarLandmarkObs& obs, const Landmark& landmark);

  Pose2D pose() const { return {x_[0], x_[1], x_[2]}; }
  double velocity() const { return x_[3]; }
  double gyro_bias() const { return x_[4]; }
  const Vec5& state() const { return x_; }
  const Mat5& covariance() const { return P_; }
  const EkfStats& stats() const { return stats_; }

 private:
  void scalar_update(const Vec5& H, double innovation, double R);

  EkfConfig cfg_;
  Vec5 x_{};
  Mat5 P_{};
  double last_imu_yaw_rate_ = 0.0;
  bool has_imu_ = false;
  EkfStats stats_{};
};

}  // namespace nav
