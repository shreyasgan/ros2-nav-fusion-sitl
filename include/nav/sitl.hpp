#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include "nav/ekf.hpp"
#include "nav/planner.hpp"
#include "nav/types.hpp"

namespace nav {

struct DynamicObstacle {
  Vec2 pos{};
  Vec2 vel{};
  double radius = 0.25;
};

struct SitlScenario {
  std::string name = "nominal";
  uint64_t seed = 42;
  double dt = 0.02;         // 50 Hz
  double max_time_s = 35.0;

  Pose2D start_pose{1.0, 1.0, 0.0};
  Vec2 goal{10.5, 8.5};
  OccupancyGrid map;
  std::vector<Landmark> landmarks;
  std::vector<DynamicObstacle> dynamic_obstacles;

  // Sensor noise and fault injection
  double odom_v_noise = 0.03;
  double odom_omega_noise = 0.02;
  double imu_yaw_noise = 0.01;
  double imu_bias = 0.0;  // rad/s
  double lidar_range_noise = 0.05;
  double lidar_bearing_noise = 0.015;
  double lidar_max_range = 15.0;
  int lidar_decimation = 5;  // 10 Hz LiDAR at 50 Hz loop

  double lidar_dropout_start_s = -1.0;
  double lidar_dropout_end_s = -1.0;
  double lidar_outlier_prob = 0.0;
  double lidar_outlier_bias_m = 4.0;

  double robot_radius = 0.22;
  double dynamic_stop_dist = 0.75;
};

struct SitlMetrics {
  bool plan_succeeded = false;
  bool goal_reached = false;
  bool collision = false;
  double duration_s = 0.0;
  double pos_rmse_m = 0.0;
  double max_pos_err_m = 0.0;
  double heading_rmse_deg = 0.0;
  double loop_p50_us = 0.0;
  double loop_p99_us = 0.0;
  size_t steps = 0;
  EkfStats ekf_stats{};
};

SitlScenario make_warehouse_scenario(const std::string& name = "nominal", uint64_t seed = 42);

class SitlSimulator {
 public:
  SitlMetrics run(const SitlScenario& scenario, const EkfConfig& ekf_cfg = EkfConfig{},
                  const AStarConfig& astar_cfg = AStarConfig{},
                  const PurePursuitConfig& pp_cfg = PurePursuitConfig{}) const;
};

}  // namespace nav
