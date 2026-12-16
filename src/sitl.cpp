#include "nav/sitl.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

namespace nav {

namespace {

double percentile(std::vector<double>& values, double p) {
  if (values.empty()) return 0.0;
  std::sort(values.begin(), values.end());
  const double idx = p * static_cast<double>(values.size() - 1);
  const size_t lo = static_cast<size_t>(std::floor(idx));
  const size_t hi = static_cast<size_t>(std::ceil(idx));
  const double frac = idx - static_cast<double>(lo);
  return values[lo] * (1.0 - frac) + values[hi] * frac;
}

bool check_map_collision(const OccupancyGrid& grid, const Pose2D& pose, double radius) {
  int gx = 0, gy = 0;
  if (!grid.world_to_grid(pose.x, pose.y, gx, gy)) {
    return true;
  }
  const int r_cells = std::max(0, static_cast<int>(std::floor(radius / grid.resolution)));
  for (int dy = -r_cells; dy <= r_cells; ++dy) {
    for (int dx = -r_cells; dx <= r_cells; ++dx) {
      if (!grid.in_bounds(gx + dx, gy + dy)) {
        return true;
      }
      if (grid.at(gx + dx, gy + dy) >= 50) {
        const Vec2 cell_pos = grid.grid_to_world(gx + dx, gy + dy);
        if ((cell_pos - Vec2{pose.x, pose.y}).norm() < radius) {
          return true;
        }
      }
    }
  }
  return false;
}

}  // namespace

SitlScenario make_warehouse_scenario(const std::string& name, uint64_t seed) {
  SitlScenario sc;
  sc.name = name;
  sc.seed = seed;
  sc.start_pose = {1.0, 1.0, 0.0};
  sc.goal = {10.5, 8.5};

  // 12m x 10m warehouse at 0.1m resolution (120 x 100 cells)
  OccupancyGrid grid;
  grid.width = 120;
  grid.height = 100;
  grid.resolution = 0.1;
  grid.origin_x = 0.0;
  grid.origin_y = 0.0;
  grid.data.assign(static_cast<size_t>(grid.width * grid.height), 0);

  auto fill_rect = [&](double x0, double y0, double x1, double y1) {
    for (int y = 0; y < grid.height; ++y) {
      for (int x = 0; x < grid.width; ++x) {
        const Vec2 p = grid.grid_to_world(x, y);
        if (p.x >= x0 && p.x <= x1 && p.y >= y0 && p.y <= y1) {
          grid.set(x, y, 100);
        }
      }
    }
  };

  // Perimeter walls
  fill_rect(0.0, 0.0, 12.0, 0.2);
  fill_rect(0.0, 9.8, 12.0, 10.0);
  fill_rect(0.0, 0.0, 0.2, 10.0);
  fill_rect(11.8, 0.0, 12.0, 10.0);

  // Two warehouse shelving racks forcing an S-curve path
  fill_rect(3.5, 0.2, 4.2, 6.2);
  fill_rect(7.2, 3.8, 7.9, 9.8);

  sc.map = std::move(grid);

  // Known reflective beacons/landmarks around the warehouse
  sc.landmarks = {
      {0, 0.5, 0.5},   {1, 3.0, 9.0},   {2, 6.0, 1.0},
      {3, 6.0, 9.0},   {4, 11.2, 1.0},  {5, 11.2, 9.2},
  };

  return sc;
}

SitlMetrics SitlSimulator::run(const SitlScenario& scenario, const EkfConfig& ekf_cfg,
                               const AStarConfig& astar_cfg,
                               const PurePursuitConfig& pp_cfg) const {
  SitlMetrics metrics;

  AStarPlanner planner(astar_cfg);
  const PlanResult plan =
      planner.plan(scenario.map, {scenario.start_pose.x, scenario.start_pose.y}, scenario.goal);
  if (!plan.success || plan.waypoints.empty()) {
    return metrics;
  }
  metrics.plan_succeeded = true;

  Ekf2D ekf(ekf_cfg);
  ekf.reset(scenario.start_pose);

  PurePursuitController controller(pp_cfg);

  std::mt19937_64 rng(scenario.seed);
  std::normal_distribution<double> n_odom_v(0.0, scenario.odom_v_noise);
  std::normal_distribution<double> n_odom_w(0.0, scenario.odom_omega_noise);
  std::normal_distribution<double> n_imu(0.0, scenario.imu_yaw_noise);
  std::normal_distribution<double> n_range(0.0, scenario.lidar_range_noise);
  std::normal_distribution<double> n_bearing(0.0, scenario.lidar_bearing_noise);
  std::uniform_real_distribution<double> u01(0.0, 1.0);

  Pose2D truth = scenario.start_pose;
  Twist2D actual_twist{0.0, 0.0};
  std::vector<DynamicObstacle> dyn_obs = scenario.dynamic_obstacles;

  const size_t max_steps = static_cast<size_t>(std::ceil(scenario.max_time_s / scenario.dt));
  std::vector<double> loop_latencies_us;
  loop_latencies_us.reserve(max_steps);

  double sq_pos_err_sum = 0.0;
  double sq_head_err_sum = 0.0;

  for (size_t step = 0; step < max_steps; ++step) {
    const double t = static_cast<double>(step) * scenario.dt;

    // 1. Update dynamic obstacles
    for (auto& obs : dyn_obs) {
      obs.pos = obs.pos + obs.vel * scenario.dt;
    }

    // 2. Synthesize noisy sensors from ground truth
    const double imu_yaw_rate = actual_twist.omega + scenario.imu_bias + n_imu(rng);
    const OdomSample odom{
        t,
        actual_twist.v + n_odom_v(rng),
        actual_twist.omega + n_odom_w(rng),
    };

    const bool in_dropout =
        (scenario.lidar_dropout_start_s >= 0.0 && t >= scenario.lidar_dropout_start_s &&
         t <= scenario.lidar_dropout_end_s);

    std::vector<std::pair<LidarLandmarkObs, Landmark>> lidar_batch;
    if (!in_dropout && scenario.lidar_decimation > 0 &&
        (step % static_cast<size_t>(scenario.lidar_decimation) == 0)) {
      for (const auto& lm : scenario.landmarks) {
        const double dx = lm.x - truth.x;
        const double dy = lm.y - truth.y;
        const double true_range = std::hypot(dx, dy);
        if (true_range > scenario.lidar_max_range || true_range < 0.2) {
          continue;
        }
        const double true_bearing = wrap_angle(std::atan2(dy, dx) - truth.theta);
        double meas_range = true_range + n_range(rng);
        if (scenario.lidar_outlier_prob > 0.0 && u01(rng) < scenario.lidar_outlier_prob) {
          meas_range += scenario.lidar_outlier_bias_m;
        }
        LidarLandmarkObs obs{t, lm.id, meas_range, wrap_angle(true_bearing + n_bearing(rng))};
        lidar_batch.emplace_back(obs, lm);
      }
    }

    // 3. Timed EKF + control loop
    const auto t0 = std::chrono::steady_clock::now();

    ekf.predict(scenario.dt, imu_yaw_rate);
    ekf.update_odom(odom);
    for (const auto& [obs, lm] : lidar_batch) {
      ekf.update_lidar_landmark(obs, lm);
    }

    const Pose2D est = ekf.pose();
    Twist2D cmd = controller.compute_command(est, plan.waypoints);

    // Simple reactive safety stop for dynamic obstacles ahead of the robot
    for (const auto& obs : dyn_obs) {
      const double dist = (obs.pos - Vec2{est.x, est.y}).norm() - obs.radius - scenario.robot_radius;
      if (dist < scenario.dynamic_stop_dist) {
        cmd.v = 0.0;
        break;
      }
    }

    const auto t1 = std::chrono::steady_clock::now();
    const double elapsed_us =
        std::chrono::duration<double, std::micro>(t1 - t0).count();
    loop_latencies_us.push_back(elapsed_us);

    // 4. Record estimation error against ground truth
    const double pos_err = std::hypot(est.x - truth.x, est.y - truth.y);
    const double head_err = wrap_angle(est.theta - truth.theta);
    sq_pos_err_sum += pos_err * pos_err;
    sq_head_err_sum += head_err * head_err;
    metrics.max_pos_err_m = std::max(metrics.max_pos_err_m, pos_err);
    metrics.steps = step + 1;
    metrics.duration_s = t + scenario.dt;

    // 5. Check goal reached against ground truth
    if ((Vec2{truth.x, truth.y} - scenario.goal).norm() <= pp_cfg.goal_tolerance) {
      metrics.goal_reached = true;
      break;
    }

    // 6. Step ground-truth differential-drive kinematics (first-order actuator lag)
    const double alpha = 0.35;
    actual_twist.v += alpha * (cmd.v - actual_twist.v);
    actual_twist.omega += alpha * (cmd.omega - actual_twist.omega);

    const double theta_mid = truth.theta + 0.5 * actual_twist.omega * scenario.dt;
    truth.x += actual_twist.v * std::cos(theta_mid) * scenario.dt;
    truth.y += actual_twist.v * std::sin(theta_mid) * scenario.dt;
    truth.theta = wrap_angle(truth.theta + actual_twist.omega * scenario.dt);

    if (check_map_collision(scenario.map, truth, scenario.robot_radius)) {
      metrics.collision = true;
      break;
    }
    for (const auto& obs : dyn_obs) {
      if ((obs.pos - Vec2{truth.x, truth.y}).norm() < (obs.radius + scenario.robot_radius)) {
        metrics.collision = true;
        break;
      }
    }
    if (metrics.collision) {
      break;
    }
  }

  if (metrics.steps > 0) {
    metrics.pos_rmse_m = std::sqrt(sq_pos_err_sum / static_cast<double>(metrics.steps));
    metrics.heading_rmse_deg =
        std::sqrt(sq_head_err_sum / static_cast<double>(metrics.steps)) * (180.0 / kPi);
    metrics.loop_p50_us = percentile(loop_latencies_us, 0.50);
    metrics.loop_p99_us = percentile(loop_latencies_us, 0.99);
  }
  metrics.ekf_stats = ekf.stats();
  return metrics;
}

}  // namespace nav
