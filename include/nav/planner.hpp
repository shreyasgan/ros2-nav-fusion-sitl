#pragma once

#include <vector>
#include "nav/types.hpp"

namespace nav {

struct AStarConfig {
  double inflation_radius_m = 0.30;
  int8_t occupied_threshold = 50;
  bool allow_unknown = false;
  bool simplify_path = true;
};

struct PlanResult {
  bool success = false;
  std::vector<Vec2> waypoints;
  size_t expanded_nodes = 0;
};

// Inflate occupied cells by inflation_radius_m in grid space.
OccupancyGrid inflate_occupancy_grid(const OccupancyGrid& grid, double inflation_radius_m,
                                     int8_t occupied_threshold = 50);

class AStarPlanner {
 public:
  explicit AStarPlanner(const AStarConfig& config = AStarConfig{});

  PlanResult plan(const OccupancyGrid& grid, const Vec2& start, const Vec2& goal) const;

 private:
  bool line_of_sight(const OccupancyGrid& grid, int x0, int y0, int x1, int y1) const;
  bool is_traversable(const OccupancyGrid& grid, int gx, int gy) const;

  AStarConfig cfg_;
};

struct PurePursuitConfig {
  double lookahead_dist = 0.65;      // m
  double max_linear_vel = 1.0;       // m/s
  double min_linear_vel = 0.12;      // m/s
  double max_angular_vel = 1.6;      // rad/s
  double max_lateral_accel = 0.65;   // m/s^2 for curvature speed limiting
  double goal_tolerance = 0.20;      // m
  double slowdown_dist = 0.80;       // m
};

class PurePursuitController {
 public:
  explicit PurePursuitController(const PurePursuitConfig& config = PurePursuitConfig{});

  bool goal_reached(const Pose2D& pose, const std::vector<Vec2>& path) const;

  Twist2D compute_command(const Pose2D& pose, const std::vector<Vec2>& path) const;

 private:
  PurePursuitConfig cfg_;
};

}  // namespace nav
