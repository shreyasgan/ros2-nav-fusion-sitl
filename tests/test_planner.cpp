#include "test_util.hpp"
#include <cmath>
#include <iostream>
#include "nav/planner.hpp"

using namespace nav;

static OccupancyGrid make_simple_grid() {
  OccupancyGrid g;
  g.width = 50;
  g.height = 50;
  g.resolution = 0.1;  // 5m x 5m
  g.origin_x = 0.0;
  g.origin_y = 0.0;
  g.data.assign(static_cast<size_t>(g.width * g.height), 0);

  // Vertical wall at x=2.5m from y=0.0m to y=3.5m
  for (int y = 0; y < 35; ++y) {
    g.set(25, y, 100);
  }
  return g;
}

static void test_inflation_and_astar_around_wall() {
  const OccupancyGrid g = make_simple_grid();
  const OccupancyGrid inflated = inflate_occupancy_grid(g, 0.3);
  REQUIRE(inflated.at(23, 15) == 100);
  REQUIRE(inflated.at(10, 15) == 0);

  AStarPlanner planner;
  const PlanResult res = planner.plan(g, {0.5, 1.0}, {4.5, 1.0});
  REQUIRE(res.success);
  REQUIRE(res.waypoints.size() >= 3);

  // Path must go above y=3.5m to clear the wall
  double max_y = 0.0;
  for (const auto& wp : res.waypoints) {
    max_y = std::max(max_y, wp.y);
  }
  REQUIRE(max_y > 3.7);
}

static void test_astar_blocked_goal() {
  OccupancyGrid g = make_simple_grid();
  // Close the wall completely across the map
  for (int y = 0; y < g.height; ++y) {
    g.set(25, y, 100);
  }
  AStarPlanner planner;
  const PlanResult res = planner.plan(g, {0.5, 1.0}, {4.5, 1.0});
  REQUIRE(!res.success);
  REQUIRE(res.waypoints.empty());
}

static void test_pure_pursuit_curvature_speed_limit() {
  PurePursuitConfig cfg;
  cfg.lookahead_dist = 0.8;
  cfg.max_linear_vel = 1.0;
  cfg.max_lateral_accel = 0.5;
  PurePursuitController ctrl(cfg);

  // Straight path -> full speed, zero omega
  const std::vector<Vec2> straight = {{0.0, 0.0}, {5.0, 0.0}};
  const Twist2D cmd_straight = ctrl.compute_command({0.0, 0.0, 0.0}, straight);
  REQUIRE(cmd_straight.v > 0.95);
  REQUIRE(std::abs(cmd_straight.omega) < 1e-3);

  // Sharp left turn -> reduced speed and positive omega
  const std::vector<Vec2> sharp_left = {{0.0, 0.0}, {0.3, 0.7}, {0.3, 2.0}};
  const Twist2D cmd_turn = ctrl.compute_command({0.0, 0.0, 0.0}, sharp_left);
  REQUIRE(cmd_turn.v < cmd_straight.v);
  REQUIRE(cmd_turn.omega > 0.3);

  // At goal -> zero velocity
  const Twist2D cmd_done = ctrl.compute_command({5.0, 0.0, 0.0}, straight);
  REQUIRE(cmd_done.v == 0.0 && cmd_done.omega == 0.0);
}

int main() {
  test_inflation_and_astar_around_wall();
  test_astar_blocked_goal();
  test_pure_pursuit_curvature_speed_limit();
  std::cout << "[PASS] test_planner\n";
  return 0;
}
