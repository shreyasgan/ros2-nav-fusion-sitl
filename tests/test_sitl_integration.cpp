#include "test_util.hpp"
#include <iostream>
#include "nav/sitl.hpp"

using namespace nav;

static void test_nominal_mission() {
  SitlSimulator sim;
  const SitlScenario sc = make_warehouse_scenario("nominal", 42);
  const SitlMetrics m = sim.run(sc);

  REQUIRE(m.plan_succeeded);
  REQUIRE(m.goal_reached);
  REQUIRE(!m.collision);
  REQUIRE(m.pos_rmse_m < 0.15);
  REQUIRE(m.heading_rmse_deg < 3.0);
}

static void test_imu_bias_mission() {
  SitlSimulator sim;
  SitlScenario sc = make_warehouse_scenario("imu_bias", 43);
  sc.imu_bias = 0.08;  // rad/s constant gyro drift
  const SitlMetrics m = sim.run(sc);

  REQUIRE(m.plan_succeeded);
  REQUIRE(m.goal_reached);
  REQUIRE(!m.collision);
  REQUIRE(m.pos_rmse_m < 0.20);
}

static void test_lidar_dropout_mission() {
  SitlSimulator sim;
  SitlScenario sc = make_warehouse_scenario("lidar_dropout", 44);
  sc.lidar_dropout_start_s = 6.0;
  sc.lidar_dropout_end_s = 11.0;  // 5-second total LiDAR blackout
  const SitlMetrics m = sim.run(sc);

  REQUIRE(m.plan_succeeded);
  REQUIRE(m.goal_reached);
  REQUIRE(!m.collision);
  REQUIRE(m.pos_rmse_m < 0.30);
}

static void test_lidar_outliers_mission() {
  SitlSimulator sim;
  SitlScenario sc = make_warehouse_scenario("lidar_outliers", 45);
  sc.lidar_outlier_prob = 0.15;
  sc.lidar_outlier_bias_m = 4.0;
  const SitlMetrics m = sim.run(sc);

  REQUIRE(m.plan_succeeded);
  REQUIRE(m.goal_reached);
  REQUIRE(!m.collision);
  REQUIRE(m.ekf_stats.rejected_lidar_outliers > 0);
  REQUIRE(m.pos_rmse_m < 0.20);
}

int main() {
  test_nominal_mission();
  test_imu_bias_mission();
  test_lidar_dropout_mission();
  test_lidar_outliers_mission();
  std::cout << "[PASS] test_sitl_integration\n";
  return 0;
}
