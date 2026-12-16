#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#include "nav/sitl.hpp"

using namespace nav;

struct ScenarioSummary {
  std::string name;
  int runs = 0;
  int goals_reached = 0;
  int collisions = 0;
  double mean_pos_rmse_m = 0.0;
  double mean_heading_rmse_deg = 0.0;
  double worst_pos_err_m = 0.0;
  double mean_p50_us = 0.0;
  double mean_p99_us = 0.0;
  double mean_outliers_gated = 0.0;
};

static ScenarioSummary run_batch(const std::string& name, int num_seeds,
                                 void (*configure)(SitlScenario&)) {
  SitlSimulator sim;
  ScenarioSummary s;
  s.name = name;
  s.runs = num_seeds;

  for (int i = 0; i < num_seeds; ++i) {
    SitlScenario sc = make_warehouse_scenario(name, 100 + static_cast<uint64_t>(i));
    configure(sc);
    const SitlMetrics m = sim.run(sc);
    if (m.goal_reached) ++s.goals_reached;
    if (m.collision) ++s.collisions;
    s.mean_pos_rmse_m += m.pos_rmse_m;
    s.mean_heading_rmse_deg += m.heading_rmse_deg;
    if (m.max_pos_err_m > s.worst_pos_err_m) s.worst_pos_err_m = m.max_pos_err_m;
    s.mean_p50_us += m.loop_p50_us;
    s.mean_p99_us += m.loop_p99_us;
    s.mean_outliers_gated += static_cast<double>(m.ekf_stats.rejected_lidar_outliers);
  }

  const double denom = static_cast<double>(num_seeds);
  s.mean_pos_rmse_m /= denom;
  s.mean_heading_rmse_deg /= denom;
  s.mean_p50_us /= denom;
  s.mean_p99_us /= denom;
  s.mean_outliers_gated /= denom;
  return s;
}

int main() {
  constexpr int kSeeds = 10;

  std::vector<ScenarioSummary> results;
  results.push_back(run_batch("nominal", kSeeds, [](SitlScenario&) {}));
  results.push_back(run_batch("imu_bias_0.08rad_s", kSeeds, [](SitlScenario& sc) {
    sc.imu_bias = 0.08;
  }));
  results.push_back(run_batch("lidar_dropout_5s", kSeeds, [](SitlScenario& sc) {
    sc.lidar_dropout_start_s = 6.0;
    sc.lidar_dropout_end_s = 11.0;
  }));
  results.push_back(run_batch("lidar_outliers_15pct", kSeeds, [](SitlScenario& sc) {
    sc.lidar_outlier_prob = 0.15;
    sc.lidar_outlier_bias_m = 4.0;
  }));
  results.push_back(run_batch("dynamic_obstacle", kSeeds, [](SitlScenario& sc) {
    sc.dynamic_obstacles.push_back({{5.6, 8.2}, {0.0, -0.35}, 0.25});
  }));

  std::cout << "| Scenario | Goal Rate | Pos RMSE (m) | Heading RMSE (deg) | Max Pos Err (m) | Loop p50 (us) | Loop p99 (us) | Outliers Gated |\n";
  std::cout << "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |\n";
  std::cout << std::fixed;
  for (const auto& r : results) {
    std::cout << "| `" << r.name << "` | " << r.goals_reached << "/" << r.runs << " | "
              << std::setprecision(4) << r.mean_pos_rmse_m << " | "
              << std::setprecision(2) << r.mean_heading_rmse_deg << " | "
              << std::setprecision(4) << r.worst_pos_err_m << " | "
              << std::setprecision(2) << r.mean_p50_us << " | "
              << std::setprecision(2) << r.mean_p99_us << " | "
              << std::setprecision(1) << r.mean_outliers_gated << " |\n";
  }
  return 0;
}
