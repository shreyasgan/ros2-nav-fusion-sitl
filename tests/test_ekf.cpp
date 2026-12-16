#include "test_util.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include "nav/ekf.hpp"

using namespace nav;

static void test_straight_line_and_bias_estimation() {
  Ekf2D ekf;
  ekf.reset({0.0, 0.0, 0.0}, 0.0, 0.0);

  const double true_bias = 0.12;  // rad/s
  const double dt = 0.02;
  for (int i = 0; i < 250; ++i) {
    // Robot drives straight at v=1.0 m/s, omega=0.0 rad/s, but IMU has constant bias
    ekf.predict(dt, true_bias);
    ekf.update_odom({i * dt, 1.0, 0.0});
  }

  REQUIRE(std::abs(ekf.velocity() - 1.0) < 0.05);
  REQUIRE(std::abs(ekf.gyro_bias() - true_bias) < 0.015);
  REQUIRE(std::abs(ekf.pose().x - 5.0) < 0.35);
}

static void test_heading_wrap_seam_lidar_update() {
  Ekf2D ekf;
  // Heading just below +pi
  ekf.reset({0.0, 0.0, kPi - 0.02}, 0.0, 0.0);
  ekf.predict(0.05, 1.0);  // crosses +pi into -pi region

  REQUIRE(ekf.pose().theta <= kPi && ekf.pose().theta >= -kPi);

  // Landmark directly behind robot at (-4.0, 0.0)
  const Landmark lm{0, -4.0, 0.0};
  const double true_bearing = wrap_angle(std::atan2(0.0, -4.0) - ekf.pose().theta);
  const bool accepted = ekf.update_lidar_landmark({0.05, 0, 4.0, true_bearing}, lm);
  REQUIRE(accepted);
  REQUIRE(std::abs(ekf.pose().x) < 0.1);
}

static void test_mahalanobis_outlier_and_nan_rejection() {
  Ekf2D ekf;
  ekf.reset({1.0, 1.0, 0.0}, 0.5, 0.0);
  const Landmark lm{0, 5.0, 1.0};

  // True range is 4.0m; inject a 9.0m spike -> should be gated out
  const bool outlier_accepted = ekf.update_lidar_landmark({0.1, 0, 9.0, 0.0}, lm);
  REQUIRE(!outlier_accepted);
  REQUIRE(ekf.stats().rejected_lidar_outliers == 1);

  // NaN and out-of-range inputs should be rejected without poisoning state
  const double nan = std::numeric_limits<double>::quiet_NaN();
  REQUIRE(!ekf.update_lidar_landmark({0.2, 0, nan, 0.0}, lm));
  REQUIRE(!ekf.update_lidar_landmark({0.2, 0, 0.05, 0.0}, lm));   // below min_lidar_range
  REQUIRE(!ekf.update_lidar_landmark({0.2, 0, 50.0, 0.0}, lm));   // above max_lidar_range
  REQUIRE(!ekf.update_odom({0.2, nan, 0.0}));
  ekf.predict(0.02, nan);

  REQUIRE(std::isfinite(ekf.pose().x));
  REQUIRE(std::isfinite(ekf.pose().y));
  REQUIRE(std::isfinite(ekf.pose().theta));
  REQUIRE(ekf.stats().rejected_invalid_samples == 5);
}

int main() {
  test_straight_line_and_bias_estimation();
  test_heading_wrap_seam_lidar_update();
  test_mahalanobis_outlier_and_nan_rejection();
  std::cout << "[PASS] test_ekf\n";
  return 0;
}
