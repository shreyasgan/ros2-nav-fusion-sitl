#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace nav {

constexpr double kPi = 3.14159265358979323846;

struct Vec2 {
  double x = 0.0;
  double y = 0.0;

  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
  Vec2 operator*(double s) const { return {x * s, y * s}; }

  double norm() const { return std::hypot(x, y); }
};

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;  // radians
};

struct Twist2D {
  double v = 0.0;      // linear velocity (m/s)
  double omega = 0.0;  // angular velocity (rad/s)
};

struct OdomSample {
  double timestamp_s = 0.0;
  double v = 0.0;
  double omega = 0.0;
};

struct ImuSample {
  double timestamp_s = 0.0;
  double yaw_rate = 0.0;  // rad/s
};

struct LidarLandmarkObs {
  double timestamp_s = 0.0;
  int landmark_id = -1;
  double range = 0.0;    // meters
  double bearing = 0.0;  // radians in robot frame
};

struct Landmark {
  int id = 0;
  double x = 0.0;
  double y = 0.0;
};

struct OccupancyGrid {
  int width = 0;
  int height = 0;
  double resolution = 0.1;  // meters per cell
  double origin_x = 0.0;
  double origin_y = 0.0;
  // 0 = free, 100 = occupied, -1 = unknown
  std::vector<int8_t> data;

  bool in_bounds(int gx, int gy) const {
    return gx >= 0 && gx < width && gy >= 0 && gy < height;
  }

  int index(int gx, int gy) const { return gy * width + gx; }

  int8_t at(int gx, int gy) const { return data[static_cast<size_t>(index(gx, gy))]; }

  void set(int gx, int gy, int8_t val) { data[static_cast<size_t>(index(gx, gy))] = val; }

  bool world_to_grid(double wx, double wy, int& gx, int& gy) const {
    gx = static_cast<int>(std::floor((wx - origin_x) / resolution));
    gy = static_cast<int>(std::floor((wy - origin_y) / resolution));
    return in_bounds(gx, gy);
  }

  Vec2 grid_to_world(int gx, int gy) const {
    return {
        origin_x + (static_cast<double>(gx) + 0.5) * resolution,
        origin_y + (static_cast<double>(gy) + 0.5) * resolution,
    };
  }
};

inline double wrap_angle(double a) {
  a = std::fmod(a + kPi, 2.0 * kPi);
  if (a < 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

inline bool is_finite(double v) { return std::isfinite(v); }

}  // namespace nav
