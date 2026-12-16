#include "nav/planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>

namespace nav {

OccupancyGrid inflate_occupancy_grid(const OccupancyGrid& grid, double inflation_radius_m,
                                     int8_t occupied_threshold) {
  OccupancyGrid out = grid;
  if (inflation_radius_m <= 0.0 || grid.resolution <= 0.0) {
    return out;
  }

  const int r_cells = static_cast<int>(std::ceil(inflation_radius_m / grid.resolution));
  const double r2 = inflation_radius_m * inflation_radius_m;

  std::vector<std::pair<int, int>> offsets;
  for (int dy = -r_cells; dy <= r_cells; ++dy) {
    for (int dx = -r_cells; dx <= r_cells; ++dx) {
      const double dist2 = (dx * grid.resolution) * (dx * grid.resolution) +
                           (dy * grid.resolution) * (dy * grid.resolution);
      if (dist2 <= r2) {
        offsets.emplace_back(dx, dy);
      }
    }
  }

  for (int y = 0; y < grid.height; ++y) {
    for (int x = 0; x < grid.width; ++x) {
      if (grid.at(x, y) >= occupied_threshold) {
        for (const auto& [dx, dy] : offsets) {
          const int nx = x + dx;
          const int ny = y + dy;
          if (out.in_bounds(nx, ny)) {
            out.set(nx, ny, 100);
          }
        }
      }
    }
  }
  return out;
}

AStarPlanner::AStarPlanner(const AStarConfig& config) : cfg_(config) {}

bool AStarPlanner::is_traversable(const OccupancyGrid& grid, int gx, int gy) const {
  if (!grid.in_bounds(gx, gy)) {
    return false;
  }
  const int8_t cell = grid.at(gx, gy);
  if (cell < 0) {
    return cfg_.allow_unknown;
  }
  return cell < cfg_.occupied_threshold;
}

bool AStarPlanner::line_of_sight(const OccupancyGrid& grid, int x0, int y0, int x1, int y1) const {
  int dx = std::abs(x1 - x0);
  int dy = std::abs(y1 - y0);
  int sx = (x0 < x1) ? 1 : -1;
  int sy = (y0 < y1) ? 1 : -1;
  int err = dx - dy;

  int x = x0;
  int y = y0;
  while (true) {
    if (!is_traversable(grid, x, y)) {
      return false;
    }
    if (x == x1 && y == y1) {
      break;
    }
    const int e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      x += sx;
    }
    if (e2 < dx) {
      err += dx;
      y += sy;
    }
  }
  return true;
}

PlanResult AStarPlanner::plan(const OccupancyGrid& grid, const Vec2& start,
                              const Vec2& goal) const {
  PlanResult result;
  if (grid.width <= 0 || grid.height <= 0 || grid.data.empty()) {
    return result;
  }

  const OccupancyGrid inflated =
      inflate_occupancy_grid(grid, cfg_.inflation_radius_m, cfg_.occupied_threshold);

  int sx = 0, sy = 0, gx = 0, gy = 0;
  if (!inflated.world_to_grid(start.x, start.y, sx, sy) ||
      !inflated.world_to_grid(goal.x, goal.y, gx, gy)) {
    return result;
  }
  if (!is_traversable(inflated, sx, sy) || !is_traversable(inflated, gx, gy)) {
    return result;
  }

  const size_t n_cells = static_cast<size_t>(inflated.width * inflated.height);
  const int start_idx = inflated.index(sx, sy);
  const int goal_idx = inflated.index(gx, gy);

  std::vector<double> g_score(n_cells, std::numeric_limits<double>::infinity());
  std::vector<int> came_from(n_cells, -1);
  std::vector<uint8_t> closed(n_cells, 0);

  auto heuristic = [gx, gy](int x, int y) {
    const double dx = std::abs(x - gx);
    const double dy = std::abs(y - gy);
    const double dmin = std::min(dx, dy);
    const double dmax = std::max(dx, dy);
    return (dmax - dmin) + std::sqrt(2.0) * dmin;
  };

  struct OpenNode {
    double f;
    int idx;
    bool operator>(const OpenNode& o) const { return f > o.f; }
  };

  std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open;
  g_score[static_cast<size_t>(start_idx)] = 0.0;
  open.push({heuristic(sx, sy), start_idx});

  static constexpr int kDirs[8][2] = {
      {1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1},
  };
  static constexpr double kStepCost[8] = {
      1.0, 1.0, 1.0, 1.0, 1.41421356237, 1.41421356237, 1.41421356237, 1.41421356237,
  };

  bool found = false;
  while (!open.empty()) {
    const OpenNode cur = open.top();
    open.pop();

    if (closed[static_cast<size_t>(cur.idx)]) {
      continue;
    }
    closed[static_cast<size_t>(cur.idx)] = 1;
    ++result.expanded_nodes;

    if (cur.idx == goal_idx) {
      found = true;
      break;
    }

    const int cx = cur.idx % inflated.width;
    const int cy = cur.idx / inflated.width;

    for (int d = 0; d < 8; ++d) {
      const int nx = cx + kDirs[d][0];
      const int ny = cy + kDirs[d][1];
      if (!is_traversable(inflated, nx, ny)) {
        continue;
      }
      // Prevent corner-cutting through diagonal obstacles
      if (d >= 4 && (!is_traversable(inflated, cx + kDirs[d][0], cy) ||
                     !is_traversable(inflated, cx, cy + kDirs[d][1]))) {
        continue;
      }

      const int n_idx = inflated.index(nx, ny);
      if (closed[static_cast<size_t>(n_idx)]) {
        continue;
      }

      const double tentative_g = g_score[static_cast<size_t>(cur.idx)] + kStepCost[d];
      if (tentative_g < g_score[static_cast<size_t>(n_idx)]) {
        g_score[static_cast<size_t>(n_idx)] = tentative_g;
        came_from[static_cast<size_t>(n_idx)] = cur.idx;
        open.push({tentative_g + heuristic(nx, ny), n_idx});
      }
    }
  }

  if (!found) {
    return result;
  }

  std::vector<std::pair<int, int>> grid_path;
  for (int cur = goal_idx; cur != -1; cur = came_from[static_cast<size_t>(cur)]) {
    grid_path.emplace_back(cur % inflated.width, cur / inflated.width);
  }
  std::reverse(grid_path.begin(), grid_path.end());

  if (cfg_.simplify_path && grid_path.size() > 2) {
    std::vector<std::pair<int, int>> pruned;
    pruned.push_back(grid_path.front());
    size_t anchor = 0;
    while (anchor + 1 < grid_path.size()) {
      size_t farthest = anchor + 1;
      for (size_t probe = grid_path.size() - 1; probe > anchor + 1; --probe) {
        if (line_of_sight(inflated, grid_path[anchor].first, grid_path[anchor].second,
                          grid_path[probe].first, grid_path[probe].second)) {
          farthest = probe;
          break;
        }
      }
      pruned.push_back(grid_path[farthest]);
      anchor = farthest;
    }
    grid_path = std::move(pruned);
  }

  result.waypoints.reserve(grid_path.size());
  for (const auto& [px, py] : grid_path) {
    result.waypoints.push_back(inflated.grid_to_world(px, py));
  }
  if (!result.waypoints.empty()) {
    result.waypoints.front() = start;
    result.waypoints.back() = goal;
  }
  result.success = true;
  return result;
}

PurePursuitController::PurePursuitController(const PurePursuitConfig& config) : cfg_(config) {}

bool PurePursuitController::goal_reached(const Pose2D& pose,
                                         const std::vector<Vec2>& path) const {
  if (path.empty()) {
    return true;
  }
  const Vec2 diff = path.back() - Vec2{pose.x, pose.y};
  return diff.norm() <= cfg_.goal_tolerance;
}

Twist2D PurePursuitController::compute_command(const Pose2D& pose,
                                               const std::vector<Vec2>& path) const {
  if (path.empty() || goal_reached(pose, path)) {
    return {0.0, 0.0};
  }

  const Vec2 pos{pose.x, pose.y};

  // Find closest point on any path segment
  size_t best_seg = 0;
  double best_t = 0.0;
  double best_dist = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const Vec2 a = path[i];
    const Vec2 b = path[i + 1];
    const Vec2 ab = b - a;
    const double len2 = ab.x * ab.x + ab.y * ab.y;
    double t = 0.0;
    if (len2 > 1e-9) {
      t = std::clamp(((pos.x - a.x) * ab.x + (pos.y - a.y) * ab.y) / len2, 0.0, 1.0);
    }
    const Vec2 proj = a + ab * t;
    const double d = (proj - pos).norm();
    if (d < best_dist) {
      best_dist = d;
      best_seg = i;
      best_t = t;
    }
  }

  // Walk forward from best_seg to find forward lookahead circle intersection
  Vec2 target = path[std::min(best_seg + 1, path.size() - 1)];
  for (size_t i = best_seg; i + 1 < path.size(); ++i) {
    const Vec2 a = path[i];
    const Vec2 b = path[i + 1];
    const Vec2 d = b - a;
    const Vec2 f = a - pos;

    const double A = d.x * d.x + d.y * d.y;
    if (A < 1e-9) continue;
    const double B = 2.0 * (f.x * d.x + f.y * d.y);
    const double C = f.x * f.x + f.y * f.y - cfg_.lookahead_dist * cfg_.lookahead_dist;
    const double disc = B * B - 4.0 * A * C;
    if (disc >= 0.0) {
      const double sqrt_disc = std::sqrt(disc);
      const double t1 = (-B + sqrt_disc) / (2.0 * A);
      const double min_t = (i == best_seg) ? best_t : 0.0;
      if (t1 >= min_t && t1 <= 1.0) {
        target = a + d * t1;
        break;
      }
    }
  }

  // Transform target into robot body frame
  const double dx = target.x - pose.x;
  const double dy = target.y - pose.y;
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  const double x_local = c * dx + s * dy;
  const double y_local = -s * dx + c * dy;

  const double L2 = x_local * x_local + y_local * y_local;
  if (L2 < 1e-6) {
    return {0.0, 0.0};
  }

  // If target is behind the robot, turn in place toward it
  if (x_local < 0.0) {
    const double heading_err = std::atan2(y_local, x_local);
    const double omega = std::clamp(2.0 * heading_err, -cfg_.max_angular_vel, cfg_.max_angular_vel);
    return {0.0, omega};
  }

  const double kappa = 2.0 * y_local / L2;
  double v = cfg_.max_linear_vel;

  // Curvature-based speed limiting: a_lat = v^2 * |kappa| <= max_lateral_accel
  if (std::abs(kappa) > 1e-4) {
    const double v_curv = std::sqrt(cfg_.max_lateral_accel / std::abs(kappa));
    v = std::min(v, v_curv);
  }

  // Approach slowdown near goal
  const double dist_to_goal = (path.back() - pos).norm();
  if (dist_to_goal < cfg_.slowdown_dist) {
    v = std::min(v, cfg_.max_linear_vel * (dist_to_goal / cfg_.slowdown_dist));
  }
  v = std::clamp(v, cfg_.min_linear_vel, cfg_.max_linear_vel);

  const double omega = std::clamp(v * kappa, -cfg_.max_angular_vel, cfg_.max_angular_vel);
  return {v, omega};
}

}  // namespace nav
