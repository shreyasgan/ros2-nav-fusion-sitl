# ros2-nav-fusion-sitl

C++20 2D navigation stack and headless Software-in-the-Loop (SITL) simulator for a differential-drive mobile robot.

The core library (`nav_core`) has zero external dependencies so it compiles and runs deterministically in CI or on any Linux machine. A thin ROS 2 `rclcpp` wrapper (`ros2_node/nav_fusion_node.cpp`) and `Dockerfile` expose the same code over `/odom`, `/imu`, `/scan`, and `/cmd_vel`.

## Architecture

```
  /imu (50 Hz)     /odom (50 Hz)     /scan landmarks (10 Hz)
       |                 |                      |
       v                 v                      v
  +----------------------------------------------------+
  |  Ekf2D  (state: [x, y, theta, v, b_omega])         |
  |  - Midpoint prediction + exact 5x5 Jacobian        |
  |  - Joseph-form covariance update                   |
  |  - Mahalanobis chi2 outlier gate (2-DOF, 99%)      |
  +----------------------------------------------------+
                         | Pose2D
                         v
  OccupancyGrid ---> AStarPlanner (8-conn + inflation + LOS prune)
                         | waypoints
                         v
              PurePursuitController (curvature speed limit)
                         | Twist2D (v, omega)
                         v
           /cmd_vel  (or SitlSimulator physics plant)
```

## Build, Test, and Benchmark (Standalone Linux)

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=ON -DBUILD_BENCH=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/sitl_benchmark
```

### ROS 2 Jazzy Build (Docker)

```bash
docker build -t ros2-nav-fusion-sitl .
docker run --rm ros2-nav-fusion-sitl
```

## Measured Benchmark Results

Measured on Linux (`g++ 13.3.0`, `-O3` Release build) across 10 deterministic seeds per scenario (50 total warehouse S-curve missions, 50 Hz EKF + control loop, 10 Hz LiDAR landmark updates):

```text
| Scenario | Goal Rate | Pos RMSE (m) | Heading RMSE (deg) | Max Pos Err (m) | Loop p50 (us) | Loop p99 (us) | Outliers Gated |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `nominal` | 10/10 | 0.0089 | 0.14 | 0.0627 | 0.89 | 4.95 | 0.1 |
| `imu_bias_0.08rad_s` | 10/10 | 0.0089 | 0.14 | 0.0627 | 0.90 | 5.06 | 0.1 |
| `lidar_dropout_5s` | 10/10 | 0.0114 | 0.17 | 0.0627 | 0.89 | 4.52 | 0.0 |
| `lidar_outliers_15pct` | 10/10 | 0.0099 | 0.13 | 0.0638 | 0.89 | 4.62 | 201.3 |
| `dynamic_obstacle` | 10/10 | 0.0089 | 0.14 | 0.0627 | 0.90 | 5.06 | 0.1 |
```

Test suite verification (`ctest --test-dir build --output-on-failure`):

```text
1/3 Test #1: test_ekf .........................   Passed    0.01 sec
2/3 Test #2: test_planner .....................   Passed    0.01 sec
3/3 Test #3: test_sitl_integration ............   Passed    0.05 sec

100% tests passed, 0 tests failed out of 3
```

## Key Trade-Offs

- **5-State EKF vs. Particle Filter (AMCL):** EKF runs in ~1 us per step with deterministic memory and latency, and directly estimates gyro bias `b_omega`. The trade-off is unimodal Gaussian belief: it cannot recover from a kidnapped-robot jump without an external relocalizer.
- **Pure Pursuit vs. MPPI / DWA:** Pure Pursuit is simple to tune and deterministic, with curvature-based speed limiting (`v <= sqrt(a_lat_max / |kappa|)`) to prevent corner overshoot. It does not optimize around dynamic obstacles on its own; dynamic obstacles are handled here by a reactive proximity stop.
- **Grid Resolution vs. Planning Latency:** At 0.1 m resolution on a 12 m x 10 m map (12,000 cells), 8-connected A* with obstacle inflation and line-of-sight pruning completes in under 2 ms. Finer grids (e.g., 0.02 m) scale quadratically in cell count and would require hierarchical or incremental replanning (D* Lite).

## Edge Cases and Failure Modes

- **Heading wrap seam (`±pi`):** Both the predicted heading state and LiDAR bearing innovation are wrapped into `[-pi, pi]`. Without wrapping the bearing innovation, crossing `±pi` creates a `2*pi` residual that either trips the Mahalanobis gate or corrupts heading.
- **NaN / out-of-range sensor returns:** `Ekf2D` rejects non-finite `dt`, IMU, odometry, and LiDAR values as well as ranges outside `[min_lidar_range, max_lidar_range]` before touching the state or covariance.
- **Pure Pursuit backward root:** On sparse line-of-sight-pruned paths, circle-segment intersection has two roots. Accepting only the forward root `t1 >= best_t` prevents the controller from locking onto a point behind the robot near vertices.
- **Covariance numerical drift:** All measurement updates use the Joseph form `P = (I - K H) P (I - K H)^T + K R K^T` to preserve symmetry and positive semi-definiteness.

See [DESIGN_NOTES.md](DESIGN_NOTES.md) for a concise Q&A walkthrough of the architecture and design choices.
