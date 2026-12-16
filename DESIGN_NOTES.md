# Design Notes

Short technical Q&A covering the main design decisions in `ros2-nav-fusion-sitl`.

## 1. Why include gyro bias `b_omega` in the EKF state?

Low-cost MEMS IMUs have a non-zero yaw-rate bias that drifts with temperature. If `b_omega` is omitted, a 0.08 rad/s bias integrates to ~23 degrees of heading error during a 5-second LiDAR blackout. By augmenting the state to `[x, y, theta, v, b_omega]` and observing `(imu_yaw_rate - odom.omega)` during odometry updates, the filter tracks `b_omega` continuously and keeps heading RMSE under 0.2 deg even with biased IMU data.

## 2. Why use Joseph-form covariance updates instead of `P = (I - K H) P`?

In floating-point arithmetic, `(I - K H) P` can lose symmetry or develop small negative eigenvalues after thousands of updates, especially when measurement noise `R` is small relative to `P`. The Joseph form `(I - K H) P (I - K H)^T + K R K^T` is a sum of two symmetric positive semi-definite terms, so `P` stays well-conditioned. For a 5x5 matrix, the extra multiplications cost less than 0.2 microseconds.

## 3. How does the Mahalanobis gate handle LiDAR outliers?

Before applying a 2D range/bearing update, the filter computes the normalized innovation squared `d^2 = y^T S^{-1} y` where `S = H P H^T + R`. For 2 degrees of freedom, the 99% chi-square threshold is `9.21`. Returns with `d^2 > 9.21` (such as multipath reflections or misassociated landmarks) are discarded. In the `lidar_outliers_15pct` benchmark, this gated ~201 corrupted returns per run while keeping position RMSE at 0.0099 m.

## 4. Why line-of-sight pruning on the A* path?

8-connected grid A* produces staircase headings (multiples of 45 degrees). Feeding a dense staircase directly into Pure Pursuit causes unnecessary steering chatter. A greedy Bresenham line-of-sight pass over the inflated grid reduces the path to minimal straight segments while guaranteeing every segment stays outside the inflated obstacle boundary.

## 5. What happens if the robot encounters a dynamic obstacle?

The global A* plan is static. In the current stack, a reactive proximity check zeroes linear velocity when a dynamic obstacle enters `dynamic_stop_dist` of the robot. For a production warehouse robot, the next step would be a local rolling-window costmap with DWA or MPPI to steer around slow-moving obstacles instead of waiting for them to clear.

## 6. Why keep `nav_core` independent of ROS 2?

Decoupling the math, planner, and SITL physics from `rclcpp` lets unit tests and 50-run Monte Carlo benchmarks execute in ~0.1 seconds with zero middleware overhead or timing jitter. The ROS 2 node in `ros2_node/nav_fusion_node.cpp` is strictly an I/O adapter that maps ROS messages to `nav_core` structs.
