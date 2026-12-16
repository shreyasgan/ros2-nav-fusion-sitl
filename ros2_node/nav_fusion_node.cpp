#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "nav/ekf.hpp"
#include "nav/planner.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using namespace std::chrono_literals;

class NavFusionNode : public rclcpp::Node {
 public:
  NavFusionNode() : Node("nav_fusion_node"), ekf_(), controller_() {
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::SensorDataQoS(),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { on_odom(*msg); });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) { on_imu(*msg); });

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) { on_scan(*msg); });

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // Default straight-line demo path until a global plan is received
    path_ = {{0.0, 0.0}, {5.0, 0.0}};

    timer_ = create_wall_timer(20ms, [this]() { on_control_tick(); });
    RCLCPP_INFO(get_logger(), "nav_fusion_node started (50 Hz EKF + Pure Pursuit)");
  }

 private:
  void on_imu(const sensor_msgs::msg::Imu& msg) {
    const double t = rclcpp::Time(msg.header.stamp).seconds();
    if (has_last_imu_) {
      const double dt = t - last_imu_t_;
      if (dt > 0.0 && dt < 0.25) {
        ekf_.predict(dt, msg.angular_velocity.z);
      }
    }
    last_imu_t_ = t;
    has_last_imu_ = true;
  }

  void on_odom(const nav_msgs::msg::Odometry& msg) {
    const double t = rclcpp::Time(msg.header.stamp).seconds();
    ekf_.update_odom({t, msg.twist.twist.linear.x, msg.twist.twist.angular.z});
  }

  void on_scan(const sensor_msgs::msg::LaserScan& msg) {
    // Extract closest valid return for obstacle proximity check
    double min_r = msg.range_max;
    for (float r : msg.ranges) {
      if (std::isfinite(r) && r >= msg.range_min && r <= msg.range_max) {
        min_r = std::min(min_r, static_cast<double>(r));
      }
    }
    min_scan_range_ = min_r;
  }

  void on_control_tick() {
    const nav::Pose2D pose = ekf_.pose();
    nav::Twist2D cmd = controller_.compute_command(pose, path_);
    if (min_scan_range_ < 0.45) {
      cmd.v = 0.0;
    }

    geometry_msgs::msg::Twist out;
    out.linear.x = cmd.v;
    out.angular.z = cmd.omega;
    cmd_pub_->publish(out);
  }

  nav::Ekf2D ekf_;
  nav::PurePursuitController controller_;
  std::vector<nav::Vec2> path_;
  double last_imu_t_ = 0.0;
  bool has_last_imu_ = false;
  double min_scan_range_ = 10.0;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<NavFusionNode>());
  rclcpp::shutdown();
  return 0;
}
