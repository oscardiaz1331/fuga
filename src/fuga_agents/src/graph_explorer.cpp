#include "fuga_agents/graph_explorer.hpp"

#include <chrono>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>

namespace fuga_agents
{
GraphExplorer::GraphExplorer()
: FugaAgent("graph_explorer")
{
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", 10, [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {
      // The pose of now with the rays of before would bend the walls while turning
      scan_ = std::move(msg);
      scan_odom_ = odom_;
    });
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
      const auto & q = msg.pose.pose.orientation;
      odom_ = policy::Pose{
        msg.pose.pose.position.x, msg.pose.pose.position.y,
        tf2::getYaw(tf2::Quaternion(q.x, q.y, q.z, q.w))};
    });
  cmd_vel_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  // Node clock: with use_sim_time it ticks in simulated time, like driver.py
  timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::duration<double>(policy::kPeriod), [this] {step();});
}

void GraphExplorer::do_step()
{
  if (!scan_ || !scan_odom_) {return;}  // Sensors not up yet
  const auto target = driver_.target();
  const int restarts = driver_.restarts();
  const auto & action = policy::kActions[driver_.act(
      *scan_odom_,
      policy::sample_rays(scan_->ranges, scan_->angle_min, scan_->angle_increment))];
  if (driver_.target() != target) {
    const auto & pose = driver_.pose();
    RCLCPP_DEBUG(
      get_logger(), "En (%.2f, %.2f, %.2f), voy a la celda (%ld, %ld); %zu visitadas",
      pose.x, pose.y, pose.yaw, driver_.target().first, driver_.target().second,
      driver_.graph().visited());
  }
  if (driver_.restarts() != restarts) {
    RCLCPP_WARN(get_logger(), "No quedan celdas por visitar: vuelvo a explorar");
  }
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = action.linear;
  cmd.angular.z = action.angular;
  cmd_vel_->publish(cmd);
}
}  // namespace fuga_agents
