#pragma once

#include <optional>

#include "fuga_agents/fuga_agent.hpp"
#include "fuga_agents/graph_driver.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace fuga_agents
{
// Explores the cells of the maze, always to the nearest one not visited, with /scan and
// /odom only: no SLAM, no Nav2. Every policy::kPeriod s it does one GraphDriver step
class GraphExplorer : public FugaAgent
{
public:
  GraphExplorer();

private:
  void do_step() override;

  policy::GraphDriver driver_;
  std::optional<policy::Pose> odom_;       // From the spawn, the start cell centre
  std::optional<policy::Pose> scan_odom_;  // odom_ when scan_ arrived
  sensor_msgs::msg::LaserScan::SharedPtr scan_;

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace fuga_agents
