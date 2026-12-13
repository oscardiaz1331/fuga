#pragma once

#include <memory>
#include <optional>
#include <random>

#include "fuga_agents/fuga_agent.hpp"
#include "fuga_agents/policy_model.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace fuga_agents
{
// Learned policy (N9): every kPeriod s, scan + yaw -> ONNX model -> one of kActions.
// Trained in the 2D environment of tools/fuga_rl. Parameter model_path: the .onnx
// (default: share/fuga_agents/models/policy.onnx). Parameter stochastic (default true):
// sample the action as in training; false takes the most likely one
class PolicyAgent : public FugaAgent
{
public:
  PolicyAgent();

private:
  void do_step() override;

  std::unique_ptr<policy::PolicyModel> model_;
  bool stochastic_;
  std::mt19937 rng_{std::random_device{}()};
  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  policy::TremauxMarks marks_;
  std::optional<float> yaw_;        // From odom
  double x_ = 0.0, y_ = 0.0;        // From odom: m from the spawn, the start cell centre
  std::optional<float> start_yaw_;  // yaw_ at the first decision: env.py measures from there

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace fuga_agents
