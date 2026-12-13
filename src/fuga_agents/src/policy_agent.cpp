#include "fuga_agents/policy_agent.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/utils.hpp>

namespace fuga_agents
{
PolicyAgent::PolicyAgent()
: FugaAgent("policy_agent"),
  marks_(policy::kCellSize)
{
  const auto path = declare_parameter(
    "model_path",
    ament_index_cpp::get_package_share_directory("fuga_agents") + "/models/policy.onnx");
  model_ = std::make_unique<policy::PolicyModel>(path);  // Throws if missing or wrong
  stochastic_ = declare_parameter("stochastic", true);
  RCLCPP_INFO(
    get_logger(), "Politica: %s (%s)", path.c_str(),
    stochastic_ ? "acciones muestreadas" : "accion mas probable");

  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "scan", 10,
    [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {scan_ = std::move(msg);});
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    "odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
      const auto & q = msg.pose.pose.orientation;
      yaw_ = static_cast<float>(tf2::getYaw(tf2::Quaternion(q.x, q.y, q.z, q.w)));
      x_ = msg.pose.pose.position.x;
      y_ = msg.pose.pose.position.y;
    });
  cmd_vel_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
  // Node clock: with use_sim_time it ticks in simulated time, like env.py's DT
  timer_ = rclcpp::create_timer(
    this, get_clock(), std::chrono::duration<double>(policy::kPeriod), [this] {step();});
}

void PolicyAgent::do_step()
{
  if (!scan_ || !yaw_) {return;}  // Sensors not up yet
  if (!start_yaw_) {start_yaw_ = yaw_;}
  marks_.update(x_, y_);
  const auto obs = policy::make_observation(
    scan_->ranges, scan_->angle_min, scan_->angle_increment, *yaw_ - *start_yaw_,
    marks_.features(*yaw_));
  const auto logits = model_->step(obs);
  const auto & action = policy::kActions[
    stochastic_ ? policy::sample(logits, rng_) : policy::argmax(logits)];
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = action.linear;
  cmd.angular.z = action.angular;
  cmd_vel_->publish(cmd);
}
}  // namespace fuga_agents
