#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <string>

#include "fuga_eval/judge.hpp"
#include "fuga_eval/meta.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

namespace fuga_eval
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class JudgeNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  JudgeNode();
  bool failed() const {return failed_;}  // configure failed: exit code 1

private:
  std::unique_ptr<Judge> judge_;
  Meta meta_;
  std::string meta_file_, csv_file_, algorithm_;
  // Guardar el mapa SLAM al terminar y compararlo con el PGM verdad
  bool save_map_ = true;
  std::string map_dir_;
  double iou_tolerance_ = 0.0;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
  bool failed_ = false;
  rclcpp::TimerBase::SharedPtr exit_timer_;
  void exit_after_failure();

  void callback(const geometry_msgs::msg::PoseStamped & msg);
  // map_saver_cli + map_iou.py. Bloquea unos segundos; no lanza excepciones
  void capture_map(const std::string & name);
  std::string run_and_read(const std::string & command, bool & ok);

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
};

}  // namespace fuga_eval
