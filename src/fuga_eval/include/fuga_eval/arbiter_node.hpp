#pragma once

#include <cstddef>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <string>
#include <vector>

#include "fuga_eval/coverage.hpp"
#include "fuga_eval/judge.hpp"
#include "fuga_eval/meta.hpp"
#include "fuga_interfaces/msg/race_status.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace fuga_eval
{

// Referee of a race between N robots, each in its own copy of the maze shifted
// by an offset in the world. Runs one Judge per robot on its ground truth pose
// and publishes the standings on /race_status, and as text for RViz on
// /race_markers (frame world). It is the only node that knows where the exit is.
//  - configure: reads the parameters and each meta.yaml, builds the judges
//  - activate: the start. Subscribes to /<robot>/ground_truth/pose
//  - deactivate: pauses (poses are ignored); cleanup: forgets the race
class ArbiterNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using RaceStatus = fuga_interfaces::msg::RaceStatus;
  using MarkerArray = visualization_msgs::msg::MarkerArray;

  ArbiterNode();
  bool failed() const {return failed_;}  // configure failed: exit code 1

private:
  struct Robot
  {
    std::string name;       // Its namespace: r0, r1...
    std::string algorithm;
    Point offset;           // Origin of its maze in the world
    Point label;            // Where its text goes in RViz: above its maze, in the world
    Judge judge;            // Works in maze coordinates: pose - offset
    Meta meta;              // Its maze, for the CSV
    CellCoverage coverage;  // Also in maze coordinates
    std::optional<Outcome> outcome;
    rclcpp::Subscription<PoseStamped>::SharedPtr subscription;
  };

  std::vector<Robot> robots_;
  rclcpp_lifecycle::LifecyclePublisher<RaceStatus>::SharedPtr status_pub_;
  rclcpp_lifecycle::LifecyclePublisher<MarkerArray>::SharedPtr markers_pub_;

  bool failed_ = false;
  rclcpp::TimerBase::SharedPtr exit_timer_;
  void exit_after_failure();
  // Once the race has finished: CSV row per robot (results_file) and, with
  // exit_when_finished, exit so that race.launch.py closes
  bool finished_handled_ = false;
  void on_race_finished();

  void on_pose(std::size_t i, const PoseStamped & msg);
  void publish_status();
  void publish_markers(const RaceStatus & status);

  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
};

}  // namespace fuga_eval
