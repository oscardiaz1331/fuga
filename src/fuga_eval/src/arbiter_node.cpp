#include "fuga_eval/arbiter_node.hpp"

#include <ctime>
#include <exception>
#include <format>
#include <memory>
#include <rclcpp_lifecycle/state.hpp>
#include <string>
#include <vector>

#include "fuga_eval/csv.hpp"
#include "fuga_eval/meta.hpp"
#include "fuga_eval/ranking.hpp"
#include "fuga_interfaces/msg/robot_result.hpp"

namespace
{

using fuga_interfaces::msg::RobotResult;

std::uint8_t robot_state(
  const fuga_eval::Judge & judge,
  const std::optional<fuga_eval::Outcome> & outcome)
{
  if (outcome) {
    switch (outcome->result) {
      case fuga_eval::Result::kExit:
        return RobotResult::EXIT;
      case fuga_eval::Result::kTimeout:
        return RobotResult::TIMEOUT;
      case fuga_eval::Result::kNoStart:
        return RobotResult::NO_START;
    }
  }
  return judge.started() ? RobotResult::RUNNING : RobotResult::WAITING;
}

// Two lines for RViz. ASCII only: RViz's text font has no accents
std::string robot_text(const RobotResult & r)
{
  const std::string who = r.name + " (" + r.algorithm + ")";
  switch (r.state) {
    case RobotResult::EXIT:
      return std::format("{}. {}\n{:.1f} s, {:.1f} m", r.rank, who, r.time_s, r.path_length_m);
    case RobotResult::TIMEOUT:
      return who + "\nsin salir a tiempo";
    case RobotResult::NO_START:
      return who + "\nno ha arrancado";
    case RobotResult::RUNNING:
      return who + "\nen carrera";
    default:
      return who + "\nesperando";
  }
}

}  // namespace

fuga_eval::ArbiterNode::ArbiterNode()
: rclcpp_lifecycle::LifecycleNode("arbiter")
{
  // One element per robot, same order in every list. Read in on_configure
  declare_parameter("robots", std::vector<std::string>{});
  declare_parameter("algorithms", std::vector<std::string>{});
  declare_parameter("meta_files", std::vector<std::string>{});
  declare_parameter("offsets_x", std::vector<double>{});
  declare_parameter("offsets_y", std::vector<double>{});
  // Same for every robot, as in the judge
  declare_parameter("timeout", 600.0);
  declare_parameter("start_timeout", 30.0);
  declare_parameter("exit_margin", 0.2);
  declare_parameter("start_threshold", 0.02);
  declare_parameter("min_step", 0.001);
  // "" = no CSV. One row per robot when the race finishes (benchmark, N8)
  declare_parameter("results_file", std::string{});
  // true: exit when the race finishes, so that race.launch.py closes (benchmark)
  declare_parameter("exit_when_finished", false);
}

void fuga_eval::ArbiterNode::on_pose(std::size_t i, const PoseStamped & msg)
{
  Robot & r = robots_[i];
  if (r.judge.finished()) {
    return;
  }
  const bool was_started = r.judge.started();
  const double t = rclcpp::Time(msg.header.stamp).seconds();
  const Point p{msg.pose.position.x - r.offset.x, msg.pose.position.y - r.offset.y};
  r.coverage.add(p);
  r.outcome = r.judge.update(t, p);

  if (r.outcome) {
    RCLCPP_INFO(
      get_logger(), "%s (%s): %s en %.2f s, recorrido %.2f m", r.name.c_str(),
      r.algorithm.c_str(), std::string(to_string(r.outcome->result)).c_str(),
      r.outcome->time_s, r.outcome->path_length_m);
  } else if (r.judge.started() == was_started) {
    return;  // Nothing changed: publish only on changes, not on every pose
  }
  publish_status();
}

void fuga_eval::ArbiterNode::publish_status()
{
  std::vector<std::optional<Outcome>> outcomes;
  for (const Robot & r : robots_) {
    outcomes.push_back(r.outcome);
  }
  const auto ranks = rank(outcomes);

  RaceStatus status;
  status.header.stamp = now();
  bool all_finished = true;
  for (std::size_t i = 0; i < robots_.size(); ++i) {
    const Robot & r = robots_[i];
    RobotResult result;
    result.name = r.name;
    result.algorithm = r.algorithm;
    result.state = robot_state(r.judge, r.outcome);
    if (r.outcome) {
      result.time_s = r.outcome->time_s;
      result.path_length_m = r.outcome->path_length_m;
    }
    result.coverage = r.coverage.ratio();
    result.rank = ranks[i];
    status.robots.push_back(result);
    all_finished = all_finished && r.judge.finished();
  }
  status.state = all_finished ? RaceStatus::FINISHED : RaceStatus::RUNNING;
  status_pub_->publish(status);
  publish_markers(status);

  if (all_finished) {
    RCLCPP_INFO(get_logger(), "Carrera terminada. Clasificacion:");
    for (const auto & r : status.robots) {
      const std::string position = r.rank ? std::to_string(r.rank) : "-";  // - : did not exit
      RCLCPP_INFO(
        get_logger(), "  %s  %s (%s)", position.c_str(), r.name.c_str(), r.algorithm.c_str());
    }
    on_race_finished();
  }
}

void fuga_eval::ArbiterNode::on_race_finished()
{
  // Only once: reactivating the arbiter publishes the (finished) status again
  if (finished_handled_) {
    return;
  }
  finished_handled_ = true;

  const std::string file = get_parameter("results_file").as_string();
  if (!file.empty()) {
    std::vector<std::optional<Outcome>> outcomes;
    for (const Robot & r : robots_) {
      outcomes.push_back(r.outcome);
    }
    const auto ranks = rank(outcomes);
    const std::string date = format_local_time(std::time(nullptr));
    try {
      for (std::size_t i = 0; i < robots_.size(); ++i) {
        const Robot & r = robots_[i];
        append_row(
          file, race_csv_row(
            date, r.name, r.algorithm, r.meta, *r.outcome, ranks[i], r.coverage.ratio()),
          race_csv_header());
      }
      RCLCPP_INFO(get_logger(), "Resultados guardados en %s", file.c_str());
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "No se pudo escribir %s: %s", file.c_str(), e.what());
    }
  }

  if (get_parameter("exit_when_finished").as_bool()) {
    // After this callback, like exit_after_failure (exit code 0: failed_ is false)
    exit_timer_ = create_wall_timer(std::chrono::seconds(0), [] {rclcpp::shutdown();});
  }
}

void fuga_eval::ArbiterNode::publish_markers(const RaceStatus & status)
{
  visualization_msgs::msg::Marker text;
  text.header.frame_id = "world";  // Gazebo's frame: no TF needed if it is RViz's fixed frame
  text.header.stamp = status.header.stamp;
  text.ns = "race";
  text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text.action = visualization_msgs::msg::Marker::ADD;
  text.pose.orientation.w = 1.0;
  text.scale.z = 0.6;  // Height of a capital letter (m)
  text.color.a = 1.0;

  MarkerArray markers;
  for (std::size_t i = 0; i < robots_.size(); ++i) {
    const RobotResult & r = status.robots[i];
    text.id = static_cast<int>(i);
    text.pose.position.x = robots_[i].label.x;
    text.pose.position.y = robots_[i].label.y;
    text.text = robot_text(r);
    // Green: out. Red: did not make it. White: still racing
    const bool out = r.state == RobotResult::EXIT;
    const bool failed = r.state == RobotResult::TIMEOUT || r.state == RobotResult::NO_START;
    text.color.r = out ? 0.2f : 1.0f;
    text.color.g = failed ? 0.2f : 1.0f;
    text.color.b = out || failed ? 0.2f : 1.0f;
    markers.markers.push_back(text);
  }

  // Title, centred above the row of mazes
  text.id = static_cast<int>(robots_.size());
  text.pose.position.x = (robots_.front().label.x + robots_.back().label.x) / 2.0;
  text.pose.position.y = robots_.front().label.y + 2.0;
  text.scale.z = 1.0;
  text.color.r = text.color.g = text.color.b = 1.0f;
  text.text = status.state == RaceStatus::FINISHED ? "Carrera terminada" : "Carrera en curso";
  markers.markers.push_back(text);

  markers_pub_->publish(markers);
}

void fuga_eval::ArbiterNode::exit_after_failure()
{
  // As in the judge: exit instead of staying alive unconfigured (race.launch.py
  // closes when the arbiter exits), once this transition has finished
  failed_ = true;
  exit_timer_ = create_wall_timer(std::chrono::seconds(0), [] {rclcpp::shutdown();});
}

// Configure: one judge per robot with its maze. Nothing is judged yet
fuga_eval::ArbiterNode::CallbackReturn fuga_eval::ArbiterNode::on_configure(
  const rclcpp_lifecycle::State &)
{
  const auto names = get_parameter("robots").as_string_array();
  const auto algorithms = get_parameter("algorithms").as_string_array();
  const auto meta_files = get_parameter("meta_files").as_string_array();
  const auto offsets_x = get_parameter("offsets_x").as_double_array();
  const auto offsets_y = get_parameter("offsets_y").as_double_array();
  const std::size_t n = names.size();
  if (n == 0 || algorithms.size() != n || meta_files.size() != n || offsets_x.size() != n ||
    offsets_y.size() != n)
  {
    RCLCPP_ERROR(
      get_logger(), "robots, algorithms, meta_files, offsets_x y offsets_y tienen que tener "
      "el mismo numero de elementos, al menos uno");
    exit_after_failure();
    return CallbackReturn::FAILURE;
  }

  JudgeConfig config;
  config.timeout = get_parameter("timeout").as_double();
  config.start_timeout = get_parameter("start_timeout").as_double();
  config.exit_margin = get_parameter("exit_margin").as_double();
  config.start_threshold = get_parameter("start_threshold").as_double();
  config.min_step = get_parameter("min_step").as_double();

  robots_.clear();
  for (std::size_t i = 0; i < n; ++i) {
    Meta meta;
    try {
      meta = load_meta(meta_files[i]);
      config.bounds = meta.bounds;  // Maze coordinates
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "No se pudo leer %s: %s", meta_files[i].c_str(), e.what());
      robots_.clear();
      exit_after_failure();
      return CallbackReturn::FAILURE;
    }
    robots_.push_back(
      Robot{names[i], algorithms[i], {offsets_x[i], offsets_y[i]},
        {offsets_x[i] + (config.bounds.x_min + config.bounds.x_max) / 2.0,
          offsets_y[i] + config.bounds.y_max + 1.5},
        Judge(config), meta, CellCoverage(meta.width, meta.height, meta.cell), std::nullopt,
        nullptr});
    RCLCPP_INFO(
      get_logger(), "%s (%s): laberinto %s, offset (%.1f, %.1f)", names[i].c_str(),
      algorithms[i].c_str(), meta_files[i].c_str(), offsets_x[i], offsets_y[i]);
  }

  // transient_local: whoever subscribes late (RViz, rosbag) still gets the last status
  status_pub_ = create_publisher<RaceStatus>("/race_status", rclcpp::QoS(1).transient_local());
  markers_pub_ = create_publisher<MarkerArray>("/race_markers", rclcpp::QoS(1).transient_local());
  RCLCPP_INFO(get_logger(), "Arbitro configurado: %zu robots", n);
  return CallbackReturn::SUCCESS;
}

// Activate = the start. Plain subscriptions are not paused by the lifecycle
// state, so they are created here and dropped on deactivate
fuga_eval::ArbiterNode::CallbackReturn fuga_eval::ArbiterNode::on_activate(
  const rclcpp_lifecycle::State &)
{
  status_pub_->on_activate();
  markers_pub_->on_activate();
  for (std::size_t i = 0; i < robots_.size(); ++i) {
    // The lambda keeps i: that is how each callback knows which robot it is
    robots_[i].subscription = create_subscription<PoseStamped>(
      "/" + robots_[i].name + "/ground_truth/pose", 10,
      [this, i](const PoseStamped & msg) {on_pose(i, msg);});
  }
  publish_status();
  RCLCPP_INFO(get_logger(), "Salida! Juzgando %zu robots", robots_.size());
  return CallbackReturn::SUCCESS;
}

fuga_eval::ArbiterNode::CallbackReturn fuga_eval::ArbiterNode::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  for (Robot & r : robots_) {
    r.subscription.reset();
  }
  status_pub_->on_deactivate();
  markers_pub_->on_deactivate();
  return CallbackReturn::SUCCESS;
}

fuga_eval::ArbiterNode::CallbackReturn fuga_eval::ArbiterNode::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  robots_.clear();
  status_pub_.reset();
  markers_pub_.reset();
  return CallbackReturn::SUCCESS;
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto node = std::make_shared<fuga_eval::ArbiterNode>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return node->failed() ? 1 : 0;
}
