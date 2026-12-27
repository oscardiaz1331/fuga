#include "fuga_agents/fuga_agent.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/LinearMath/Vector3.hpp>
#include <tf2/utils.hpp>

namespace fuga_agents
{
std::vector<tf2::Vector3> plan_exit(
  const tf2::Vector3 & robot, const tf2::Vector3 & door, const tf2::Vector3 & out)
{
  const tf2::Vector3 to_door = door - robot;
  const double ahead = out.dot(to_door);
  const double sideways = (to_door - out * ahead).length();
  const tf2::Vector3 leave = door + out * kExitLeave;
  if (ahead < kExitApproach && sideways < kWaypointTolerance) {return {leave};}
  return {door - out * kExitApproach, leave};
}

FugaAgent::FugaAgent(const std::string & name)
: rclcpp::Node(name),
  tf_exit_buffer_(std::make_unique<tf2_ros::Buffer>(this->get_clock())),
  tf_exit_listener_(std::make_unique<tf2_ros::TransformListener>(*tf_exit_buffer_)),
  cmd_exit_vel_(this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10))
{
  started_ = !declare_parameter("wait_for_start", false);
  if (started_) {return;}
  using fuga_interfaces::msg::RaceStatus;
  // Absolute: agents live in /r<i>, the arbiter in the root namespace.
  // transient_local: an agent that starts after the start still gets it
  race_status_ = create_subscription<RaceStatus>(
    "/race_status", rclcpp::QoS(1).transient_local(), [this](const RaceStatus & msg) {
      if (!started_ && msg.state == RaceStatus::RUNNING) {
        started_ = true;
        RCLCPP_INFO(get_logger(), "Salida!");
      }
    });
  RCLCPP_INFO(get_logger(), "Esperando la salida en /race_status");
}

std::optional<tf2::Transform> FugaAgent::lookup(const std::string & frame, double max_age) const
{
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_exit_buffer_->lookupTransform("odom", frame, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    return std::nullopt;  // aún no se ha visto nunca
  }
  const rclcpp::Time stamp(tf.header.stamp, get_clock()->get_clock_type());
  if ((now() - stamp).seconds() > max_age) {return std::nullopt;} // TF demasiado antiguo
  const auto & t = tf.transform.translation;
  const auto & q = tf.transform.rotation;
  return tf2::Transform({q.x, q.y, q.z, q.w}, {t.x, t.y, t.z});
}

std::optional<tf2::Transform> FugaAgent::check_exit_tag_transform() const
{
  // El detector solo publica el TF en las imágenes en que ve el tag, y el buffer
  // guarda el último unos segundos: hay que mirar que sea reciente
  return lookup("exit_tag", kTagMaxAge);
}

void FugaAgent::step()
{
  if (!started_) {return;}
  if (!is_going_to_exit_) {
    const auto tag = check_exit_tag_transform();
    if (tag) {is_going_to_exit_ = start_exit(*tag);}
    if (!is_going_to_exit_) {
      do_step();
      return;
    }
  }
  // Una vez visto el tag ya no se llama a do_step(): solo se conduce hacia la salida,
  // aunque el tag deje de verse al acercarse
  drive_exit();
}

bool FugaAgent::start_exit(const tf2::Transform & tag)
{
  const auto robot = lookup("base_link", 1.0);
  if (!robot) {return false;}
  const tf2::Vector3 door(tag.getOrigin().x(), tag.getOrigin().y(), 0.0);
  const tf2::Vector3 position(robot->getOrigin().x(), robot->getOrigin().y(), 0.0);
  const tf2::Vector3 to_door = door - position;
  if (to_door.length() > kMaxTagDistance) {return false;} // aún lejos: sigue con do_step

  // Columna 2 de la rotación = eje z del tag en odom, perpendicular al panel.
  // Su sentido cambia según el detector (y el panel se ve por las dos caras), así
  // que se elige el que se aleja del robot: hacia fuera del laberinto
  tf2::Vector3 out = tag.getBasis().getColumn(2);
  out.setZ(0.0);
  if (out.length() < 1e-3) {return false;}
  out.normalize();
  if (out.dot(to_door) < 0.0) {out = -out;}

  exit_waypoints_ = plan_exit(position, door, out);

  RCLCPP_INFO(get_logger(), "Tag de salida visto en (%.2f, %.2f): salgo", door.x(), door.y());
  on_exit_start();
  return true;
}

void FugaAgent::drive_exit()
{
  if (exit_waypoints_.empty()) {return;} // ya ha salido
  const auto robot = lookup("base_link", 1.0);
  if (!robot) {return;}
  const tf2::Vector3 & goal = exit_waypoints_.front();
  const double dx = goal.x() - robot->getOrigin().x();
  const double dy = goal.y() - robot->getOrigin().y();
  const double dist = std::hypot(dx, dy);

  if (dist < kWaypointTolerance) {
    exit_waypoints_.erase(exit_waypoints_.begin());
    if (exit_waypoints_.empty()) {
      cmd_exit_vel_->publish(geometry_msgs::msg::Twist{});
      RCLCPP_INFO(get_logger(), "Fuera del laberinto");
    }
    return;
  }

  const double error =
    std::remainder(std::atan2(dy, dx) - tf2::getYaw(robot->getRotation()), 2.0 * M_PI);
  geometry_msgs::msg::Twist cmd;
  cmd.angular.z = std::clamp(kTurnGain * error, -kMaxTurn, kMaxTurn);
  // Primero gira y luego avanza: así entra recto por el hueco
  if (std::abs(error) < kHeadingTolerance) {cmd.linear.x = std::min(kExitSpeed, dist);}
  cmd_exit_vel_->publish(cmd);
}
}  // namespace fuga_agents
