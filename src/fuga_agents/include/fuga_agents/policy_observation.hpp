#pragma once

#include <array>
#include <span>

// Observation and actions of the learned policy (N9). No ROS here, so it can be tested.
// Contract with tools/fuga_rl/fuga_rl/env.py: change both sides together.
namespace fuga_agents::policy
{
constexpr int kRays = 36;            // One every 10 degrees, the first at -pi, counter-clockwise
constexpr float kMaxRange = 4.0f;    // m; farther readings and "no return" become this
constexpr int kObsSize = kRays + 2;  // rays / kMaxRange, sin and cos of the relative yaw
constexpr double kPeriod = 0.1;      // s between decisions (env.py DT)

struct Velocity
{
  float linear;   // m/s
  float angular;  // rad/s
};
// Index = action of the policy (env.py ACTIONS)
constexpr std::array<Velocity, 5> kActions{{
  {0.30f, 0.0f},    // straight
  {0.20f, 1.0f},    // forward and left
  {0.20f, -1.0f},   // forward and right
  {0.0f, 1.5f},     // turn left in place
  {0.0f, -1.5f},    // turn right in place
}};

using Observation = std::array<float, kObsSize>;

// From a LaserScan: for each of the kRays angles takes the closest ray of the scan
// (not the minimum of a sector: env.py casts exactly one ray per angle).
// relative_yaw: yaw now minus yaw at the start (rad), as env.py
Observation make_observation(
  std::span<const float> ranges, float angle_min, float angle_increment, float relative_yaw);

// Index of the largest value (the first one on ties), what deterministic=True picks
int argmax(std::span<const float> values);
}  // namespace fuga_agents::policy
