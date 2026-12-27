#pragma once

#include <array>
#include <map>
#include <random>
#include <span>
#include <utility>

// Observation and actions of the learned policy (N9). No ROS here, so it can be tested.
// Contract with tools/fuga_rl/fuga_rl/env.py: change both sides together.
namespace fuga_agents::policy
{
constexpr int kRays = 36;            // One every 10 degrees, the first at -pi, counter-clockwise
constexpr float kMaxRange = 4.0f;    // m; farther readings and "no return" become this
// rays / kMaxRange, sin and cos of the relative yaw, then the Tremaux marks of the cell
constexpr int kObsSize = kRays + 2 + 4;
constexpr double kPeriod = 0.1;      // s between decisions (env.py DT)
constexpr double kCellSize = 1.0;    // m; maze_gen cells, the only size the policy saw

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

// Cells of the maze counted from the start cell. Sides: east, north, west, south
using Cell = std::pair<long, long>;
constexpr std::array<Cell, 4> kSides{{{1, 0}, {0, 1}, {-1, 0}, {0, -1}}};
// Cell of a point given in m from the start cell centre
Cell cell_of(double x, double y, double cell_size);

using Observation = std::array<float, kObsSize>;
using Rays = std::array<float, kRays>;  // m, at most kMaxRange
using Marks = std::array<float, 4>;  // Front, left, back, right

// How many times the robot crossed each side of each cell (Tremaux's marks), as env.py
// TremauxMarks: keep both in step. Cells come from the position relative to the start
// cell centre, rounded to whole cells: what /odom gives without the map, since the robot
// spawns at yaw 0 (odom axes = maze axes) in the centre of its cell
class TremauxMarks
{
public:
  explicit TremauxMarks(double cell_size)
  : cell_size_(cell_size) {}

  // x, y: m from the start cell centre. Crossing a side marks it on both cells; staying
  // or jumping (diagonal, odometry glitch) leaves no mark
  void update(double x, double y);

  // Marks of the current cell's sides front, left, back, right: 0, 0.5 or 1 (2 or more).
  // yaw in the maze axes (odom), not relative to the start
  Marks features(double yaw) const;

private:
  double cell_size_;
  Cell cell_{0, 0};
  std::map<std::pair<Cell, int>, int> counts_;  // (cell, side east/north/west/south)
};

// From a LaserScan: for each of the kRays angles takes the closest ray of the scan
// (not the minimum of a sector: env.py casts exactly one ray per angle)
Rays sample_rays(std::span<const float> ranges, float angle_min, float angle_increment);

// sample_rays() normalized, with the rest of what the policy sees.
// relative_yaw: yaw now minus yaw at the start (rad), as env.py
Observation make_observation(
  std::span<const float> ranges, float angle_min, float angle_increment, float relative_yaw,
  const Marks & marks);

// Index of the largest value (the first one on ties), what deterministic=True picks
int argmax(std::span<const float> values);

// Index drawn with probability softmax(logits), what deterministic=False does. In the
// 2D validation mazes sampling escapes far more often than the argmax (73 % vs 53 %):
// chance breaks the loops a deterministic policy gets stuck in
int sample(std::span<const float> logits, std::mt19937 & rng);
}  // namespace fuga_agents::policy
