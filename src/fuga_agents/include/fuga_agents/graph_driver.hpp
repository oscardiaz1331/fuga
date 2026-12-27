#pragma once

#include <array>
#include <map>
#include <optional>
#include <set>
#include <utility>

#include "fuga_agents/policy_observation.hpp"

// Explores a maze of square cells with a lidar and the wheel odometry, without SLAM. No ROS
// here. Port of tools/fuga_rl/fuga_rl/driver.py and of CellGraph in env.py: change both
// sides together (test_graph_driver replays an episode recorded in Python).
namespace fuga_agents::policy
{
struct Pose
{
  double x = 0.0, y = 0.0, yaw = 0.0;  // m from the start cell centre; yaw in the maze axes
};

// Map of the cells seen so far: which sides are open and where the nearest frontier is
class CellGraph
{
public:
  explicit CellGraph(double cell_size)
  : cell_size_(cell_size) {}

  // Near the centre of a cell (kReadRadius) reads its four sides
  void update(const Pose & pose, const Rays & rays);

  // Reads one side of the current cell, only from in front of it. True if that changed
  bool read_side(int side, const Pose & pose, const Rays & rays);

  // First side of the shortest path to an open side that leads to a cell never visited.
  // Empty until the current cell is read, or when there is nothing left to explore
  std::optional<int> frontier() const;

  // Forgets every cell but the current one
  void restart();

  bool is_open(int side) const;  // Of the current cell
  Cell cell() const {return cell_;}
  std::size_t visited() const {return visited_.size();}
  void mark_visited(const Cell & cell) {visited_.insert(cell);}

private:
  static constexpr double kOpenMargin = 0.3;   // m past the border: farther than a wall is
  static constexpr double kReadRadius = 0.25;  // m from the cell centre, along x and along y

  double cell_size_;
  Cell cell_{0, 0};
  std::set<Cell> visited_{{0, 0}};
  std::set<Cell> read_;                         // Cells whose sides have been read
  std::map<std::pair<Cell, int>, bool> open_;  // (cell, side)
};

// act(odometry, rays) -> index in kActions. Decides only at the centre of a cell and keeps
// that target until it gets there: choosing again at every step, a 1 cm correction on a
// border changed the cell and it turned left and right for ever
class GraphDriver
{
public:
  explicit GraphDriver(double cell_size = kCellSize)
  : cell_size_(cell_size), graph_(cell_size) {}

  // odometry: when the rays were measured. It may drift: the walls correct it
  int act(const Pose & odometry, const Rays & rays);

  const Pose & pose() const {return pose_;}  // Corrected
  Cell target() const {return target_;}
  int restarts() const {return restarts_;}   // Times it ran out of frontiers
  CellGraph & graph() {return graph_;}

private:
  void move(const Pose & odometry);
  // One least squares step that brings the ray hits onto the wall lines of the grid
  void snap(const Rays & rays);
  void choose();
  double heading_error() const;

  static constexpr double kArrived = 0.1;      // m from the target centre
  static constexpr double kTurnInPlace = 0.35;  // rad
  static constexpr double kTurn = 0.08;        // rad
  static constexpr double kSnapGate = 0.2;     // m: farther from every line, not used
  static constexpr double kSnapDamping = 5.0;  // As many rays saying "odometry is right"
  static constexpr double kWall = 0.1;         // m, wall thickness (maze_export/export.hpp)

  double cell_size_;
  CellGraph graph_;
  std::optional<Pose> odometry_;  // The last one
  Pose pose_;
  Cell target_{0, 0};
  std::optional<int> side_;  // Of the current cell, towards target_; empty: to its centre
  int restarts_ = 0;
  double wall_ = kWall / 2.0;  // m from a wall line to its face, estimated with the pose
};
}  // namespace fuga_agents::policy
