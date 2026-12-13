#pragma once

#include <vector>

#include "fuga_eval/geometry.hpp"

namespace fuga_eval
{

// Fraction of the maze cells the robot has been in. Poses in maze coordinates
// (the maze goes from (0, 0) to (width, height) cells of `cell` m); poses outside
// the maze (after the exit) do not count.
class CellCoverage {
public:
  CellCoverage(int width, int height, double cell);

  void add(Point p);
  int visited() const {return visited_;}
  // visited / (width * height), in [0, 1]. 0 for an empty maze
  double ratio() const;

private:
  int width_;
  int height_;
  double cell_;
  std::vector<bool> seen_;
  int visited_ = 0;
};

}  // namespace fuga_eval
