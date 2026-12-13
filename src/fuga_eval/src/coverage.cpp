#include "fuga_eval/coverage.hpp"

#include <cmath>

fuga_eval::CellCoverage::CellCoverage(int width, int height, double cell)
: width_(width), height_(height), cell_(cell),
  seen_(width > 0 && height > 0 ? static_cast<std::size_t>(width * height) : 0, false)
{
}

void fuga_eval::CellCoverage::add(Point p)
{
  // floor and not a cast: -0.5 is outside (cell -1), not cell 0
  const int cx = static_cast<int>(std::floor(p.x / cell_));
  const int cy = static_cast<int>(std::floor(p.y / cell_));
  if (cx < 0 || cy < 0 || cx >= width_ || cy >= height_) {
    return;
  }
  const auto index = static_cast<std::size_t>(cy * width_ + cx);
  if (!seen_[index]) {
    seen_[index] = true;
    ++visited_;
  }
}

double fuga_eval::CellCoverage::ratio() const
{
  return seen_.empty() ? 0.0 : static_cast<double>(visited_) / static_cast<double>(seen_.size());
}
