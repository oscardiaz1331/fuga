#include "fuga_agents/policy_observation.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace fuga_agents::policy
{
Cell cell_of(double x, double y, double cell_size)
{
  return {
    static_cast<long>(std::floor(x / cell_size + 0.5)),
    static_cast<long>(std::floor(y / cell_size + 0.5))};
}

void TremauxMarks::update(double x, double y)
{
  const Cell cell = cell_of(x, y, cell_size_);
  const Cell step{cell.first - cell_.first, cell.second - cell_.second};
  for (int side = 0; side < 4; ++side) {
    if (step == kSides[side]) {
      ++counts_[{cell_, side}];
      ++counts_[{cell, (side + 2) % 4}];
    }
  }
  cell_ = cell;
}

Marks TremauxMarks::features(double yaw) const
{
  const auto front = static_cast<long>(std::floor(yaw / (M_PI / 2.0) + 0.5));
  Marks marks{};
  for (int k = 0; k < 4; ++k) {
    const int side = static_cast<int>(((front + k) % 4 + 4) % 4);  // Python's % is never < 0
    const auto it = counts_.find({cell_, side});
    marks[k] = it == counts_.end() ? 0.0f : std::min(it->second, 2) / 2.0f;
  }
  return marks;
}

Rays sample_rays(std::span<const float> ranges, float angle_min, float angle_increment)
{
  Rays rays{};
  const auto n = static_cast<long>(ranges.size());
  for (int k = 0; k < kRays; ++k) {
    float range = kMaxRange;
    if (n > 0 && angle_increment > 0.0f) {
      const double angle = -M_PI + k * (2.0 * M_PI / kRays);
      // Offset from the first ray in [0, 2pi). Not remainder() + modulo n: a scan from
      // -pi to pi has both ends at the same angle, so n rays are not one full turn
      double offset = std::fmod(angle - angle_min, 2.0 * M_PI);
      if (offset < 0.0) {offset += 2.0 * M_PI;}
      const long i = std::lround(offset / angle_increment) % n;
      // inf (no return) and NaN count as "far"
      if (std::isfinite(ranges[i])) {range = ranges[i];}
    }
    rays[k] = std::clamp(range, 0.0f, kMaxRange);
  }
  return rays;
}

Observation make_observation(
  std::span<const float> ranges, float angle_min, float angle_increment, float relative_yaw,
  const Marks & marks)
{
  Observation obs{};
  const Rays rays = sample_rays(ranges, angle_min, angle_increment);
  for (int k = 0; k < kRays; ++k) {
    obs[k] = rays[k] / kMaxRange;
  }
  obs[kRays] = std::sin(relative_yaw);
  obs[kRays + 1] = std::cos(relative_yaw);
  std::copy(marks.begin(), marks.end(), obs.begin() + kRays + 2);
  return obs;
}

int argmax(std::span<const float> values)
{
  return static_cast<int>(std::max_element(values.begin(), values.end()) - values.begin());
}

int sample(std::span<const float> logits, std::mt19937 & rng)
{
  // discrete_distribution normalizes the weights; subtracting the max avoids overflow
  const float top = *std::max_element(logits.begin(), logits.end());
  std::vector<double> weights;
  for (const float logit : logits) {
    weights.push_back(std::exp(logit - top));
  }
  return std::discrete_distribution<int>(weights.begin(), weights.end())(rng);
}
}  // namespace fuga_agents::policy
