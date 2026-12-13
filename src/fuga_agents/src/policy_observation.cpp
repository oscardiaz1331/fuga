#include "fuga_agents/policy_observation.hpp"

#include <algorithm>
#include <cmath>

namespace fuga_agents::policy
{
Observation make_observation(
  std::span<const float> ranges, float angle_min, float angle_increment, float relative_yaw)
{
  Observation obs{};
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
    obs[k] = std::clamp(range, 0.0f, kMaxRange) / kMaxRange;
  }
  obs[kRays] = std::sin(relative_yaw);
  obs[kRays + 1] = std::cos(relative_yaw);
  return obs;
}

int argmax(std::span<const float> values)
{
  return static_cast<int>(std::max_element(values.begin(), values.end()) - values.begin());
}
}  // namespace fuga_agents::policy
