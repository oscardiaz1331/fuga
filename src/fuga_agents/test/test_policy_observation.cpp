#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "fuga_agents/policy_observation.hpp"

using fuga_agents::policy::argmax;
using fuga_agents::policy::kMaxRange;
using fuga_agents::policy::kRays;
using fuga_agents::policy::make_observation;

namespace
{
// Like the robot's lidar: 360 rays from -pi to pi, angle i = -pi + i * increment
std::vector<float> scan_with(float value) {return std::vector<float>(360, value);}
constexpr float kIncrement = static_cast<float>(2.0 * M_PI / 359.0);
constexpr float kMin = static_cast<float>(-M_PI);
}  // namespace

TEST(PolicyObservation, NormalizesAndClips)
{
  auto ranges = scan_with(2.0f);
  ranges[179] = ranges[180] = 10.0f;   // Front (0 deg is between both), beyond kMaxRange
  ranges[90] = std::numeric_limits<float>::infinity();  // Right (-90 deg): no return
  const auto obs = make_observation(ranges, kMin, kIncrement, 0.0f);
  EXPECT_FLOAT_EQ(obs[0], 2.0f / kMaxRange);
  EXPECT_FLOAT_EQ(obs[18], 1.0f);  // Ray 18 = 0 deg
  EXPECT_FLOAT_EQ(obs[9], 1.0f);   // Ray 9 = -90 deg
  EXPECT_FLOAT_EQ(obs[kRays], 0.0f);       // sin(0)
  EXPECT_FLOAT_EQ(obs[kRays + 1], 1.0f);   // cos(0)
}

TEST(PolicyObservation, PicksTheRayClosestToEachAngle)
{
  // Each ray reads its own index: the observation tells which one was picked
  std::vector<float> ranges(360);
  for (int i = 0; i < 360; ++i) {
    ranges[i] = i * 0.01f;
                                                       }
  const auto obs = make_observation(ranges, kMin, kIncrement, 0.0f);
  // Ray k at -pi + k * 10 deg -> index round(k * 10 deg / increment) = round(k * 9.972)
  EXPECT_FLOAT_EQ(obs[0] * kMaxRange, 0.0f);
  EXPECT_NEAR(obs[9] * kMaxRange, 0.90f, 1e-6);    // 9 * 9.972 = 89.75 -> 90
  // 179.5: float rounding of -pi decides between 179 and 180, both ~0 deg
  EXPECT_NEAR(obs[18] * kMaxRange, 1.795f, 0.0051f);
}

TEST(PolicyObservation, WrapsAroundForOtherScanLayouts)
{
  // A scan from 0 to 2pi: ray 0 (-pi) is at index 180
  std::vector<float> ranges = scan_with(3.0f);
  ranges[180] = 1.0f;
  const auto obs = make_observation(ranges, 0.0f, static_cast<float>(2.0 * M_PI / 360.0), 0.0f);
  EXPECT_FLOAT_EQ(obs[0], 1.0f / kMaxRange);
  EXPECT_FLOAT_EQ(obs[18], 3.0f / kMaxRange);  // 0 deg is index 0
}

TEST(PolicyObservation, RelativeYaw)
{
  const auto obs = make_observation(scan_with(1.0f), kMin, kIncrement, 1.5f);
  EXPECT_FLOAT_EQ(obs[kRays], std::sin(1.5f));
  EXPECT_FLOAT_EQ(obs[kRays + 1], std::cos(1.5f));
}

TEST(PolicyObservation, EmptyScanReadsFar)
{
  const auto obs = make_observation({}, kMin, kIncrement, 0.0f);
  EXPECT_FLOAT_EQ(obs[5], 1.0f);
}

TEST(PolicyObservation, ArgmaxTakesTheFirstOfTies)
{
  const std::vector<float> logits{0.1f, 2.0f, -1.0f, 2.0f, 0.0f};
  EXPECT_EQ(argmax(logits), 1);
}
