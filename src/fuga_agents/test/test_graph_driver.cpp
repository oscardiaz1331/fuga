#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <string>

#include "fuga_agents/graph_driver.hpp"

using fuga_agents::policy::Cell;
using fuga_agents::policy::GraphDriver;
using fuga_agents::policy::kMaxRange;
using fuga_agents::policy::kRays;
using fuga_agents::policy::Pose;
using fuga_agents::policy::Rays;

namespace
{
constexpr int kNorth = 27;  // Ray k at -pi + k * 10 degrees

// Rays of a robot at pose in a corridor of 1 m along x: walls at y = +-0.45, and at
// x = -0.45
Rays corridor(const Pose & pose)
{
  Rays rays{};
  for (int k = 0; k < kRays; ++k) {
    const double angle = pose.yaw - M_PI + k * 2.0 * M_PI / kRays;
    const double dx = std::cos(angle), dy = std::sin(angle);
    double range = kMaxRange;
    if (std::abs(dy) > 1e-9) {range = std::min(range, ((dy > 0 ? 0.45 : -0.45) - pose.y) / dy);}
    if (dx < -1e-9) {range = std::min(range, (-0.45 - pose.x) / dx);}
    rays[k] = static_cast<float>(range);
  }
  return rays;
}
}  // namespace

TEST(GraphDriver, GoesToTheOpenSide)
{
  GraphDriver driver;
  EXPECT_EQ(driver.act({}, corridor({})), 0);  // Straight on, east
  EXPECT_EQ(driver.target(), Cell(1, 0));
}

TEST(GraphDriver, TheWallsCorrectTheOdometry)
{
  GraphDriver driver;
  for (int i = 0; i < 20; ++i) {
    driver.act({0.1, -0.1, 0.1}, corridor({}));  // Standing still at the origin
  }
  EXPECT_NEAR(driver.pose().x, 0.0, 0.03);
  EXPECT_NEAR(driver.pose().y, 0.0, 0.03);
  EXPECT_NEAR(driver.pose().yaw, 0.0, 0.03);
}

TEST(GraphDriver, ComesBackFromAFalseOpening)
{
  GraphDriver driver;
  driver.graph().mark_visited({1, 0});  // So the false one, north, is the nearest
  Rays rays = corridor({});
  rays[kNorth] = kMaxRange;  // A lost ray
  EXPECT_EQ(driver.act({}, rays), 3);
  EXPECT_EQ(driver.target(), Cell(0, 1));
  const Pose facing_it{0.0, 0.0, M_PI / 2.0};
  driver.act(facing_it, corridor(facing_it));
  EXPECT_EQ(driver.target(), Cell(0, 0));
}

TEST(GraphDriver, ExploresAgainWhenNothingIsLeft)
{
  GraphDriver driver;
  driver.graph().mark_visited({1, 0});  // The only way out, marked by mistake
  driver.act({}, corridor({}));
  EXPECT_EQ(driver.restarts(), 1);
  EXPECT_EQ(driver.target(), Cell(1, 0));
}

TEST(GraphDriver, KeepsItsTargetOnABorder)
{
  GraphDriver driver;
  driver.act({}, corridor({}));
  for (const double x : {0.49, 0.51, 0.49, 0.51}) {
    const Pose pose{x, 0.0, 0.0};
    EXPECT_EQ(driver.act(pose, corridor(pose)), 0);
    EXPECT_EQ(driver.target(), Cell(1, 0));
  }
}

// Same sensors, same decisions as driver.py over a whole noisy episode
// (driver_parity.txt: uv run python -m fuga_rl.driver --parity <path>)
TEST(GraphDriver, MatchesPython)
{
  std::ifstream file(std::string(FUGA_TEST_DIR) + "/driver_parity.txt");
  ASSERT_TRUE(file) << "Missing driver_parity.txt";
  std::string comment;
  std::getline(file, comment);
  int steps = 0;
  file >> steps;
  ASSERT_GT(steps, 0);
  GraphDriver driver;
  for (int t = 0; t < steps; ++t) {
    Pose odometry, expected;
    Rays rays{};
    int action = -1;
    file >> odometry.x >> odometry.y >> odometry.yaw;
    for (auto & ray : rays) {
      file >> ray;
    }
    file >> expected.x >> expected.y >> expected.yaw >> action;
    ASSERT_TRUE(file) << "Truncated file at step " << t;
    ASSERT_EQ(driver.act(odometry, rays), action) << "step " << t;
    ASSERT_NEAR(driver.pose().x, expected.x, 1e-4) << "step " << t;
    ASSERT_NEAR(driver.pose().y, expected.y, 1e-4) << "step " << t;
    ASSERT_NEAR(driver.pose().yaw, expected.yaw, 1e-4) << "step " << t;
  }
}
