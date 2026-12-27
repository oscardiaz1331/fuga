#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <numbers>
#include <rclcpp/rclcpp.hpp>
#include <vector>

#include "fuga_agents/pledge.hpp"
#include "fuga_agents/wall_following_agent.hpp"

namespace
{
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kDeg = std::numbers::pi_v<float>/ 180.0f;
constexpr float kCentre = 0.45f;  // m from the middle of a 1 m cell to its walls

// Distances from the robot, looking along +x, to the walls around it. kInf: no wall
struct Walls
{
  float front = kInf;
  float left = kInf;
  float right = kInf;
};

// Like the robot's lidar: 360 rays from -pi to pi. yaw: how much the robot is turned
sensor_msgs::msg::LaserScan::SharedPtr scan_of(const Walls & walls, float yaw = 0.0f)
{
  auto scan = std::make_shared<sensor_msgs::msg::LaserScan>();
  scan->angle_min = -std::numbers::pi_v<float>;
  scan->angle_max = std::numbers::pi_v<float>;
  scan->angle_increment = 2.0f * std::numbers::pi_v<float>/ 359.0f;
  for (int i = 0; i < 360; ++i) {
    const float angle = scan->angle_min + i * scan->angle_increment + yaw;
    const float dx = std::cos(angle), dy = std::sin(angle);
    float range = kInf;
    if (dx > 1e-6f) {range = std::min(range, walls.front / dx);}
    if (dy > 1e-6f) {range = std::min(range, walls.left / dy);}
    if (dy < -1e-6f) {range = std::min(range, walls.right / -dy);}
    scan->ranges.push_back(range);
  }
  return scan;
}

class WallProbe : public fuga_agents::WallFollowingAgent
{
public:
  WallProbe()
  : WallFollowingAgent("wall_probe") {}
  // The thread of the TransformListener may not be spinning yet: its cancel() would be
  // lost and the join would wait forever. After shutdown() spin() always returns
  ~WallProbe() override {rclcpp::shutdown();}
  using WallFollowingAgent::follow_wall;
  using WallFollowingAgent::is_wall_detected;
  using WallFollowingAgent::median;
  using WallFollowingAgent::params_;
  using WallFollowingAgent::validate;

private:
  void do_step() override {}
};

class PledgeProbe : public fuga_agents::Pledge
{
public:
  ~PledgeProbe() override {rclcpp::shutdown();}  // Same as WallProbe
  using Pledge::decide;
  using Pledge::turned_angle_;
};

class WallAgents : public ::testing::Test
{
protected:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}  // No effect if an agent already did it
};
}  // namespace

// Seen in Gazebo: door at (4.5, 6), exit towards +y
TEST(PlanExit, FromTheNextCellGoesInFrontOfTheDoorFirst)
{
  const auto points = fuga_agents::plan_exit({3.4, 5.61, 0}, {4.5, 6, 0}, {0, 1, 0});
  ASSERT_EQ(points.size(), 2u);
  EXPECT_NEAR(points[0].x(), 4.5, 1e-9);
  EXPECT_NEAR(points[0].y(), 5.6, 1e-9);
  EXPECT_NEAR(points[1].y(), 6.8, 1e-9);
}

TEST(PlanExit, AlignedAndCloseGoesStraightOut)
{
  EXPECT_EQ(fuga_agents::plan_exit({4.45, 5.7, 0}, {4.5, 6, 0}, {0, 1, 0}).size(), 1u);
}

TEST_F(WallAgents, MedianIgnoresRaysWithoutReturn)
{
  const std::vector<float> rays{kInf, 3.0f, 1.0f, kInf, 2.0f};
  EXPECT_FLOAT_EQ(WallProbe::median(rays), 2.0f);
  EXPECT_EQ(WallProbe::median(std::vector<float>{kInf, kInf}), kInf);
  EXPECT_TRUE(WallProbe::is_wall_detected(rays, 2.5f));
  EXPECT_FALSE(WallProbe::is_wall_detected(rays, 1.5f));
  EXPECT_FALSE(WallProbe::is_wall_detected(std::vector<float>{kInf, kInf}, 1.0f));
}

TEST_F(WallAgents, GoesStraightInTheMiddleOfACorridor)
{
  WallProbe agent;
  const auto cmd = agent.follow_wall(scan_of({.left = kCentre, .right = kCentre}));
  EXPECT_FLOAT_EQ(cmd.linear.x, 0.3f);
  EXPECT_NEAR(cmd.angular.z, 0.0, 0.05);
}

TEST_F(WallAgents, CorrectsTheDistanceToTheWall)
{
  WallProbe agent;  // Follows the right one: positive turns away from it
  EXPECT_GT(agent.follow_wall(scan_of({.left = 0.6f, .right = 0.3f})).angular.z, 0.1);
  EXPECT_LT(agent.follow_wall(scan_of({.left = 0.3f, .right = 0.6f})).angular.z, -0.1);
  // At the right distance but turned 10 degrees to the wall
  EXPECT_GT(
    agent.follow_wall(scan_of({.left = kCentre, .right = kCentre}, -10 * kDeg)).angular.z, 0.1);
}

TEST_F(WallAgents, TurnsInPlaceAwayFromAWallInFront)
{
  WallProbe agent;
  const auto cmd =
    agent.follow_wall(scan_of({.front = kCentre, .left = kCentre, .right = kCentre}));
  EXPECT_EQ(cmd.linear.x, 0.0);
  EXPECT_FLOAT_EQ(cmd.angular.z, 1.0f);
}

TEST_F(WallAgents, CurvesIntoAnOpeningOnItsSide)
{
  WallProbe agent;
  const auto cmd = agent.follow_wall(scan_of({.left = kCentre}));
  EXPECT_FLOAT_EQ(cmd.linear.x, 0.15f);
  EXPECT_FLOAT_EQ(cmd.angular.z, -0.15f / kCentre);  // Arc of radius kCentre, to the right
}

TEST_F(WallAgents, LeftHandIsTheMirrorImage)
{
  WallProbe agent;
  agent.set_parameter(rclcpp::Parameter("side", "left"));
  EXPECT_GT(agent.follow_wall(scan_of({.right = kCentre})).angular.z, 0.0);
  EXPECT_LT(agent.follow_wall(scan_of({.front = kCentre, .left = kCentre})).angular.z, 0.0);
}

TEST_F(WallAgents, RejectsImpossibleParameters)
{
  WallProbe agent;
  EXPECT_EQ(WallProbe::validate(agent.params_), "");
  EXPECT_FALSE(agent.set_parameter(rclcpp::Parameter("side", "up")).successful);
  EXPECT_FALSE(agent.set_parameter(rclcpp::Parameter("distance_target", 0.05)).successful);
  EXPECT_FALSE(agent.set_parameter(rclcpp::Parameter("wall_thickness", 1.0)).successful);
  EXPECT_FLOAT_EQ(agent.params_.distance_target, kCentre);  // Rejected: unchanged
}

TEST_F(WallAgents, PledgeKeepsItsHeadingWithoutWalls)
{
  PledgeProbe agent;
  agent.turned_angle_ = 0.2f;  // Drifted to the left
  const auto cmd = agent.decide(scan_of({}));
  EXPECT_GT(cmd.linear.x, 0.0);
  EXPECT_LT(cmd.angular.z, 0.0);
}

TEST_F(WallAgents, PledgeLeavesTheWallOnlyWhenItsTurnsAddUpToZero)
{
  PledgeProbe agent;
  const auto open = scan_of({});
  // A wall in front: turn left in place until it is on the right
  EXPECT_EQ(agent.decide(scan_of({.front = kCentre})).linear.x, 0.0);
  agent.turned_angle_ = 45 * kDeg;
  EXPECT_EQ(agent.decide(open).linear.x, 0.0);
  agent.turned_angle_ = 90 * kDeg;
  EXPECT_LT(agent.decide(open).angular.z, 0.0);  // Following: curves to the right

  // Same heading as at the start, but after a whole turn: keep following. Leaving here
  // is what traps a robot that only looks at the compass
  agent.turned_angle_ = 360 * kDeg;
  EXPECT_FLOAT_EQ(agent.decide(open).linear.x, 0.15f);
  agent.turned_angle_ = 0.0f;
  EXPECT_FLOAT_EQ(agent.decide(open).linear.x, 0.3f);  // Straight on again
}
