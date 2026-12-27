#include "fuga_agents/graph_driver.hpp"

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <queue>

namespace fuga_agents::policy
{
namespace
{
constexpr double kRayStep = 2.0 * M_PI / kRays;

Cell neighbour(const Cell & cell, int side)
{
  return {cell.first + kSides[side].first, cell.second + kSides[side].second};
}

double sign(double value) {return static_cast<double>((value > 0.0) - (value < 0.0));}
}  // namespace

void CellGraph::update(const Pose & pose, const Rays & rays)
{
  cell_ = cell_of(pose.x, pose.y, cell_size_);
  visited_.insert(cell_);
  if (std::abs(pose.x - cell_.first * cell_size_) > kReadRadius ||
    std::abs(pose.y - cell_.second * cell_size_) > kReadRadius)
  {
    return;  // From a doorway the rays graze the wall corners
  }
  read_.insert(cell_);
  for (int side = 0; side < 4; ++side) {
    read_side(side, pose, rays);
  }
}

bool CellGraph::read_side(int side, const Pose & pose, const Rays & rays)
{
  const auto dx = static_cast<double>(kSides[side].first);
  const auto dy = static_cast<double>(kSides[side].second);
  const double x = pose.x - cell_.first * cell_size_;
  const double y = pose.y - cell_.second * cell_size_;
  if (std::abs(dx * y - dy * x) > kReadRadius) {return false;}
  const double to_border = cell_size_ / 2.0 - dx * x - dy * y;
  // The ray closest to that side (rays start at -pi, counter-clockwise)
  const auto k = static_cast<long>(
    std::floor((side * M_PI / 2.0 - pose.yaw + M_PI) / kRayStep + 0.5));
  const bool open = rays[((k % kRays) + kRays) % kRays] > to_border + kOpenMargin;
  const auto [it, is_new] = open_.try_emplace({cell_, side}, open);
  const bool changed = is_new || it->second != open;
  it->second = open;
  return changed;
}

bool CellGraph::is_open(int side) const
{
  const auto it = open_.find({cell_, side});
  return it != open_.end() && it->second;
}

std::optional<int> CellGraph::frontier() const
{
  if (!read_.contains(cell_)) {return std::nullopt;}
  // Breadth-first over visited cells and open sides; ties go to the first side
  struct Step
  {
    Cell cell;
    std::optional<int> first;
  };
  std::queue<Step> queue({{cell_, std::nullopt}});
  std::set<Cell> seen{cell_};
  while (!queue.empty()) {
    const Step step = queue.front();
    queue.pop();
    for (int side = 0; side < 4; ++side) {
      const auto it = open_.find({step.cell, side});
      if (it == open_.end() || !it->second) {continue;}
      const Cell next = neighbour(step.cell, side);
      const int first = step.first.value_or(side);
      if (!visited_.contains(next)) {return first;}
      if (seen.insert(next).second) {queue.push({next, first});}
    }
  }
  return std::nullopt;
}

void CellGraph::restart()
{
  visited_ = {cell_};
  read_ = {cell_};
  std::erase_if(open_, [this](const auto & entry) {return entry.first.first != cell_;});
}

int GraphDriver::act(const Pose & odometry, const Rays & rays)
{
  move(odometry);
  snap(rays);
  if (std::hypot(target_.first * cell_size_ - pose_.x, target_.second * cell_size_ - pose_.y) <
    kArrived)
  {
    graph_.update(pose_, rays);
    choose();
  }
  double error = heading_error();
  if (side_ && std::abs(error) < kTurnInPlace &&
    cell_of(pose_.x, pose_.y, cell_size_) == graph_.cell() &&
    graph_.read_side(*side_, pose_, rays) && !graph_.is_open(*side_))
  {
    target_ = graph_.cell();  // A false opening (a lost ray): back to the centre
    side_.reset();
    error = heading_error();
  }
  if (std::abs(error) > kTurnInPlace) {return error > 0.0 ? 3 : 4;}
  if (std::abs(error) > kTurn) {return error > 0.0 ? 1 : 2;}
  return 0;
}

void GraphDriver::move(const Pose & odometry)
{
  if (!odometry_) {
    pose_ = odometry;
  } else {
    const double turn = pose_.yaw - odometry_->yaw;  // Between the odometry axes and ours
    const double dx = odometry.x - odometry_->x;
    const double dy = odometry.y - odometry_->y;
    pose_.x += dx * std::cos(turn) - dy * std::sin(turn);
    pose_.y += dx * std::sin(turn) + dy * std::cos(turn);
    pose_.yaw = odometry.yaw + turn;
  }
  odometry_ = odometry;
}

void GraphDriver::snap(const Rays & rays)
{
  // Unknowns: x, y, yaw and the distance from the wall lines to their faces
  Eigen::Matrix4d a = Eigen::Matrix4d::Identity() * kSnapDamping;
  Eigen::Vector4d b = Eigen::Vector4d::Zero();
  for (int k = 0; k < kRays; ++k) {
    const double range = rays[k];
    if (range >= kMaxRange - 0.05) {continue;}  // No wall in range
    const double angle = pose_.yaw - M_PI + k * kRayStep;
    const double ray_x = range * std::cos(angle);
    const double ray_y = range * std::sin(angle);
    // From a hit to the face of the nearest wall line that looks at the robot
    const auto to_face = [this](double point, double towards) {
        const double line = (std::nearbyint(point / cell_size_ - 0.5) + 0.5) * cell_size_;
        return line - towards * wall_ - point;
      };
    const double error_x = to_face(pose_.x + ray_x, sign(ray_x));
    const double error_y = to_face(pose_.y + ray_y, sign(ray_y));
    const bool across_x = std::abs(error_x) <= std::abs(error_y);  // The closer wall
    const double error = across_x ? error_x : error_y;
    if (std::abs(error) >= kSnapGate) {continue;}
    const Eigen::Vector4d row = across_x ?
      Eigen::Vector4d(1.0, 0.0, -ray_y, sign(ray_x)) :
      Eigen::Vector4d(0.0, 1.0, ray_x, sign(ray_y));
    a += row * row.transpose();
    b += row * error;
  }
  const Eigen::Vector4d fix = a.ldlt().solve(b);
  pose_.x += fix[0];
  pose_.y += fix[1];
  pose_.yaw += fix[2];
  wall_ = std::clamp(wall_ + fix[3], kWall / 2.0, 2.0 * kWall);
}

void GraphDriver::choose()
{
  side_ = graph_.frontier();
  if (!side_) {
    // All explored and still inside: something was read wrong. Explore again
    graph_.restart();
    ++restarts_;
    side_ = graph_.frontier();
  }
  target_ = side_ ? neighbour(graph_.cell(), *side_) : graph_.cell();
}

double GraphDriver::heading_error() const
{
  const double dx = target_.first * cell_size_ - pose_.x;
  const double dy = target_.second * cell_size_ - pose_.y;
  return std::remainder(std::atan2(dy, dx) - pose_.yaw, 2.0 * M_PI);
}
}  // namespace fuga_agents::policy
