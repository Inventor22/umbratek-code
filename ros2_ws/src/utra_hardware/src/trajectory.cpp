#include "trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace utra_hardware
{
std::string joint_name(size_t i)
{
  return "joint" + std::to_string(i + 1);
}

double distance(const Joints &a, const Joints &b)
{
  double maximum = 0;
  for (size_t i = 0; i < a.size(); ++i) {
    maximum = std::max(maximum, std::abs(a[i] - b[i]));
  }
  return maximum;
}

bool within_limits(const Joints &q, const Limits &limits)
{
  for (size_t i = 0; i < q.size(); ++i) {
    if (!std::isfinite(q[i]) || q[i] < limits[i].min_position || q[i] > limits[i].max_position) {
      return false;
    }
  }
  return true;
}

namespace
{
double seconds(const builtin_interfaces::msg::Duration &duration)
{
  if (duration.sec < 0 || duration.nanosec >= 1000000000) {
    throw std::invalid_argument("invalid trajectory duration");
  }
  return duration.sec + duration.nanosec * 1e-9;
}

// Only remove an intermediate point on a straight, monotone joint segment.
// A fixed stride through a MoveIt path can cut a corner through the cart.
bool redundant(const Joints &a, const Joints &b, const Joints &c)
{
  const double length = distance(a, c);
  if (length < 1e-6 || length > 0.20) return false;
  const double t = distance(a, b) / length;
  if (t <= 0 || t >= 1) return false;
  for (size_t i = 0; i < a.size(); ++i) {
    if (std::abs(std::lerp(a[i], c[i], t) - b[i]) > 1e-6) return false;
  }
  return true;
}
}  // namespace

Plan plan(const Follow::Goal &goal, const Joints &start, const Limits &limits)
{
  const auto &trajectory = goal.trajectory;
  if (trajectory.points.empty() || trajectory.points.size() > 10000 ||
      !goal.multi_dof_trajectory.points.empty() || !goal.multi_dof_trajectory.joint_names.empty()) {
    throw std::invalid_argument("expected 1..10000 six-axis joint waypoints");
  }
  if (!goal.path_tolerance.empty() || !goal.component_path_tolerance.empty() ||
      !goal.component_goal_tolerance.empty()) {
    throw std::invalid_argument("continuous path/component tolerances require a streaming controller");
  }
  const auto &names = trajectory.joint_names;
  std::array<size_t, 6> index{};
  for (size_t i = 0; i < index.size(); ++i) {
    const auto it = std::find(names.begin(), names.end(), joint_name(i));
    if (names.size() != index.size() || it == names.end()) {
      throw std::invalid_argument("expected joint1 through joint6 exactly once");
    }
    index[i] = it - names.begin();
  }
  Plan result;
  result.tolerance.fill(arrival);
  result.extra_time = seconds(goal.goal_time_tolerance);
  for (const auto &tolerance : goal.goal_tolerance) {
    const auto it = std::find(names.begin(), names.end(), tolerance.name);
    if (it == names.end() || !std::isfinite(tolerance.position) || tolerance.position < 0 ||
        tolerance.velocity != 0 || tolerance.acceleration != 0) {
      throw std::invalid_argument("only non-negative joint position goal tolerances are supported");
    }
    if (tolerance.position > 0) {
      auto i = std::find(index.begin(), index.end(), static_cast<size_t>(it - names.begin()));
      result.tolerance[i - index.begin()] = std::min(arrival, tolerance.position);
    }
  }

  Waypoint previous{start, 0};
  auto &points = result.points;
  for (const auto &point : trajectory.points) {
    if (point.positions.size() != 6 || !point.effort.empty() ||
        (!point.velocities.empty() && point.velocities.size() != 6) ||
        (!point.accelerations.empty() && point.accelerations.size() != 6)) {
      throw std::invalid_argument("invalid waypoint dimensions or unsupported effort");
    }
    Waypoint next{{}, seconds(point.time_from_start)};
    const double dt = next.time - previous.time;
    if (dt < 0 || (dt == 0 && !points.empty())) {
      throw std::invalid_argument("waypoint times must strictly increase");
    }
    for (size_t i = 0; i < 6; ++i) {
      const size_t j = index[i];
      next.q[i] = point.positions[j];
      const double velocity = point.velocities.empty() ? 0 : point.velocities[j];
      if (!std::isfinite(velocity) || std::abs(velocity) > limits[i].max_velocity ||
          (!point.accelerations.empty() && !std::isfinite(point.accelerations[j]))) {
        throw std::invalid_argument("invalid derivative or velocity limit exceeded for " + joint_name(i));
      }
      if (std::abs(next.q[i] - previous.q[i]) > (dt == 0 ? 0.01 : dt * limits[i].max_velocity + 1e-8)) {
        throw std::invalid_argument("start mismatch or segment too fast for " + joint_name(i));
      }
    }
    if (!within_limits(next.q, limits)) {
      throw std::invalid_argument("non-finite or out-of-range joint target");
    }
    if (points.size() >= 2 && redundant(points[points.size() - 2].q, points.back().q, next.q)) {
      points.pop_back();
    }
    points.push_back(next);
    previous = next;
  }
  return result;
}
}  // namespace utra_hardware
