#pragma once

#include "protocol.hpp"

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <joint_limits/joint_limits.hpp>

#include <string>

namespace utra_hardware
{
using Follow = control_msgs::action::FollowJointTrajectory;
using Limits = std::array<joint_limits::JointLimits, 6>;
constexpr double speed_cap = 0.20;  // rad/s
constexpr double acceleration_cap = 0.40;  // rad/s^2
constexpr double arrival = 0.003;  // rad

struct Waypoint
{
  Joints q;
  double time;
};

struct Plan
{
  std::vector<Waypoint> points;
  Joints tolerance;
  double extra_time{};
};

std::string joint_name(size_t i);
double distance(const Joints &a, const Joints &b);
bool within_limits(const Joints &q, const Limits &limits);
Plan plan(const Follow::Goal &goal, const Joints &start, const Limits &limits);
}  // namespace utra_hardware
