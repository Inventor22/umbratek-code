#include "trajectory_bridge.hpp"

#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <utra_hardware/srv/set_sensitivity.hpp>

#include <algorithm>
#include <cmath>

namespace utra_hardware
{
using namespace std::chrono_literals;
using Trigger = std_srvs::srv::Trigger;
using SetBool = std_srvs::srv::SetBool;
using Sensitivity = srv::SetSensitivity;

namespace
{
Follow::Result::SharedPtr result(int code, const std::string &message)
{
  auto response = std::make_shared<Follow::Result>();
  response->error_code = code;
  response->error_string = message;
  return response;
}

Clock::duration seconds(double value)
{
  return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(value));
}
}  // namespace

TrajectoryBridge::TrajectoryBridge(std::shared_ptr<Telemetry> telemetry, const Limits &limits,
                                   bool read_only)
: Node("utra_trajectory_bridge", rclcpp::NodeOptions().use_global_arguments(false)),
  telemetry_(std::move(telemetry)), limits_(limits)
{
  if (!read_only) commands_.emplace(telemetry_->ip);
  RCLCPP_INFO(get_logger(), "%s: %s", telemetry_->ip.c_str(),
              read_only ? "read_only: report sockets only; all commands disabled" :
                          "loopback mock commands enabled");

  action_ = rclcpp_action::create_server<Follow>(
    this, "/utra_controller/follow_joint_trajectory",
    [this](const auto &, const auto &) {
      std::lock_guard lock(mutex_);
      return motion_ || position_mode_ ? rclcpp_action::GoalResponse::REJECT :
                                         rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    },
    [this](const GoalHandle &goal) { return cancel(goal); },
    [this](const GoalHandle &goal) { accept(goal); });

  const auto trigger = [this](const char *name, uint8_t state) {
    services_.push_back(create_service<Trigger>(name,
      [this, state](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
        reply->message = service(Opcode::state, state);
        reply->success = reply->message.empty();
      }));
  };
  trigger("/utra/stop", 4);
  trigger("/utra/pause", 3);
  trigger("/utra/resume", 0);
  services_.push_back(create_service<SetBool>("/utra/set_freedrive",
    [this](SetBool::Request::SharedPtr request, SetBool::Response::SharedPtr reply) {
      reply->message = service(Opcode::mode, request->data ? 2 : 0);
      reply->success = reply->message.empty();
    }));
  const auto sensitivity = [this](const char *name, Opcode op) {
    services_.push_back(create_service<Sensitivity>(name,
      [this, op](Sensitivity::Request::SharedPtr request, Sensitivity::Response::SharedPtr reply) {
        reply->message = service(op, request->level);
        reply->success = reply->message.empty();
      }));
  };
  sensitivity("/utra/set_collision_sensitivity", Opcode::collision);
  sensitivity("/utra/set_teach_sensitivity", Opcode::teach);
  publisher_ = create_publisher<Diagnostics>("/utra/status", 5);
  diagnostics_timer_ = create_wall_timer(100ms, [this] { diagnostics(); });
  update_timer_ = create_wall_timer(10ms, [this] { update(); });
}

void TrajectoryBridge::activate()
{
  std::lock_guard lock(mutex_);
  active_ = true;
  watchdog_tripped_ = false;
}

bool TrajectoryBridge::deactivate()
{
  std::lock_guard lock(mutex_);
  if (active_ && commands_) {
    abort("hardware deactivated");
    commands_->close();
  }
  position_mode_ = active_ = false;
  return stop_error_.empty();
}

std::string TrajectoryBridge::interlock(const Sample &sample) const
{
  if (read_only()) return "read_only: execution disabled";
  if (!active_) return "hardware inactive";
  if (watchdog_tripped_ || !sample.fresh()) return "status watchdog tripped";
  if (!stop_error_.empty()) return stop_error_;
  const auto &s = sample.status;
  if (s.err_code || s.war_code || s.motion_status > 3) return "controller fault, warning or stop";
  if (!s.powered()) return "not all axes enabled with brakes released";
  if (!within_limits(s.q, limits_)) return "measured position outside joint limits";
  return {};
}

bool TrajectoryBridge::claim_positions(bool start)
{
  std::lock_guard lock(mutex_);
  const auto sample = telemetry_->latest().sample;
  if (start && (motion_ || !interlock(sample).empty() || !sample.status.idle() ||
                sample.status.motion_mode != 0)) return false;
  if (!start && position_mode_ && motion_) abort("position controller deactivated");
  position_mode_ = start;
  return stop_error_.empty();
}

bool TrajectoryBridge::set_position(const Joints &q)
{
  std::lock_guard lock(mutex_);
  const auto sample = telemetry_->latest().sample;
  if (!position_mode_ || motion_ || !interlock(sample).empty() || !sample.status.idle() ||
      sample.status.motion_mode != 0 || !within_limits(q, limits_) ||
      distance(sample.status.q, q) > 0.10) return false;
  Plan path;
  path.points.push_back({q, distance(sample.status.q, q) / speed_cap});
  path.tolerance.fill(arrival);
  motion_ = Motion{std::move(path), nullptr, sample.status.q, sample.faults, Clock::now()};
  return true;
}

std::string TrajectoryBridge::stop()
{
  try {
    commands_->transact(encode(Opcode::state, 4));
    stop_error_.clear();
  } catch (const std::runtime_error &e) {
    stop_error_ = std::string("STOP not acknowledged: ") + e.what();
    RCLCPP_ERROR(get_logger(), "%s", stop_error_.c_str());
  }
  return stop_error_;
}

void TrajectoryBridge::abort(const std::string &reason, int code)
{
  stop();
  if (!motion_) return;
  auto goal = motion_->handle;
  motion_.reset();
  const std::string message = reason + (stop_error_.empty() ? "; STOP acknowledged" : "; " + stop_error_);
  RCLCPP_WARN(get_logger(), "%s", message.c_str());
  if (goal && rclcpp::ok()) {
    if (goal->is_canceling()) goal->canceled(result(code, message));
    else goal->abort(result(code, message));
  }
}

std::string TrajectoryBridge::service(Opcode op, uint8_t value)
{
  std::lock_guard lock(mutex_);
  if (read_only()) return "read_only: command refused";
  if (!active_) return "hardware inactive";
  if (op == Opcode::state && value == 4) {
    abort("STOP requested");
    return stop_error_;
  }
  const auto sample = telemetry_->latest().sample;
  const auto refusal = interlock(sample);
  if (!refusal.empty()) return refusal;
  if (op != Opcode::state && (motion_ || position_mode_ || !sample.status.idle())) {
    return "requires an idle controller";
  }
  if (sample.status.motion_mode != 0 && !(op == Opcode::mode && value == 0)) {
    return "not in position mode";
  }
  try {
    commands_->transact(encode(op, value));
  } catch (const std::invalid_argument &e) {
    return e.what();
  } catch (const std::runtime_error &e) {
    abort(e.what());
    return std::string(e.what()) + (stop_error_.empty() ? "" : "; " + stop_error_);
  }
  if (motion_ && value == 3 && !motion_->paused) motion_->paused = Clock::now();
  if (motion_ && value == 0 && motion_->paused) {
    const auto delay = Clock::now() - *motion_->paused;
    motion_->start += delay;
    motion_->deadline += delay;
    motion_->paused.reset();
  }
  return {};
}

void TrajectoryBridge::accept(const GoalHandle &handle)
{
  std::lock_guard lock(mutex_);
  const auto sample = telemetry_->latest().sample;
  const auto &goal = *handle->get_goal();
  std::string reason = interlock(sample);
  if (reason.empty() && (motion_ || position_mode_ || !sample.status.idle() ||
                         sample.status.motion_mode != 0)) {
    reason = "controller is busy or not in position mode";
  }
  if (!reason.empty()) {
    // A bare ROS goal rejection has no error_string. Return the reason without dispatching.
    handle->abort(result(Follow::Result::INVALID_GOAL, reason));
    return;
  }
  const auto &stamp = goal.trajectory.header.stamp;
  if (stamp.sec < 0 || stamp.nanosec >= 1000000000) {
    handle->abort(result(Follow::Result::INVALID_GOAL, "invalid trajectory timestamp"));
    return;
  }
  const rclcpp::Time requested(stamp);
  const auto delay = requested.nanoseconds() == 0 ? 0.0 : (requested - now()).seconds();
  if (delay < 0) {
    handle->abort(result(Follow::Result::OLD_HEADER_TIMESTAMP, "trajectory starts in the past"));
    return;
  }
  try {
    auto path = plan(goal, sample.status.q, limits_);
    motion_ = Motion{std::move(path), handle, sample.status.q, sample.faults, Clock::now() + seconds(delay)};
  } catch (const std::invalid_argument &e) {
    handle->abort(result(Follow::Result::INVALID_GOAL, e.what()));
  }
}

rclcpp_action::CancelResponse TrajectoryBridge::cancel(const GoalHandle &handle)
{
  std::lock_guard lock(mutex_);
  if (!motion_ || motion_->handle != handle) return rclcpp_action::CancelResponse::REJECT;
  // ROS transitions the handle to CANCELING only after this callback returns.
  stop();
  return rclcpp_action::CancelResponse::ACCEPT;
}

void TrajectoryBridge::update()
{
  std::lock_guard lock(mutex_);
  if (read_only() || !active_) return;
  if (motion_ && motion_->handle && motion_->handle->is_canceling()) {
    const auto message = stop_error_.empty() ? "Canceled; STOP acknowledged" : stop_error_;
    motion_->handle->canceled(result(Follow::Result::PATH_TOLERANCE_VIOLATED, message));
    motion_.reset();
    return;
  }
  const auto reports = telemetry_->latest();
  const auto &s = reports.sample;
  if (!s.fresh() && !watchdog_tripped_) {
    watchdog_tripped_ = true;
    RCLCPP_ERROR(get_logger(), "Status watchdog tripped. Reactivate hardware before any further motion.");
    abort("stale or invalid status: " + s.problem);
    return;
  }
  if (!motion_) return;
  auto reason = interlock(s);
  if (!reason.empty() || s.faults != motion_->faults || s.status.motion_mode != 0) {
    abort(reason.empty() ? "status discontinuity or mode change" : reason);
    return;
  }
  if (motion_->paused || Clock::now() < motion_->start) return;
  try {
    advance(*motion_, reports);
  } catch (const std::runtime_error &e) {
    abort(e.what());
  }
}

void TrajectoryBridge::advance(Motion &motion, const Reports &reports)
{
  const auto &s = reports.sample;
  const auto &path = motion.path;
  const auto &point = path.points[motion.index];
  const auto time = Clock::now();
  const bool last = motion.index + 1 == path.points.size();
  if ((path.extra_time > 0 && time > motion.start + seconds(path.points.back().time + path.extra_time)) ||
      (motion.sent && time > motion.deadline)) {
    abort("waypoint did not settle before deadline", Follow::Result::GOAL_TOLERANCE_VIOLATED);
    return;
  }

  if (!motion.sent) {
    if (!s.status.idle()) throw std::runtime_error("unexpected motion or nonempty queue");
    const auto &expected = motion.index ? path.points[motion.index - 1].q : motion.initial;
    if (distance(s.status.q, expected) > 0.01) {
      throw std::runtime_error("position changed before waypoint dispatch");
    }
    const double step = distance(point.q, s.status.q);
    const double dt = point.time - (motion.index ? path.points[motion.index - 1].time : 0.0);
    const double speed = dt > 0 ? std::min(speed_cap, step / dt) : speed_cap;
    double accel = acceleration_cap;
    if (telemetry_->read_config) {
      if (!reports.config || reports.config->values[4] < 0.001f) {
        throw std::runtime_error("no valid joint acceleration setting");
      }
      accel = std::min(accel, reports.config->values[4] * 0.999);
    }
    if (step > 1e-6) {
      std::array<float, 9> move{};
      std::copy(point.q.begin(), point.q.end(), move.begin());
      move[6] = static_cast<float>(speed);
      move[7] = static_cast<float>(accel);
      commands_->transact(encode(Opcode::movej, move));
    }
    motion.sent = true;
    motion.last_sample = Clock::now();
    motion.deadline = time + seconds(std::max(dt, step / speed_cap) + 2 * speed / accel + 2.0);
    motion.settled = 0;
    return;
  }
  if (s.received <= motion.last_sample) return;
  motion.last_sample = s.received;
  if (motion.handle) feedback(motion, s);
  bool arrived = s.status.idle();
  for (size_t i = 0; i < 6; ++i) {
    const double tolerance = last ? path.tolerance[i] : arrival;
    if (std::abs(s.status.q[i] - point.q[i]) > tolerance || std::abs(s.velocity[i]) > 0.03) {
      arrived = false;
    }
  }
  motion.settled = arrived ? motion.settled + 1 : 0;
  if (motion.settled < 2 || time < motion.start + seconds(point.time)) return;
  if (last) {
    if (motion.handle) motion.handle->succeed(result(Follow::Result::SUCCESSFUL, "settled"));
    motion_.reset();
  } else {
    ++motion.index;
    motion.sent = false;
  }
}

void TrajectoryBridge::feedback(const Motion &motion, const Sample &sample)
{
  auto feedback = std::make_shared<Follow::Feedback>();
  feedback->header.stamp = now();
  feedback->desired.time_from_start = rclcpp::Duration::from_seconds(motion.path.points[motion.index].time);
  feedback->actual.time_from_start = rclcpp::Duration(Clock::now() - motion.start);
  const auto &target = motion.path.points[motion.index].q;
  for (size_t i = 0; i < 6; ++i) {
    feedback->joint_names.push_back(joint_name(i));
    feedback->desired.positions.push_back(target[i]);
    feedback->actual.positions.push_back(sample.status.q[i]);
    feedback->actual.velocities.push_back(sample.velocity[i]);
    feedback->error.positions.push_back(target[i] - sample.status.q[i]);
  }
  motion.handle->publish_feedback(feedback);
}

void TrajectoryBridge::diagnostics()
{
  std::lock_guard lock(mutex_);
  using State = diagnostic_msgs::msg::DiagnosticStatus;
  const auto reports = telemetry_->latest();
  const auto &sample = reports.sample;
  const auto &s = sample.status;
  Diagnostics message;
  message.header.stamp = now();
  auto &state = message.status.emplace_back();
  state.name = "UTRA/Stage 7";
  state.hardware_id = telemetry_->ip;
  state.message = read_only() ? "read_only" : "mock command mode";
  if (!stop_error_.empty() || watchdog_tripped_) {
    state.level = State::ERROR;
    state.message = !stop_error_.empty() ? stop_error_ : "watchdog tripped";
  } else if (!sample.fresh() || !active_) {
    state.level = State::STALE;
    state.message = !active_ ? "inactive" : (sample.problem.empty() ? "stale status" : sample.problem);
  } else if (s.err_code || s.war_code || !reports.config_problem.empty()) {
    state.level = s.err_code ? State::ERROR : State::WARN;
    state.message = s.err_code || s.war_code ? "controller fault or warning" : reports.config_problem;
  }
  const auto add = [&](const std::string &key, const std::string &value) {
    auto &field = state.values.emplace_back();
    field.key = key;
    field.value = value;
  };
  add("read_only", read_only() ? "true" : "false");
  add("motion_status", std::to_string(s.motion_status));
  add("motion_mode", std::to_string(s.motion_mode));
  add("mt_brake", std::to_string(s.mt_brake));
  add("mt_able", std::to_string(s.mt_able));
  add("err_code", std::to_string(s.err_code));
  add("war_code", std::to_string(s.war_code));
  add("cmd_num", std::to_string(s.cmd_num));
  add("status_age_ms", std::to_string(
    std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - sample.received).count()));
  if (reports.config) {
    static constexpr const char *fields[] = {
      "linear_acc", "linear_jerk", "rotation_acc", "rotation_jerk", "joint_acc", "joint_jerk",
      "offset_x", "offset_y", "offset_z", "offset_roll", "offset_pitch", "offset_yaw",
      "load_kg", "load_x", "load_y", "load_z", "gravity_x", "gravity_y", "gravity_z"};
    const auto &c = *reports.config;
    for (size_t i = 0; i < c.values.size(); ++i) {
      add(fields[i], std::isfinite(c.values[i]) ? std::to_string(c.values[i]) : "unavailable");
    }
    add("collision_sensitivity", std::to_string(c.collision));
    add("teach_sensitivity", std::to_string(c.teach));
  }
  publisher_->publish(message);
}
}  // namespace utra_hardware
