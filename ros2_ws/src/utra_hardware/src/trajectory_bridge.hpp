#pragma once

#include "ethernet.hpp"
#include "trajectory.hpp"

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace utra_hardware
{
// Hosted by the controller-manager executor so the action and the hardware share
// one status stream, one lifecycle and one exclusive command connection.
class TrajectoryBridge final : public rclcpp::Node
{
public:
  TrajectoryBridge(std::shared_ptr<Telemetry> telemetry, const Limits &limits, bool read_only);
  void activate();
  bool deactivate();
  bool claim_positions(bool start);
  bool set_position(const Joints &q);
  bool read_only() const { return !commands_.has_value(); }

private:
  using GoalHandle = std::shared_ptr<rclcpp_action::ServerGoalHandle<Follow>>;
  using Diagnostics = diagnostic_msgs::msg::DiagnosticArray;
  struct Motion
  {
    Plan path;
    GoalHandle handle;
    Joints initial;
    uint64_t faults;
    Clock::time_point start;
    size_t index{};
    bool sent{};
    int settled{};
    Clock::time_point last_sample{}, deadline{};
    std::optional<Clock::time_point> paused{};
  };

  std::string interlock(const Sample &sample) const;
  std::string stop();
  void abort(const std::string &reason, int code = Follow::Result::PATH_TOLERANCE_VIOLATED);
  void accept(const GoalHandle &handle);
  rclcpp_action::CancelResponse cancel(const GoalHandle &handle);
  void update();
  void advance(Motion &motion, const Reports &reports);
  void feedback(const Motion &motion, const Sample &sample);
  std::string service(Opcode op, uint8_t value);
  void diagnostics();

  const std::shared_ptr<Telemetry> telemetry_;
  const Limits limits_;
  std::mutex mutex_;
  std::optional<CommandPort> commands_;
  bool active_{}, position_mode_{}, watchdog_tripped_{};
  std::string stop_error_;
  std::optional<Motion> motion_;
  rclcpp_action::Server<Follow>::SharedPtr action_;
  std::vector<rclcpp::ServiceBase::SharedPtr> services_;
  rclcpp::Publisher<Diagnostics>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr update_timer_, diagnostics_timer_;
};
}  // namespace utra_hardware
