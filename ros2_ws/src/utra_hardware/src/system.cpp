#include "trajectory_bridge.hpp"

#include <hardware_interface/introspection.hpp>
#include <hardware_interface/system_interface.hpp>
#include <mock_components/generic_system.hpp>
#include <pal_statistics/pal_statistics_macros.hpp>
#include <pluginlib/class_list_macros.hpp>

#include <algorithm>
#include <cmath>

namespace utra_hardware
{
using hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;
using State = rclcpp_lifecycle::State;

// Jazzy's controller manager normally joins both publishers after their ROS
// context is invalid. Join them after its pre-shutdown callback, never on a
// hardware-only deactivate, cleanup or reload.
class StatisticsShutdown
{
public:
  void attach(const rclcpp::Node::SharedPtr &node)
  {
    context_ = node->get_node_base_interface()->get_context();
    callback_ = context_->add_pre_shutdown_callback([] {
      for (const auto *key : {hardware_interface::DEFAULT_REGISTRY_KEY, hardware_interface::CM_STATISTICS_KEY}) {
        if (auto registry = pal_statistics::getRegistry(key)) registry->stopPublisherThread();
      }
    });
  }

  ~StatisticsShutdown()
  {
    if (context_) context_->remove_pre_shutdown_callback(callback_);
  }

private:
  rclcpp::Context::SharedPtr context_;
  rclcpp::PreShutdownCallbackHandle callback_;
};

class UtraMockSystem final : public mock_components::GenericSystem
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams &params) override
  {
    const auto result = GenericSystem::on_init(params);
    if (result == CallbackReturn::SUCCESS && get_node()) shutdown_.attach(get_node());
    return result;
  }

private:
  StatisticsShutdown shutdown_;
};

class UtraSystemHardware final : public hardware_interface::SystemInterface
{
public:
  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams &params) override
  {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
    auto executor = params.executor.lock();
    const auto &info = get_hardware_info();
    if (!executor || info.joints.size() != 6) {
      RCLCPP_ERROR(get_logger(), "UTRA requires a controller-manager executor and six joints");
      return CallbackReturn::ERROR;
    }

    Limits limits;
    for (size_t i = 0; i < 6; ++i) {
      const auto &joint = info.joints[i];
      auto limit = info.limits.find(joint.name);
      const auto has = [&](const std::string &name) {
        return std::any_of(joint.state_interfaces.begin(), joint.state_interfaces.end(),
                           [&](const auto &interface) { return interface.name == name; });
      };
      if (joint.name != joint_name(i) || joint.command_interfaces.size() != 1 ||
          joint.command_interfaces.front().name != "position" || !has("position") ||
          !has("velocity") || !has("effort") || limit == info.limits.end() ||
          !limit->second.has_position_limits || !limit->second.has_velocity_limits) {
        RCLCPP_ERROR(get_logger(), "Incorrect UTRA interfaces or limits for joint%zu", i + 1);
        return CallbackReturn::ERROR;
      }
      limits[i] = limit->second;
      position_[i] = joint.name + "/position";
      velocity_[i] = joint.name + "/velocity";
      effort_[i] = joint.name + "/effort";
    }
    const auto &options = info.hardware_parameters;
    const auto flag = [&](const std::string &key, bool fallback) {
      const auto entry = options.find(key);
      if (entry == options.end()) return fallback;
      if (entry->second == "true") return true;
      if (entry->second == "false") return false;
      throw std::invalid_argument(key + " must be true or false");
    };
    try {
      const auto ip = options.contains("robot_ip") ? options.at("robot_ip") : "192.168.1.43";
      telemetry_ = std::make_shared<Telemetry>(ip, flag("read_config", false));
      bridge_ = std::make_shared<TrajectoryBridge>(telemetry_, limits, flag("read_only", true));
    } catch (const std::invalid_argument &e) {
      RCLCPP_ERROR(get_logger(), "%s", e.what());
      return CallbackReturn::ERROR;
    }
    executor->add_node(bridge_);
    shutdown_.attach(bridge_);
    return CallbackReturn::SUCCESS;
  }

  ~UtraSystemHardware() override
  {
    if (bridge_) bridge_->deactivate();
  }

  CallbackReturn on_configure(const State &) override
  {
    telemetry_->start();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const State &) override
  {
    if (!telemetry_->wait_for_sample()) {
      RCLCPP_ERROR(get_logger(), "No valid 30002 scan: %s", telemetry_->latest().sample.problem.c_str());
      return CallbackReturn::FAILURE;
    }
    const auto sample = telemetry_->latest().sample;
    if (!sample.fresh()) return CallbackReturn::FAILURE;
    publish(sample);
    seed(sample.status.q);
    bridge_->activate();
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const State &) override
  {
    return bridge_->deactivate() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  CallbackReturn on_cleanup(const State &) override
  {
    const bool stopped = !bridge_ || bridge_->deactivate();
    if (telemetry_) telemetry_->close();
    return stopped ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
  }

  CallbackReturn on_shutdown(const State &state) override { return on_cleanup(state); }
  CallbackReturn on_error(const State &state) override { return on_cleanup(state); }

  Result prepare_command_mode_switch(const std::vector<std::string> &start,
                                     const std::vector<std::string> &) override
  {
    const auto count = std::count_if(position_.begin(), position_.end(), [&](const auto &name) {
      return std::find(start.begin(), start.end(), name) != start.end();
    });
    if (count && (bridge_->read_only() || count != 6)) {
      RCLCPP_ERROR(get_logger(), "%s", bridge_->read_only() ?
        "read_only: refusing position controller activation" : "Claim all six UTRA joints together");
      return Result::ERROR;
    }
    return Result::OK;
  }

  Result perform_command_mode_switch(const std::vector<std::string> &start,
                                     const std::vector<std::string> &stop) override
  {
    if (std::find(stop.begin(), stop.end(), position_[0]) != stop.end()) {
      if (!bridge_->claim_positions(false)) return Result::ERROR;
    }
    if (std::find(start.begin(), start.end(), position_[0]) != start.end()) {
      if (!bridge_->claim_positions(true)) return Result::ERROR;
      seed(telemetry_->latest().sample.status.q);
    }
    return Result::OK;
  }

  Result read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    const auto sample = telemetry_->latest().sample;
    if (!sample.fresh()) {
      // Do not substitute zeros or expose invalid floats during a reconnect.
      if (Clock::now() - sample.received > std::chrono::seconds(1)) {
        RCLCPP_ERROR(get_logger(), "Status lost for 1 s; stopping UTRA hardware: %s", sample.problem.c_str());
        return Result::ERROR;
      }
      return Result::OK;
    }
    publish(sample);
    return Result::OK;
  }

  Result write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    Joints target;
    for (size_t i = 0; i < 6; ++i) target[i] = get_command(position_[i]);
    if (target == last_command_) return Result::OK;
    if (!bridge_->set_position(target)) {
      RCLCPP_ERROR(get_logger(), "Refusing %s position command; use discrete FollowJointTrajectory",
                   bridge_->read_only() ? "read_only" : "invalid, unclaimed or streaming");
      return Result::ERROR;
    }
    last_command_ = target;
    return Result::OK;
  }

private:
  void seed(const Joints &q)
  {
    last_command_ = q;
    for (size_t i = 0; i < 6; ++i) set_command(position_[i], q[i]);
  }

  void publish(const Sample &sample)
  {
    for (size_t i = 0; i < 6; ++i) {
      set_state(position_[i], sample.status.q[i]);
      set_state(velocity_[i], sample.velocity[i]);
      set_state(effort_[i], sample.status.tau[i]);
    }
  }

  std::shared_ptr<Telemetry> telemetry_;
  std::shared_ptr<TrajectoryBridge> bridge_;
  StatisticsShutdown shutdown_;
  std::array<std::string, 6> position_, velocity_, effort_;
  Joints last_command_{};
};
}  // namespace utra_hardware

PLUGINLIB_EXPORT_CLASS(utra_hardware::UtraSystemHardware, hardware_interface::SystemInterface)
PLUGINLIB_EXPORT_CLASS(utra_hardware::UtraMockSystem, hardware_interface::SystemInterface)
