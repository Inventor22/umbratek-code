#pragma once

#include "protocol.hpp"

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace utra_hardware
{
using Clock = std::chrono::steady_clock;
constexpr auto watchdog = std::chrono::milliseconds(100);

struct Sample
{
  Status status{};
  Joints velocity{};
  Clock::time_point received{};
  std::string problem{"waiting for status"};
  uint64_t faults{};
  bool fresh() const { return problem.empty() && Clock::now() - received <= watchdog; }
};

struct Reports
{
  Sample sample;
  std::optional<Config> config;
  std::string config_problem;
};

class Telemetry
{
public:
  Telemetry(std::string ip, bool read_config);
  void start();
  void close();
  bool wait_for_sample();
  Reports latest() const;
  const std::string ip;
  const bool read_config;

private:
  void monitor(std::stop_token stop, bool config);
  mutable std::mutex mutex_;
  std::condition_variable changed_;
  Reports reports_;
  std::jthread status_thread_, config_thread_;
};

class Socket;

// Only the single command owner constructs this object, and only after explicit opt-in.
class CommandPort
{
public:
  explicit CommandPort(const std::string &ip);
  ~CommandPort();
  void transact(const Bytes &request);
  void close();

private:
  std::unique_ptr<Socket> socket_;
};
}  // namespace utra_hardware
