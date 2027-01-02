#include "ethernet.hpp"

#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <system_error>

namespace utra_hardware
{
using namespace std::chrono_literals;

class Socket
{
public:
  Socket() = default;
  Socket(const Socket &) = delete;
  Socket &operator=(const Socket &) = delete;
  ~Socket() { if (fd_ >= 0) ::close(fd_); }

  void connect(const std::string &ip, uint16_t port, Clock::time_point until)
  {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &address.sin_addr) != 1) {
      throw std::runtime_error("robot_ip must be a numeric IPv4 address");
    }
    fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd_ < 0) fail("socket");
    if (::connect(fd_, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0) {
      if (errno != EINPROGRESS) fail("connect");
      wait(POLLOUT, until);
      int error = 0;
      socklen_t size = sizeof(error);
      if (::getsockopt(fd_, SOL_SOCKET, SO_ERROR, &error, &size) < 0) fail("getsockopt");
      if (error) throw std::system_error(error, std::generic_category(), "connect");
    }
  }

  void receive(std::span<uint8_t> bytes, Clock::time_point until)
  {
    while (!bytes.empty()) {
      wait(POLLIN, until);
      const auto n = ::recv(fd_, bytes.data(), bytes.size(), 0);
      if (n == 0) throw std::runtime_error("report or command socket closed");
      if (n < 0) {
        if (errno == EINTR || errno == EAGAIN) continue;
        fail("recv");
      }
      bytes = bytes.subspan(n);
    }
  }

  void send(std::span<const uint8_t> bytes, Clock::time_point until)
  {
    while (!bytes.empty()) {
      wait(POLLOUT, until);
      const auto n = ::send(fd_, bytes.data(), bytes.size(), MSG_NOSIGNAL);
      if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
      if (n <= 0) fail("send");
      bytes = bytes.subspan(n);
    }
  }

private:
  [[noreturn]] static void fail(const char *operation)
  {
    throw std::system_error(errno, std::generic_category(), operation);
  }

  void wait(short events, Clock::time_point until) const
  {
    pollfd pfd{fd_, events, 0};
    for (;;) {
      const auto left = std::chrono::ceil<std::chrono::milliseconds>(until - Clock::now());
      if (left <= 0ms) break;
      const int ready = ::poll(&pfd, 1, static_cast<int>(left.count()));
      if (ready > 0) return;  // recv/send or SO_ERROR identifies hangups and errors.
      if (ready == 0) break;
      if (errno != EINTR) fail("poll");
    }
    throw std::runtime_error("TCP deadline expired");
  }

  int fd_{-1};
};

Telemetry::Telemetry(std::string address, bool config) : ip(std::move(address)), read_config(config)
{
  in_addr parsed{};
  if (inet_pton(AF_INET, ip.c_str(), &parsed) != 1) {
    throw std::invalid_argument("robot_ip must be a numeric IPv4 address");
  }
}

void Telemetry::start()
{
  status_thread_ = std::jthread([this](std::stop_token stop) { monitor(stop, false); });
  if (read_config) {
    config_thread_ = std::jthread([this](std::stop_token stop) { monitor(stop, true); });
  }
}

void Telemetry::close()
{
  status_thread_.request_stop();
  config_thread_.request_stop();
  if (status_thread_.joinable()) status_thread_.join();
  if (config_thread_.joinable()) config_thread_.join();
  std::lock_guard lock(mutex_);
  reports_ = {};
}

bool Telemetry::wait_for_sample()
{
  std::unique_lock lock(mutex_);
  return changed_.wait_for(lock, 3s, [this] { return reports_.sample.fresh(); });
}

Reports Telemetry::latest() const
{
  std::lock_guard lock(mutex_);
  return reports_;
}

void Telemetry::monitor(std::stop_token stop, bool config)
{
  Bytes frame(config ? config_size : status_size);
  while (!stop.stop_requested()) {
    try {
      Socket socket;
      socket.connect(ip, config ? 30003 : 30002, Clock::now() + 300ms);
      while (!stop.stop_requested()) {
        // One deadline for the entire report, including fragmented TCP reads.
        socket.receive(frame, Clock::now() + (config ? 500ms : watchdog));
        if (config) {
          auto settings = decode_config(frame);
          std::lock_guard lock(mutex_);
          reports_.config = settings;
          reports_.config_problem.clear();
          continue;
        }
        Status status;
        try {
          status = decode_status(frame);
        } catch (const InvalidScan &bad) {
          // The header and frame boundary are valid. Keep the fault code, not the floats.
          std::lock_guard lock(mutex_);
          auto &s = reports_.sample;
          s.problem = bad.what();
          s.status.err_code = bad.err_code;
          ++s.faults;
          continue;
        }
        const auto now = Clock::now();
        std::lock_guard lock(mutex_);
        auto &s = reports_.sample;
        const double dt = std::chrono::duration<double>(now - s.received).count();
        if (s.fresh() && dt >= 0.001) {
          const double alpha = dt / (0.03 + dt);
          for (size_t i = 0; i < 6; ++i) {
            const double dq = (status.q[i] - s.status.q[i]) / dt;
            s.velocity[i] += alpha * (dq - s.velocity[i]);
          }
        } else {
          s.velocity.fill(0);
        }
        // Remember even a single bad scan between two ROS callbacks.
        if (!s.fresh() || status.err_code || status.war_code || status.motion_status > 3 ||
            status.motion_mode != 0 || !status.powered()) {
          ++s.faults;
        }
        s.status = status;
        s.received = now;
        s.problem.clear();
        changed_.notify_all();
      }
    } catch (const std::runtime_error &error) {
      {
        std::lock_guard lock(mutex_);
        if (config) {
          reports_.config.reset();
          reports_.config_problem = error.what();
        } else {
          reports_.sample.problem = error.what();
          ++reports_.sample.faults;
        }
      }
      std::this_thread::sleep_for(100ms);
    }
  }
}

CommandPort::CommandPort(const std::string &ip)
{
  if (ip != "127.0.0.1") {
    throw std::invalid_argument("Phase 1 writes require the 127.0.0.1 mock; use read_only:=true");
  }
}

CommandPort::~CommandPort() = default;

void CommandPort::close()
{
  socket_.reset();
}

void CommandPort::transact(const Bytes &request)
{
  const auto deadline = Clock::now() + watchdog;
  if (request.size() < 6) throw std::invalid_argument("invalid UTRC request");
  try {
    if (!socket_) {
      socket_ = std::make_unique<Socket>();
      socket_->connect("127.0.0.1", 502, deadline);
    }
    socket_->send(request, deadline);
    std::array<uint8_t, 3> head{};
    socket_->receive(head, deadline);
    Bytes reply((head[2] & 0x7f) + 5);
    std::copy(head.begin(), head.end(), reply.begin());
    socket_->receive(std::span(reply).subspan(head.size()), deadline);
    decode_reply(reply, static_cast<Opcode>(request[3] & 0x7f));
  } catch (const std::runtime_error &) {
    // The request may already have run. Never resend it or reuse a desynchronised socket.
    close();
    throw;
  }
}
}  // namespace utra_hardware
