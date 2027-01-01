#pragma once
#include <mutex>
#include "fan_robot_hal/hardware.hpp"

namespace fan_robot_hal {
class HalController {
public:
  HalController(HalConfig config, Hardware &hardware);
  ~HalController();
  bool start(Time now);
  bool submit(const Json &command, Time now);
  void invalidate();
  void tick(Time now);
  void shutdown();
  Json state(Time now);
private:
  enum class Stage { Disarmed, Preloading, Enabling, Armed, Disabling };
  void stop_locked();
  void disarm_locked();
  void fault_locked(const std::string &reason);
  void start_torque_locked(bool enabled);
  bool poll_operations_locked();
  void feedback_locked(std::size_t index, Time now);
  const HalConfig config_;
  DeviceRegistry registry_;
  Hardware &hardware_;
  std::mutex mutex_;
  StreamGuard input_;
  Targets pending_;
  std::array<float, 3> fan_targets_{};
  std::array<std::optional<Time>, 3> fan_received_{};
  std::array<FeedbackSnapshot, 6> feedback_{};
  std::vector<CommandFuture> operations_;
  Stage stage_{Stage::Disarmed};
  std::string state_{"STARTING"}, fault_, stream_id_{new_stream_id()};
  std::int64_t state_sequence_{}, applied_sequence_{-1}, servo_writes_{}, fan_writes_{};
  bool stop_pending_{}, active_{}, fan_write_ok_{}, closed_{};
};
}
