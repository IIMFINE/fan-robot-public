#pragma once
#include <mutex>
#include "fan_robot_hal/config.hpp"
#include "fan_robot_hal/servo_command.hpp"

namespace fan_robot_hal {
enum class ServoBusMode { Control, ZeroCalibration };

struct ServoConfig {
  std::string name;
  ServoId id{};
  int zero_tick{}, direction{}, min_tick{}, max_tick{};
  double ticks_per_rad{}, min_angle_rad{}, max_angle_rad{};
  std::uint16_t speed{};
  std::uint8_t acceleration{};
};
using ServoConfigView = const ServoConfig &;
ServoConfig servo_config(const AxisConfig &, const HalConfig &);

struct FeedbackSnapshot {
  int position_tick{};
  bool valid{};
  Time sampled_at{};
  ServoStatus last_error{ServoStatus::Closed};
  bool torque_enabled{};
  bool torque_valid{};
  Time torque_sampled_at{};
};

// Owned by one Servo; its requests carry a shared sink so queued work never
// outlives the state it updates. Every field is protected by the same lock.
class ServoState {
public:
  FeedbackSnapshot feedback() const noexcept;
  bool ready() const noexcept;
  void set_ready(bool) noexcept;
  void update(const ServoResult &) noexcept;
  void invalidate(ServoStatus) noexcept;
  void set_torque_state(bool enabled, Time sampled_at, bool valid = true) noexcept;
private:
  mutable std::mutex mutex_;
  FeedbackSnapshot feedback_;
  bool ready_{};
};

class Servo {
public:
  virtual ~Servo() = default;
  virtual ServoId id() const noexcept = 0;
  virtual ServoConfigView config() const noexcept = 0;
  // Return queue acceptance only; execution completes on the SDK worker.
  virtual bool set_position(Tick, Deadline, CommandOptions = {}) = 0;
  virtual bool set_torque(TorqueState, Deadline) = 0;
  virtual CommandFuture set_torque_with_ack(TorqueState, Deadline) = 0;
  virtual CommandFuture set_position_with_ack(Tick, Deadline, CommandOptions = {}) = 0;
  virtual FeedbackSnapshot feedback() const noexcept = 0;
  // Bounded convenience calls retained for calibration and existing callers.
  void write_position(Tick tick);
  int read_position() const;
};

class FeetechServo final : public Servo {
public:
  FeetechServo(ServoConfig, std::shared_ptr<ServoCommandPort>, std::shared_ptr<ServoState>);
  ServoId id() const noexcept override { return config_.id; }
  ServoConfigView config() const noexcept override { return config_; }
  bool set_position(Tick, Deadline, CommandOptions = {}) override;
  bool set_torque(TorqueState, Deadline) override;
  CommandFuture set_torque_with_ack(TorqueState, Deadline) override;
  CommandFuture set_position_with_ack(Tick, Deadline, CommandOptions = {}) override;
  FeedbackSnapshot feedback() const noexcept override { return state_->feedback(); }
private:
  bool submit(ServoRequest);
  ServoRequest position_request(Tick, Deadline, CommandOptions) const;
  const ServoConfig config_;
  const std::shared_ptr<ServoCommandPort> port_;
  const std::shared_ptr<ServoState> state_;
};

class MockServo final : public Servo {
public:
  explicit MockServo(ServoConfig, ServoBusMode = ServoBusMode::Control);
  void open();
  void close() noexcept;
  ServoId id() const noexcept override { return config_.id; }
  ServoConfigView config() const noexcept override { return config_; }
  bool set_position(Tick, Deadline, CommandOptions = {}) override;
  bool set_torque(TorqueState, Deadline) override;
  CommandFuture set_torque_with_ack(TorqueState, Deadline) override;
  CommandFuture set_position_with_ack(Tick, Deadline, CommandOptions = {}) override;
  FeedbackSnapshot feedback() const noexcept override;
private:
  ServoResult apply_position(Tick, Deadline, CommandOptions);
  const ServoConfig config_;
  const ServoBusMode mode_;
  ServoState state_;
  mutable std::mutex motion_mutex_;
  std::optional<Tick> target_;
};
}
