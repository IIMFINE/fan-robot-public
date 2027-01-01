#include "fan_robot_hal/servo.hpp"

namespace fan_robot_hal {
MockServo::MockServo(ServoConfig config, ServoBusMode mode)
    : config_(std::move(config)), mode_(mode) {}

void MockServo::open() {
  std::lock_guard lock(motion_mutex_);
  if (state_.ready()) return;
  ServoResult result;
  result.id = id();
  result.position_tick = config_.zero_tick;
  result.sampled_at = Clock::now();
  state_.update(result);
  state_.set_torque_state(false, result.sampled_at);
  state_.set_ready(true);
  target_.reset();
}

void MockServo::close() noexcept { state_.invalidate(ServoStatus::Closed); }

bool MockServo::set_position(Tick tick, Deadline deadline, CommandOptions options) {
  return apply_position(tick, deadline, std::move(options)).accepted();
}

bool MockServo::set_torque(TorqueState torque, Deadline deadline) {
  std::lock_guard lock(motion_mutex_);
  if (!state_.ready() || Clock::now() >= deadline ||
      (mode_ == ServoBusMode::ZeroCalibration && torque == TorqueState::Enabled)) return false;
  state_.set_torque_state(torque == TorqueState::Enabled, Clock::now());
  if (torque == TorqueState::Enabled && target_) {
    ServoResult result;
    result.position_tick = *target_;
    result.sampled_at = Clock::now();
    state_.update(result);
  }
  if (torque == TorqueState::Disabled) target_.reset();
  return true;
}

CommandFuture MockServo::set_torque_with_ack(TorqueState torque, Deadline deadline) {
  ServoRequest request;
  request.id = id();
  request.operation = ServoOperation::SetTorque;
  request.torque = torque;
  request.deadline = deadline;
  if (!set_torque(torque, deadline))
    return completed_command(result_for(request, ServoStatus::DeviceError,
                                        "mock torque change rejected"));
  auto result = result_for(request, ServoStatus::Accepted);
  result.confirmation = ServoConfirmation::DeviceAck;
  result.torque_enabled = torque == TorqueState::Enabled;
  result.sampled_at = Clock::now();
  return completed_command(std::move(result));
}

CommandFuture MockServo::set_position_with_ack(Tick tick, Deadline deadline, CommandOptions options) {
  return completed_command(apply_position(tick, deadline, std::move(options)));
}

FeedbackSnapshot MockServo::feedback() const noexcept {
  auto snapshot = state_.feedback();
  // A simulated position is sampled synchronously, including while stationary.
  if (snapshot.valid) snapshot.sampled_at = Clock::now();
  if (snapshot.torque_valid) snapshot.torque_sampled_at = Clock::now();
  return snapshot;
}

ServoResult MockServo::apply_position(Tick tick, Deadline deadline, CommandOptions options) {
  std::lock_guard lock(motion_mutex_);
  ServoRequest request;
  request.id = id();
  request.operation = ServoOperation::SetPosition;
  request.tick = tick;
  request.deadline = deadline;
  request.options = std::move(options);
  if (Clock::now() >= deadline)
    return result_for(request, ServoStatus::Expired, "mock request expired");
  if (!state_.ready())
    return result_for(request, ServoStatus::Closed, "mock servo is closed");
  if (mode_ == ServoBusMode::ZeroCalibration)
    return result_for(request, ServoStatus::Cancelled, "motion disabled during zero calibration");
  if (request.options.cancelled && request.options.cancelled->load())
    return result_for(request, ServoStatus::Cancelled, "mock command cancelled");
  auto result = result_for(request, ServoStatus::Accepted);
  result.confirmation = ServoConfirmation::DeviceAck;
  target_ = tick;
  if (state_.feedback().torque_enabled) result.position_tick = tick;
  result.sampled_at = Clock::now();
  state_.update(result);
  return result;
}
}
