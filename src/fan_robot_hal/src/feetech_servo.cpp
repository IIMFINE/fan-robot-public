#include "fan_robot_hal/servo.hpp"

namespace fan_robot_hal {
ServoConfig servo_config(const AxisConfig &axis, const HalConfig &config) {
  return {axis.name, axis.motor_id, axis.zero_tick, axis.direction,
          axis.min_tick, axis.max_tick, axis.ticks_per_rad, axis.min_angle_rad,
          axis.max_angle_rad, axis.speed.value_or(config.speed),
          axis.acceleration.value_or(config.acceleration)};
}
FeedbackSnapshot ServoState::feedback() const noexcept {
  std::lock_guard lock(mutex_);
  return feedback_;
}
bool ServoState::ready() const noexcept {
  std::lock_guard lock(mutex_);
  return ready_;
}
void ServoState::set_ready(bool ready) noexcept {
  std::lock_guard lock(mutex_);
  ready_ = ready;
}
void ServoState::update(const ServoResult &result) noexcept {
  std::lock_guard lock(mutex_);
  if (result.accepted() && result.position_tick) {
    feedback_.position_tick = *result.position_tick;
    feedback_.sampled_at = result.sampled_at;
    feedback_.valid = true;
    feedback_.last_error = ServoStatus::Accepted;
  } else if (!result.accepted()) {
    feedback_.valid = false;
    feedback_.torque_valid = false;
    feedback_.last_error = result.status;
  }
  if (result.torque_enabled) {
    feedback_.torque_enabled = *result.torque_enabled;
    feedback_.torque_valid = result.accepted();
    feedback_.torque_sampled_at = result.sampled_at;
  }
}
void ServoState::invalidate(ServoStatus error) noexcept {
  std::lock_guard lock(mutex_);
  ready_ = false;
  feedback_.valid = false;
  feedback_.torque_valid = false;
  feedback_.last_error = error;
}
void ServoState::set_torque_state(bool enabled, Time sampled_at, bool valid) noexcept {
  std::lock_guard lock(mutex_);
  feedback_.torque_enabled = enabled;
  feedback_.torque_valid = valid;
  feedback_.torque_sampled_at = sampled_at;
}
void Servo::write_position(Tick tick) {
  const auto deadline = Clock::now() + std::chrono::milliseconds(80);
  auto future = set_position_with_ack(tick, deadline);
  const auto result = wait_for_command(future, deadline, id());
  if (!result.accepted()) throw std::runtime_error(result.message());
}
int Servo::read_position() const {
  const auto snapshot = feedback();
  if (!snapshot.valid)
    throw std::runtime_error("servo feedback is not available: " + config().name);
  return snapshot.position_tick;
}
FeetechServo::FeetechServo(ServoConfig config, std::shared_ptr<ServoCommandPort> port,
                         std::shared_ptr<ServoState> state)
    : config_(std::move(config)), port_(std::move(port)), state_(std::move(state)) {}
bool FeetechServo::submit(ServoRequest request) {
  request.id = id();
  request.feedback_sink = state_;
  if (!state_->ready()) return false;
  return port_->open_loop_submit(std::move(request));
}
ServoRequest FeetechServo::position_request(Tick tick, Deadline deadline, CommandOptions options) const {
  // Angle/tick limits are validated by DeviceRegistry before a HAL command
  // reaches this low-level object. Calibration and hardware diagnostics may
  // intentionally use a raw device tick, so the object only carries config.
  ServoRequest request;
  request.operation = ServoOperation::SetPosition;
  request.tick = tick;
  request.speed = config_.speed;
  request.acceleration = config_.acceleration;
  request.deadline = deadline;
  request.options = std::move(options);
  return request;
}
bool FeetechServo::set_position(Tick tick, Deadline deadline, CommandOptions options) {
  return submit(position_request(tick, deadline, std::move(options)));
}
CommandFuture FeetechServo::set_position_with_ack(Tick tick, Deadline deadline, CommandOptions options) {
  options.require_ack = true;
  auto request = position_request(tick, deadline, std::move(options));
  request.id = id();
  request.feedback_sink = state_;
  if (!state_->ready())
    return completed_command(result_for(request, ServoStatus::Closed, "servo is not ready"));
  return port_->submit(std::move(request));
}
bool FeetechServo::set_torque(TorqueState torque, Deadline deadline) {
  ServoRequest request;
  request.operation = ServoOperation::SetTorque;
  request.torque = torque;
  request.deadline = deadline;
  return submit(std::move(request));
}
CommandFuture FeetechServo::set_torque_with_ack(TorqueState torque, Deadline deadline) {
  ServoRequest request;
  request.operation = ServoOperation::SetTorque;
  request.torque = torque;
  request.deadline = deadline;
  request.id = id();
  request.feedback_sink = state_;
  if (!state_->ready())
    return completed_command(result_for(request, ServoStatus::Closed, "servo is not ready"));
  return port_->submit(std::move(request));
}
}
