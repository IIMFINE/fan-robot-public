#include "fan_robot_hal/controller.hpp"
#include <algorithm>

namespace fan_robot_hal {
HalController::HalController(HalConfig config, Hardware &hardware)
    : config_(std::move(config)), registry_(config_), hardware_(hardware), input_(config_.watchdog) {}
HalController::~HalController() { shutdown(); }

bool HalController::start(Time now) {
  std::lock_guard lock(mutex_);
  try {
    hardware_.fans().open();
    disarm_locked(); // Zero output precedes any serial probing.
    hardware_.servos().open(); // SDK startup confirms torque off; no position writes.
    for (std::size_t i = 0; i < 6; ++i) feedback_locked(i, now);
    state_ = "READY";
    return true;
  } catch (const std::exception &error) {
    fault_ = error.what();
    hardware_.servos().close();
    hardware_.fans().close();
    state_ = "FAULT";
    return false;
  }
}
void HalController::stop_locked() {
  if (active_ || stage_ == Stage::Preloading || stage_ == Stage::Enabling || stage_ == Stage::Armed)
    stop_pending_ = true;
  active_ = false;
  pending_ = {};
  fan_targets_.fill(0);
  fan_received_.fill(std::nullopt);
  if (state_ != "FAULT") state_ = "READY";
}
void HalController::disarm_locked() {
  fan_write_ok_ = false;
  hardware_.fans().disarm();
  ++fan_writes_;
  fan_write_ok_ = true;
}
void HalController::start_torque_locked(bool enabled) {
  operations_.clear();
  stage_ = enabled ? Stage::Enabling : Stage::Disabling;
  const auto deadline = Clock::now() + std::chrono::milliseconds(
      6 * (config_.io_timeout_ms * 4 + 10));
  try {
    (void)hardware_.servos().servo(config_.axes.front().motor_id);
  } catch (const std::logic_error &) {
    if (!hardware_.servos().set_torque_all(enabled))
      throw std::runtime_error(enabled ? "one or more servos did not confirm torque enable"
                                       : "one or more servos did not confirm torque disable");
    stage_ = enabled ? Stage::Armed : Stage::Disarmed;
    return;
  }
  for (const auto &axis : config_.axes) {
    try {
      operations_.push_back(hardware_.servos().servo(axis.motor_id).set_torque_with_ack(
          enabled ? TorqueState::Enabled : TorqueState::Disabled, deadline));
    } catch (const std::exception &error) {
      ServoRequest request; request.id = axis.motor_id;
      operations_.push_back(completed_command(result_for(request, ServoStatus::Closed, error.what())));
    }
  }
}
bool HalController::poll_operations_locked() {
  if (!std::all_of(operations_.begin(), operations_.end(), [](auto &future) {
        return future.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
      })) return false;
  std::string error;
  const auto completed_stage = stage_;
  for (auto &future : operations_) {
    const auto result = future.get();
    if (!result.accepted() || (completed_stage != Stage::Preloading &&
        (!result.torque_enabled || *result.torque_enabled != (completed_stage == Stage::Enabling))))
      error += result.message() + "; ";
  }
  operations_.clear();
  if (!error.empty()) {
    if (completed_stage == Stage::Disabling) {
      stage_ = Stage::Disarmed;
      fault_ = error; state_ = "FAULT";
    } else fault_locked(error);
    return false;
  }
  if (completed_stage == Stage::Preloading) start_torque_locked(true);
  else if (completed_stage == Stage::Enabling) stage_ = Stage::Armed;
  else if (completed_stage == Stage::Disabling) stage_ = Stage::Disarmed;
  return true;
}
void HalController::fault_locked(const std::string &reason) {
  fault_ = reason;
  stop_locked(); state_ = "FAULT";
  try { disarm_locked(); } catch (...) { fan_write_ok_ = false; }
  hardware_.servos().cancel_pending();
  try { (void)hardware_.servos().set_torque_all(false); } catch (...) {}
  hardware_.servos().close();
  hardware_.fans().close();
  stop_pending_ = false;
}
bool HalController::submit(const Json &command, Time now) {
  std::lock_guard lock(mutex_);
  if (closed_ || state_ == "FAULT" || state_ == "STARTING") return false;
  try {
    if (!input_.can_accept(command, now)) return false;
    const auto targets = registry_.validate(command);
    const bool enabled = command.at("enabled").get<bool>();
    if (!enabled) {
      input_.accept(command, now); stop_locked(); return true;
    }
    // A new session/expired lease cannot resume a target from the old session.
    if (input_.stream() != command.at("stream_id").get<std::string>() || !input_.fresh(now)) stop_locked();
    if (!active_ && targets.axes.empty())
      throw std::invalid_argument("arming requires a fresh servo target");
    if (stage_ == Stage::Disabling || stop_pending_) return false;
    input_.accept(command, now);
    for (const auto &[i, value] : targets.axes) pending_.axes[i] = value;
    for (const auto &[i, value] : targets.fans) { fan_targets_[i] = value; fan_received_[i] = now; }
    active_ = true;
    return true;
  } catch (...) { stop_locked(); throw; }
}
void HalController::invalidate() { std::lock_guard lock(mutex_); if (!closed_) stop_locked(); }
void HalController::feedback_locked(std::size_t i, Time now) {
  auto sample = hardware_.servos().feedback(config_.axes[i].motor_id);
  if (sample.sampled_at > now) sample.sampled_at = now;
  if (sample.torque_sampled_at > now) sample.torque_sampled_at = now;
  feedback_[i] = sample;
}
void HalController::tick(Time now) {
  std::lock_guard lock(mutex_);
  if (closed_ || state_ == "STARTING") return;
  try {
    bool fan_stopped = false;
    if (active_ && !input_.fresh(now)) stop_locked();
    for (std::size_t i = 0; i < 3; ++i)
      if (active_ && fan_targets_[i] > 0 &&
          (!fan_received_[i] || now - *fan_received_[i] >= config_.watchdog)) stop_locked();
    if (stop_pending_) {
      disarm_locked();
      fan_stopped = true;
      hardware_.servos().cancel_pending();
      start_torque_locked(false);
      stop_pending_ = false;
    }
    if (stage_ == Stage::Disabling || stage_ == Stage::Preloading || stage_ == Stage::Enabling)
      poll_operations_locked();
    if (active_ && stage_ == Stage::Disarmed) {
      operations_.clear();
      const auto deadline = Clock::now() + std::chrono::milliseconds(
          6 * (config_.io_timeout_ms * 4 + 10));
      try {
        for (const auto &[i, angle] : pending_.axes) {
          const auto target = registry_.servo_target(i, angle);
          operations_.push_back(hardware_.servos().servo(target.id).set_position_with_ack(
              target.tick, deadline));
        }
        pending_.axes.clear();
        ++servo_writes_;
        stage_ = Stage::Preloading;
      } catch (const std::logic_error &) {
        std::vector<ServoTarget> preload;
        for (const auto &[i, angle] : pending_.axes)
          preload.push_back(registry_.servo_target(i, angle));
        hardware_.servos().submit_positions(preload);
        pending_.axes.clear();
        ++servo_writes_;
        start_torque_locked(true);
      }
    }
    for (std::size_t i = 0; i < 6; ++i) {
      feedback_locked(i, now);
      const auto &sample = feedback_[i];
      if (active_ && config_.feedback_fault_on_error &&
          (!sample.valid || !sample.torque_valid || now - sample.sampled_at >= config_.feedback_stale ||
           now - sample.torque_sampled_at >= config_.feedback_stale))
        throw std::runtime_error("invalid/stale servo feedback: " + config_.axes[i].name);
    }
    if (active_ && stage_ == Stage::Armed) {
      for (const auto &sample : feedback_)
        if (!sample.torque_enabled || !sample.torque_valid)
          throw std::runtime_error("servo torque lost while armed");
      std::vector<ServoTarget> targets;
      for (const auto &[i, angle] : pending_.axes) targets.push_back(registry_.servo_target(i, angle));
      if (!targets.empty()) { hardware_.servos().submit_positions(targets); pending_.axes.clear(); ++servo_writes_; }
      fan_write_ok_ = false;
      hardware_.fans().write(registry_.fan_output(fan_targets_));
      ++fan_writes_; fan_write_ok_ = true;
      applied_sequence_ = input_.sequence(); state_ = "ACTIVE";
    } else {
      if (!fan_stopped) disarm_locked(); // Heartbeat continues throughout torque transactions.
      if (!active_ && stage_ == Stage::Disarmed) applied_sequence_ = input_.sequence();
    }
  } catch (const std::exception &error) { fault_locked(error.what()); }
}
void HalController::shutdown() {
  std::lock_guard lock(mutex_);
  if (closed_) return;
  stop_locked();
  try { disarm_locked(); } catch (...) { fan_write_ok_ = false; }
  hardware_.servos().cancel_pending();
  try {
    if (!hardware_.servos().set_torque_all(false)) state_ = "FAULT";
  } catch (...) { state_ = "FAULT"; }
  // The SDK worker performs bounded per-axis unload/readback before closing UART.
  hardware_.servos().close(); hardware_.fans().close();
  closed_ = true;
  if (state_ != "FAULT") state_ = "STOPPED";
  for (auto &sample : feedback_) { sample.valid = false; sample.torque_valid = false; }
}
Json HalController::state(Time now) {
  std::lock_guard lock(mutex_);
  Json result = {
    {"stream_id", stream_id_}, {"sequence", state_sequence_++}, {"source_time_ns", timestamp_ns(now)},
    {"state", state_}, {"fault", fault_}, {"mock", hardware_.is_mock()},
    {"command_stream_id", input_.stream()}, {"accepted_sequence", input_.sequence()}, {"applied_sequence", applied_sequence_},
    {"axis_names", Json::array()}, {"axis_angles_rad", Json::array()}, {"axis_feedback_valid", Json::array()},
    {"axis_feedback_age_ms", Json::array()}, {"axis_torque_enabled", Json::array()}, {"axis_torque_valid", Json::array()},
    {"axis_torque_age_ms", Json::array()}, {"axis_mock", Json::array()}, {"fan_names", Json::array()},
    {"fan_strengths", active_ && stage_ == Stage::Armed ? fan_targets_ : std::array<float, 3>{}},
    {"fan_write_ok", fan_write_ok_}, {"servo_write_batches", servo_writes_}, {"fan_write_batches", fan_writes_}
  };
  for (std::size_t i = 0; i < 6; ++i) {
    const auto &sample = feedback_[i];
    const auto age = sample.valid ? std::max(0.0, std::chrono::duration<double, std::milli>(now - sample.sampled_at).count()) : -1;
    const auto torque_age = sample.torque_valid ? std::max(0.0, std::chrono::duration<double, std::milli>(now - sample.torque_sampled_at).count()) : -1;
    result["axis_names"].push_back(config_.axes[i].name);
    result["axis_angles_rad"].push_back(registry_.angle(i, sample.position_tick));
    result["axis_feedback_valid"].push_back(age >= 0 && age < config_.feedback_stale.count());
    result["axis_feedback_age_ms"].push_back(age);
    result["axis_torque_enabled"].push_back(sample.torque_enabled);
    result["axis_torque_valid"].push_back(torque_age >= 0 && torque_age < config_.feedback_stale.count());
    result["axis_torque_age_ms"].push_back(torque_age);
    result["axis_mock"].push_back(hardware_.is_mock() || config_.axes[i].mock);
  }
  for (const auto &fan : config_.fans) result["fan_names"].push_back(fan.name);
  return result;
}
}
