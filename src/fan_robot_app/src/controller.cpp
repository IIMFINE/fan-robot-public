#include "fan_robot_app/controller.hpp"

#include "fan_robot_app/kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fan_robot_app {
namespace {

Json empty_arrays() {
  return {{"axis_names", Json::array()}, {"axis_angles_rad", Json::array()},
          {"fan_names", Json::array()}, {"fan_strengths", Json::array()}};
}

bool all_torque_enabled(const Json &state, std::chrono::milliseconds maximum_age) {
  const auto valid = state.value("axis_torque_valid", Json::array());
  const auto enabled = state.value("axis_torque_enabled", Json::array());
  const auto ages = state.value("axis_torque_age_ms", Json::array());
  if (!valid.is_array() || !enabled.is_array() || !ages.is_array() || valid.size() != 6 ||
      enabled.size() != 6 || ages.size() != 6)
    return false;
  for (std::size_t i = 0; i < 6; ++i)
    if (!valid.at(i).get<bool>() || !enabled.at(i).get<bool>() ||
        !ages.at(i).is_number() || ages.at(i).get<double>() < 0.0 ||
        ages.at(i).get<double>() >= static_cast<double>(maximum_age.count())) return false;
  return true;
}

bool all_torque_disabled(const Json &state, std::chrono::milliseconds maximum_age) {
  const auto valid = state.value("axis_torque_valid", Json::array());
  const auto enabled = state.value("axis_torque_enabled", Json::array());
  const auto ages = state.value("axis_torque_age_ms", Json::array());
  if (!valid.is_array() || !enabled.is_array() || !ages.is_array() || valid.size() != 6 ||
      enabled.size() != 6 || ages.size() != 6)
    return false;
  for (std::size_t i = 0; i < 6; ++i)
    if (!valid.at(i).get<bool>() || enabled.at(i).get<bool>() ||
        !ages.at(i).is_number() || ages.at(i).get<double>() < 0.0 ||
        ages.at(i).get<double>() >= static_cast<double>(maximum_age.count())) return false;
  return true;
}

} // namespace

AppController::AppController(AppConfig config, std::string stream_id)
    : config_(std::move(config)), input_(config_.watchdog),
      hal_input_(config_.hal_state_timeout),
      perception_input_(config_.perception_state_timeout),
      observation_input_(config_.observation_timeout), stream_id_(std::move(stream_id)) {}

std::string AppController::phase_name(Phase phase) {
  switch (phase) {
  case Phase::Startup: return "startup";
  case Phase::Activating: return "activating";
  case Phase::Ready: return "ready";
  case Phase::Tracking: return "tracking";
  case Phase::Closing: return "closing";
  case Phase::Closed: return "closed";
  case Phase::Fault: return "fault";
  }
  return "fault";
}

Json AppController::empty_hal_command() { return empty_arrays(); }

bool AppController::cache_envelope(StreamGuard &guard, const Json &message, Time now,
                                   bool require_enabled) {
  if (!guard.can_accept(message, now, require_enabled)) return false;
  guard.accept(message, now);
  return true;
}

bool AppController::submit(const Json &command, Time now) {
  std::lock_guard lock(mutex_);
  try {
    if (!input_.can_accept(command, now)) return false;
    const auto &throttle = command.at("throttle");
    const auto &direction = command.at("direction");
    if (!throttle.is_array() || throttle.size() != 3 ||
        !direction.is_array() || direction.size() != 3)
      throw std::invalid_argument("FanCommand requires three fans");
    Directions directions{};
    for (std::size_t i = 0; i < 3; ++i) {
      number(throttle.at(i), 0, 1, "throttle");
      if (!direction.at(i).is_array() || direction.at(i).size() != 3)
        throw std::invalid_argument("direction must have shape [3][3]");
      for (std::size_t j = 0; j < 3; ++j)
        directions[i][j] = number(direction.at(i).at(j),
                                   -std::numeric_limits<double>::max(),
                                   std::numeric_limits<double>::max(), "direction");
      const double norm = std::sqrt(directions[i][0] * directions[i][0] +
                                    directions[i][1] * directions[i][1] +
                                    directions[i][2] * directions[i][2]);
      if (command.at("enabled").get<bool>() && std::abs(norm - 1.0) > 1e-3)
        throw std::invalid_argument("enabled direction must be a unit vector");
    }
    Json output = empty_arrays();
    if (command.at("enabled").get<bool>()) {
      const auto angles = inverse_kinematics(directions, config_);
      for (std::size_t i = 0; i < 3; ++i) {
        output["axis_names"].push_back(config_.fans[i].y.name);
        output["axis_names"].push_back(config_.fans[i].x.name);
        output["axis_angles_rad"].push_back(angles[i][0]);
        output["axis_angles_rad"].push_back(angles[i][1]);
        output["fan_names"].push_back(config_.fans[i].name);
        output["fan_strengths"].push_back(throttle.at(i));
      }
    }
    output["enabled"] = command.at("enabled").get<bool>();
    input_.accept(command, now);
    latest_candidate_ = std::move(output);
    candidate_received_ = now;
    reason_ = "RL candidate cached";
    return true;
  } catch (...) {
    candidate_received_.reset();
    latest_candidate_.clear();
    reason_ = "invalid RL candidate";
    throw;
  }
}

bool AppController::submit_hal_state(const Json &state, Time now) {
  std::lock_guard lock(mutex_);
  try {
    if (!cache_envelope(hal_input_, state, now, false)) return false;
    latest_hal_ = state;
    hal_received_ = now;
    return true;
  } catch (...) {
    return false;
  }
}

bool AppController::submit_perception_state(const Json &state, Time now) {
  std::lock_guard lock(mutex_);
  try {
    if (!cache_envelope(perception_input_, state, now, false)) return false;
    latest_perception_ = state;
    perception_received_ = now;
    return true;
  } catch (...) {
    return false;
  }
}

bool AppController::submit_observation(const Json &observation, Time now) {
  std::lock_guard lock(mutex_);
  try {
    if (!observation.contains("stream_id")) {
      if (!observation.at("valid").is_boolean() || !observation.at("sequence").is_number_integer() ||
          observation.at("sequence").get<std::int64_t>() < 0)
        return false;
      if (observation_received_ && latest_observation_.value("sequence", 0ULL) >=
          observation.at("sequence").get<std::uint64_t>()) return false;
    } else if (!cache_envelope(observation_input_, observation, now)) {
      return false;
    }
    latest_observation_ = observation;
    observation_received_ = now;
    if (!observation.value("valid", false)) observation_samples_ = 0;
    return true;
  } catch (...) {
    return false;
  }
}

void AppController::clear_runtime_inputs() {
  latest_candidate_.clear();
  latest_observation_.clear();
  latest_perception_.clear();
  candidate_received_.reset();
  observation_received_.reset();
  perception_received_.reset();
  observation_samples_ = 0;
  last_counted_observation_sequence_.reset();
  input_.reset();
  observation_input_.reset();
  perception_input_.reset();
  rl_enabled_ = false;
}

void AppController::begin_activation(Time now) {
  transition_id_ = new_stream_id();
  requested_state_ = "active";
  phase_ = Phase::Activating;
  phase_started_ = now;
  reason_ = "preparing hardware and perception";
  center_samples_ = 0;
  clear_runtime_inputs();
}

void AppController::begin_closing(std::string reason, Time now) {
  transition_id_ = new_stream_id();
  requested_state_ = "closed";
  phase_ = Phase::Closing;
  phase_started_ = now;
  reason_ = std::move(reason);
  clear_runtime_inputs();
}

bool AppController::request_state(std::string_view requested, Time now,
                                  std::string *transition_id) {
  std::lock_guard lock(mutex_);
  if (requested != "active" && requested != "closed")
    throw std::invalid_argument("requested state must be active or closed");
  if (requested == "active") {
    if (phase_ == Phase::Closing) return false;
    if ((phase_ == Phase::Activating || phase_ == Phase::Ready || phase_ == Phase::Tracking) &&
        phase_ != Phase::Fault) {
      if (transition_id) *transition_id = transition_id_;
      return true;
    }
    if (config_.active_fan_strengths == std::array<double, 3>{0, 0, 0})
      throw std::invalid_argument("active_fan_strengths must be calibrated before activation");
    begin_activation(now);
  } else {
    if (phase_ == Phase::Closing) {
      if (transition_id) *transition_id = transition_id_;
      return true;
    }
    if (state_ == "closed" && phase_ == Phase::Closed) {
      if (transition_id) *transition_id = transition_id_;
      return true;
    }
    begin_closing("close requested", now);
  }
  if (transition_id) *transition_id = transition_id_;
  return true;
}

bool AppController::hardware_ready(Time now) const {
  if (!hal_received_ || now - *hal_received_ >= config_.hal_state_timeout || latest_hal_.empty())
    return false;
  if (latest_hal_.value("state", "") == "FAULT") return false;
  const auto valid = latest_hal_.value("axis_feedback_valid", Json::array());
  const auto ages = latest_hal_.value("axis_feedback_age_ms", Json::array());
  if (!valid.is_array() || !ages.is_array() || valid.size() != 6 || ages.size() != 6)
    return false;
  for (std::size_t i = 0; i < 6; ++i)
    if (!valid.at(i).get<bool>() || !ages.at(i).is_number() || ages.at(i).get<double>() < 0.0 ||
        ages.at(i).get<double>() >= static_cast<double>(config_.hal_state_timeout.count())) return false;
  return true;
}

bool AppController::perception_ready(Time now) const {
  if (!perception_received_ || now - *perception_received_ >= config_.perception_state_timeout ||
      latest_perception_.empty()) return false;
  return latest_perception_.value("detection_enabled", false) &&
         latest_perception_.value("camera_ready", false) &&
         latest_perception_.value("fault", "").empty();
}

bool AppController::finite_age(const Json &message, std::string_view age_field,
                               std::chrono::milliseconds maximum, Time received, Time now) {
  if (now < received || now - received >= maximum) return false;
  if (!message.contains(age_field)) return true;
  const auto age = message.at(age_field);
  return age.is_number() && std::isfinite(age.get<double>()) && age.get<double>() >= 0.0 &&
         age.get<double>() <= static_cast<double>(maximum.count());
}

bool AppController::observation_ready(Time now) {
  if (!observation_received_ || latest_observation_.empty() ||
      !latest_observation_.value("valid", false) ||
      !finite_age(latest_observation_, "measurement_age_ms", config_.observation_max_age,
                  *observation_received_, now)) {
    observation_samples_ = 0;
    return false;
  }
  if (latest_observation_.value("observed", false)) {
    const auto sequence = latest_observation_.value("sequence", 0ULL);
    if (!last_counted_observation_sequence_ ||
        *last_counted_observation_sequence_ != sequence) {
      ++observation_samples_;
      last_counted_observation_sequence_ = sequence;
    }
  }
  return observation_samples_ >= config_.observation_confirm_samples;
}

bool AppController::candidate_ready(Time now) const {
  return candidate_received_ && input_.fresh(now) && !latest_candidate_.empty() &&
         latest_candidate_.value("enabled", false);
}

Json AppController::center_command(bool low_fan) const {
  Json result = empty_arrays();
  for (std::size_t i = 0; i < config_.fans.size(); ++i) {
    const auto &fan = config_.fans[i];
    result["axis_names"].push_back(fan.y.name);
    result["axis_names"].push_back(fan.x.name);
    result["axis_angles_rad"].push_back(0.0);
    result["axis_angles_rad"].push_back(0.0);
    result["fan_names"].push_back(fan.name);
    result["fan_strengths"].push_back(low_fan ? config_.active_fan_strengths[i] : 0.0);
  }
  result["enabled"] = true;
  return result;
}

Json AppController::disabled_command() const {
  auto result = empty_arrays();
  result["enabled"] = false;
  return result;
}

Json AppController::tick(Time now) {
  std::lock_guard lock(mutex_);
  if (sequence_ == INT64_MAX) throw std::overflow_error("command sequence exhausted");

  if (phase_ == Phase::Activating) {
    if (phase_started_ && now - *phase_started_ >= config_.activation_timeout) {
      phase_ = Phase::Fault;
      reason_ = "activation timed out";
    } else if (hardware_ready(now) && all_torque_enabled(latest_hal_, config_.hal_state_timeout)) {
      const auto angles = latest_hal_.value("axis_angles_rad", Json::array());
      const auto valid = latest_hal_.value("axis_feedback_valid", Json::array());
      bool centered = angles.is_array() && valid.is_array() && angles.size() == 6 && valid.size() == 6;
      if (centered) for (std::size_t i = 0; i < 6; ++i)
        centered = centered && valid.at(i).get<bool>() &&
                   std::abs(angles.at(i).get<double>()) <= config_.center_tolerance_rad;
      center_samples_ = centered ? center_samples_ + 1 : 0;
      if (center_samples_ >= config_.center_confirm_samples && perception_ready(now)) {
        phase_ = Phase::Ready;
        state_ = "active";
        reason_ = "waiting for ball observation and RL";
      }
    }
  } else if (phase_ == Phase::Ready) {
    if (!hardware_ready(now) || !all_torque_enabled(latest_hal_, config_.hal_state_timeout) || !perception_ready(now)) {
      begin_closing("hardware or perception became unavailable", now);
    } else if (observation_ready(now) && candidate_ready(now)) {
      phase_ = Phase::Tracking;
      rl_enabled_ = true;
      reason_ = "RL tracking enabled";
    }
  } else if (phase_ == Phase::Tracking) {
    if (!hardware_ready(now) || !all_torque_enabled(latest_hal_, config_.hal_state_timeout) ||
        !perception_ready(now) || !observation_ready(now) || !candidate_ready(now)) {
      begin_closing("tracking input expired", now);
    }
  } else if (phase_ == Phase::Closing) {
    if (latest_hal_.empty() || (hal_received_ && all_torque_disabled(latest_hal_, config_.hal_state_timeout))) {
      state_ = "closed";
      phase_ = Phase::Closed;
      reason_ = "closed";
      phase_started_.reset();
    } else if (phase_started_ && now - *phase_started_ >= config_.activation_timeout) {
      phase_ = Phase::Fault;
      state_ = "closed";
      reason_ = "close confirmation timed out";
    }
  }

  Json result;
  if (phase_ == Phase::Activating) result = center_command(false);
  else if (phase_ == Phase::Ready) result = center_command(true);
  else if (phase_ == Phase::Tracking) {
    result = latest_candidate_.empty() ? center_command(true) : latest_candidate_;
    result["enabled"] = true;
  } else result = disabled_command();
  result.update({{"stream_id", stream_id_}, {"sequence", sequence_++},
                 {"source_time_ns", timestamp_ns(now)}});
  return result;
}

Json AppController::perception_control(Time now) const {
  std::lock_guard lock(mutex_);
  const bool enabled = phase_ == Phase::Activating || phase_ == Phase::Ready || phase_ == Phase::Tracking;
  return {{"stream_id", stream_id_}, {"sequence", sequence_}, {"source_time_ns", timestamp_ns(now)},
          {"transition_id", transition_id_}, {"enabled", enabled}};
}

Json AppController::robot_state(Time now) const {
  std::lock_guard lock(mutex_);
  return {{"stream_id", stream_id_}, {"sequence", sequence_}, {"source_time_ns", timestamp_ns(now)},
          {"requested_state", requested_state_}, {"state", state_},
          {"phase", phase_name(phase_)}, {"transition_id", transition_id_},
          {"reason", reason_}, {"rl_enabled", rl_enabled_}};
}

Json AppController::snapshot(Time now) const {
  std::lock_guard lock(mutex_);
  auto result = Json{{"stream_id", stream_id_}, {"sequence", sequence_},
                     {"source_time_ns", timestamp_ns(now)},
                     {"requested_state", requested_state_}, {"state", state_},
                     {"phase", phase_name(phase_)}, {"transition_id", transition_id_},
                     {"reason", reason_}, {"rl_enabled", rl_enabled_}};
  result["hal_online"] = hardware_ready(now);
  result["perception_online"] = perception_ready(now);
  result["hal"] = latest_hal_;
  result["perception"] = latest_perception_;
  result["observation"] = latest_observation_;
  result["candidate_fresh"] = candidate_ready(now);
  result["center_confirmed"] = center_samples_ >= config_.center_confirm_samples;
  result["observation_confirmed"] = observation_samples_ >= config_.observation_confirm_samples;
  return result;
}

void AppController::invalidate() {
  std::lock_guard lock(mutex_);
  if (phase_ == Phase::Tracking || phase_ == Phase::Ready || phase_ == Phase::Activating)
    begin_closing("transport invalidated", Clock::now());
  else {
    rl_enabled_ = false;
    latest_candidate_.clear();
    candidate_received_.reset();
  }
}

} // namespace fan_robot_app
