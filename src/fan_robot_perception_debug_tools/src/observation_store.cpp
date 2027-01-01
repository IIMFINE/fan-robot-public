#include "fan_robot_perception_debug_tools/observation_store.hpp"

#include <cmath>
#include <stdexcept>
#include <utility>

#include "fan_robot_perception_debug_tools/zenoh_messages.hpp"

namespace fan_robot_perception_debug_tools {
namespace {

using Json = nlohmann::json;

void require_finite_number(const Json &value, const std::string &name) {
  if (!value.is_number() || !std::isfinite(value.get<double>())) {
    throw std::invalid_argument(name + " must be a finite number");
  }
}

void require_vector(const Json &message, const char *field,
                    std::size_t expected_size) {
  const auto &value = message.at(field);
  if (!value.is_array() || value.size() != expected_size) {
    throw std::invalid_argument(std::string(field) + " must contain " +
                                std::to_string(expected_size) + " values");
  }
  for (const auto &component : value) {
    require_finite_number(component, field);
  }
}

void validate_observation(const Json &message) {
  if (!message.is_object()) {
    throw std::invalid_argument("observation must be a JSON object");
  }
  if (message.at("schema_version").get<int>() != 2) {
    throw std::invalid_argument("unsupported observation schema_version");
  }
  static_cast<void>(message.at("sequence").get<std::uint64_t>());
  static_cast<void>(message.at("source_time_ns").get<std::int64_t>());
  static_cast<void>(message.at("frame_id").get<std::string>());
  static_cast<void>(message.at("object_id").get<std::string>());
  static_cast<void>(message.at("observed").get<bool>());
  const bool valid = message.at("valid").get<bool>();
  const bool orientation_valid = message.at("orientation_valid").get<bool>();
  require_finite_number(message.at("measurement_age_ms"), "measurement_age_ms");
  require_finite_number(message.at("reprojection_error_px"),
                        "reprojection_error_px");

  if (valid) {
    require_vector(message, "position", 3);
    require_vector(message, "velocity", 3);
    require_vector(message, "covariance", 36);
  }
  if (orientation_valid) {
    if (!valid) {
      throw std::invalid_argument(
          "orientation_valid requires a valid observation");
    }
    require_vector(message, "orientation", 4);
  }
}

} // namespace

ObservationStore::ObservationStore(std::size_t history_limit)
    : history_limit_(history_limit) {
  if (history_limit_ == 0) {
    throw std::invalid_argument("history_limit must be greater than zero");
  }
}

bool ObservationStore::ingest(std::string_view payload,
                              Clock::time_point received_at) {
  try {
    return ingest_decoded(Json::parse(payload), received_at);
  } catch (const std::exception &error) {
    record_rejection(error.what());
    return false;
  }
}

bool ObservationStore::ingest_messagepack(std::string_view payload,
                                          Clock::time_point received_at) {
  try {
    return ingest_decoded(deserialize_observation_message(payload),
                          received_at);
  } catch (const std::exception &error) {
    record_rejection(error.what());
    return false;
  }
}

bool ObservationStore::ingest_decoded(Json message,
                                      Clock::time_point received_at) {
  validate_observation(message);

  std::lock_guard<std::mutex> lock(mutex_);
  latest_ = std::move(message);
  ++accepted_samples_;
  if (last_received_at_ && received_at > *last_received_at_) {
    const double interval_seconds =
        std::chrono::duration<double>(received_at - *last_received_at_).count();
    const double instantaneous_rate = 1.0 / interval_seconds;
    receive_rate_hz_ = receive_rate_hz_ == 0.0 ? instantaneous_rate
                                               : receive_rate_hz_ * 0.85 +
                                                     instantaneous_rate * 0.15;
  }
  last_received_at_ = received_at;
  last_error_.clear();
  if (latest_->at("valid").get<bool>()) {
    const auto &position = latest_->at("position");
    history_.push_back({latest_->at("sequence").get<std::uint64_t>(),
                        {position[0].get<double>(), position[1].get<double>(),
                         position[2].get<double>()},
                        latest_->at("observed").get<bool>()});
    while (history_.size() > history_limit_) {
      history_.pop_front();
    }
  }
  return true;
}

void ObservationStore::record_rejection(const std::string &error) {
  std::lock_guard<std::mutex> lock(mutex_);
  ++rejected_samples_;
  last_error_ = error;
}

ObservationSnapshot ObservationStore::snapshot(Clock::time_point now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  ObservationSnapshot result;
  result.latest = latest_;
  result.history.assign(history_.begin(), history_.end());
  result.accepted_samples = accepted_samples_;
  result.rejected_samples = rejected_samples_;
  result.receive_rate_hz = receive_rate_hz_;
  result.last_error = last_error_;
  if (last_received_at_) {
    result.transport_age_ms =
        std::chrono::duration<double, std::milli>(now - *last_received_at_)
            .count();
  }
  return result;
}

nlohmann::json snapshot_json(const ObservationSnapshot &snapshot,
                             double stale_after_ms, const std::string &key) {
  Json history = Json::array();
  for (const auto &point : snapshot.history) {
    history.push_back({{"sequence", point.sequence},
                       {"position", point.position},
                       {"observed", point.observed}});
  }

  Json result = {{"key", key},
                 {"accepted_samples", snapshot.accepted_samples},
                 {"rejected_samples", snapshot.rejected_samples},
                 {"receive_rate_hz", snapshot.receive_rate_hz},
                 {"last_error", snapshot.last_error},
                 {"history", std::move(history)}};
  result["has_observation"] = snapshot.latest.has_value();
  result["latest"] = snapshot.latest.value_or(Json(nullptr));
  if (snapshot.transport_age_ms) {
    result["transport_age_ms"] = *snapshot.transport_age_ms;
    result["stale"] = *snapshot.transport_age_ms > stale_after_ms;
  } else {
    result["transport_age_ms"] = nullptr;
    result["stale"] = true;
  }
  return result;
}

} // namespace fan_robot_perception_debug_tools
