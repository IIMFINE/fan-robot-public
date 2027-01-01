#include "fan_robot_hal/zero_calibration.hpp"
#include <toml++/toml.h>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <thread>

namespace fan_robot_hal {
namespace {
constexpr int samples = 10, max_spread = 3;

int midpoint(int minimum, int maximum) { return (minimum + maximum + 1) / 2; }

void validate_endpoints(int minimum, int maximum, const std::string &axis_name) {
  if (minimum < 0 || maximum > 4095 || maximum - minimum <= 2 * max_spread)
    throw std::invalid_argument("calibration endpoints are invalid or too close: " + axis_name);
  // Two endpoint readings alone cannot distinguish a long arc from a short arc
  // crossing encoder zero. HAL currently maps only a continuous single-turn range.
  if (maximum - minimum >= 2048)
    throw std::invalid_argument("ambiguous calibration travel (half-turn or encoder wrap): " +
        axis_name + "; use a non-wrapping mechanical range below 2048 ticks");
}

int capture_endpoint(const HalConfig &config, ServoBus &servos, const AxisConfig &axis) {
  const auto started = Clock::now();
  auto previous = started;  // Ignore cached positions from before the operator confirmed.
  const auto sweep_ms = static_cast<int>(std::ceil(6000 / config.feedback_rate_hz));
  const auto deadline = started + std::chrono::milliseconds(
      std::max(1000, (samples + 2) * sweep_ms + 2 * static_cast<int>(config.feedback_stale.count())));
  int count = 0, low = 4095, high = 0, sum = 0;
  while (count < samples) {
    const auto feedback = servos.feedback(axis.motor_id);
    const auto now = Clock::now();
    if (!feedback.valid || feedback.last_error != ServoStatus::Accepted ||
        feedback.position_tick < 0 || feedback.position_tick > 4095)
      throw std::runtime_error("invalid calibration feedback: " + axis.name);
    if (feedback.sampled_at > now || now - feedback.sampled_at > config.feedback_stale)
      throw std::runtime_error("stale calibration feedback: " + axis.name);
    if (now >= deadline)
      throw std::runtime_error("timed out waiting for fresh calibration feedback: " + axis.name);
    if (feedback.sampled_at > previous) {
      previous = feedback.sampled_at;
      const int tick = feedback.position_tick;
      low = std::min(low, tick);
      high = std::max(high, tick);
      if (high - low > max_spread)
        throw std::runtime_error("joint moved during endpoint capture: " + axis.name +
            " (spread " + std::to_string(high - low) + " ticks; maximum 3)");
      sum += tick;
      ++count;
    }
    if (count < samples) std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return static_cast<int>(std::lround(static_cast<double>(sum) / samples));
}
}

void apply_zero_calibration(HalConfig &config, const Json &calibration) {
  integer(calibration.at("schema_version"), 1, 1, "zero calibration schema_version");
  const bool mock = calibration.at("mock").get<bool>();
  const auto method = calibration.value("method", "");
  const auto &axes = calibration.at("axes");
  const bool has_axis_reference = axes.is_array() && std::any_of(axes.begin(), axes.end(),
      [](const auto &entry) { return entry.is_object() && entry.contains("angle_reference"); });
  const bool axis_reference = method == "axis_reference" || (method.empty() && has_axis_reference);
  const bool range_midpoint = method == "range_midpoint" || (method.empty() && !has_axis_reference);
  if (!axis_reference && !range_midpoint && !method.empty())
    throw std::invalid_argument("unsupported zero calibration method");
  if (!axes.is_array() || axes.size() != config.axes.size())
    throw std::invalid_argument("zero calibration must contain all six axes");
  auto calibrated = config;
  calibrated.zero_calibrated = !mock;
  std::set<std::string> names;
  for (const auto &entry : axes) {
    const auto axis_name = name(entry.at("name"));
    auto axis = std::find_if(calibrated.axes.begin(), calibrated.axes.end(),
        [&](const auto &item) { return item.name == axis_name; });
    if (axis == calibrated.axes.end() || !names.insert(axis_name).second)
      throw std::invalid_argument("unknown/duplicate zero calibration axis: " + axis_name);
    if (integer(entry.at("motor_id"), 1, 253, "calibration motor_id") != axis->motor_id)
      throw std::invalid_argument("zero calibration motor_id mismatch: " + axis_name);
    const int stored_zero = integer(entry.at("zero_tick"), 0, 4095, "calibration zero_tick");
    if (axis_reference) {
      const auto reference = entry.value("angle_reference", "");
      if (reference != axis_angle_reference_name(axis->angle_reference))
        throw std::invalid_argument("calibration angle reference does not match HAL config: " + axis_name);
    }
    if (axis_reference || (range_midpoint && !method.empty()) ||
        entry.contains("min_tick") || entry.contains("max_tick")) {
      const int minimum = integer(entry.at("min_tick"), 0, 4095, "calibration min_tick");
      const int maximum = integer(entry.at("max_tick"), 0, 4095, "calibration max_tick");
      validate_endpoints(minimum, maximum, axis_name);
      const int expected = axis_reference
          ? calibration_reference_tick(*axis, minimum, maximum) : midpoint(minimum, maximum);
      if (stored_zero != expected)
        throw std::invalid_argument(axis_reference
            ? "zero_tick does not match the configured angle reference: " + axis_name
            : "zero_tick is not the endpoint midpoint: " + axis_name);
      // Old files retain their measured endpoints; only their angle reference changes.
      axis->zero_tick = calibration_reference_tick(*axis, minimum, maximum);
      derive_axis_tick_limits(*axis);
      // Measured mechanical stops may narrow, but never widen, the angle-derived
      // control limits. Keep the source TOML unchanged and validate angles later.
      axis->min_tick = std::max(axis->min_tick, minimum);
      axis->max_tick = std::min(axis->max_tick, maximum);
    } else {
      // A zero-only legacy file has no endpoints from which to derive a new reference.
      axis->angle_reference = AxisAngleReference::Zero;
      axis->zero_tick = stored_zero;
      derive_axis_tick_limits(*axis);
    }
    if (entry.value("mock", false) && !axis->mock)
      calibrated.zero_calibrated = false;
  }
  config = std::move(calibrated);
}

Json capture_zero_calibration(const HalConfig &config, ServoBus &servos, bool mock,
                              const PositionAtEndpoint &position_at_endpoint) {
  Json axes = Json::array();
  for (const auto &axis : config.axes) {
    const bool simulated = mock || axis.mock;
    int first = axis.min_tick, second = axis.max_tick;
    if (!simulated) {
      if (!position_at_endpoint)
        throw std::invalid_argument("real calibration requires manual endpoint positioning");
      try {
        position_at_endpoint(axis, false);
        first = capture_endpoint(config, servos, axis);
        position_at_endpoint(axis, true);
        second = capture_endpoint(config, servos, axis);
      } catch (const std::exception &error) {
        throw std::runtime_error("cannot capture " + axis.name + ": " + error.what());
      }
    }
    const int minimum = std::min(first, second), maximum = std::max(first, second);
    validate_endpoints(minimum, maximum, axis.name);
    const int reference_tick = calibration_reference_tick(axis, minimum, maximum);
    axes.push_back({{"name", axis.name}, {"motor_id", axis.motor_id}, {"mock", simulated},
        {"angle_reference", axis_angle_reference_name(axis.angle_reference)},
        {"min_tick", minimum}, {"max_tick", maximum}, {"zero_tick", reference_tick}});
  }
  return {{"schema_version", 1}, {"method", "axis_reference"}, {"mock", mock},
      {"axes", std::move(axes)}};
}

void save_zero_calibration(const std::filesystem::path &path, const Json &calibration) {
  if (path.empty()) throw std::invalid_argument("zero_calibration_path is empty");
  toml::array axes;
  for (const auto &axis : calibration.at("axes")) {
    toml::table entry{
        {"name", axis.at("name").get<std::string>()},
        {"motor_id", axis.at("motor_id").get<std::int64_t>()},
        {"mock", calibration.at("mock").get<bool>() || axis.value("mock", false)},
        {"zero_tick", axis.at("zero_tick").get<std::int64_t>()}};
    if (axis.contains("angle_reference"))
      entry.insert("angle_reference", axis.at("angle_reference").get<std::string>());
    for (const auto *field : {"min_tick", "max_tick"})
      if (axis.contains(field)) entry.insert(field, axis.at(field).get<std::int64_t>());
    axes.push_back(std::move(entry));
  }
  toml::table root{
      {"schema_version", calibration.at("schema_version").get<std::int64_t>()},
      {"mock", calibration.at("mock").get<bool>()},
      {"axes", std::move(axes)}};
  if (calibration.contains("method")) root.insert("method", calibration.at("method").get<std::string>());
  if (!path.parent_path().empty()) std::filesystem::create_directories(path.parent_path());
  const std::filesystem::path temporary = path.string() + ".tmp-" + new_stream_id();
  try {
    std::ofstream stream;
    stream.exceptions(std::ios::failbit | std::ios::badbit);
    stream.open(temporary);
    stream << root << '\n';
    stream.close();
    std::filesystem::rename(temporary, path);
  } catch (...) {
    std::error_code ignored;
    std::filesystem::remove(temporary, ignored);
    throw;
  }
}

}
