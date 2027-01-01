#include "fan_robot_hal/config.hpp"
#include "fan_robot_hal/zero_calibration.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <set>
#include <stdexcept>

namespace fan_robot_hal {

double axis_reference_angle(const AxisConfig &axis) {
  return axis.angle_reference == AxisAngleReference::MinAngle ? axis.min_angle_rad : 0.0;
}

double axis_tick_for_angle(const AxisConfig &axis, double angle) {
  return axis.zero_tick + axis.direction *
      (angle - axis_reference_angle(axis)) * axis.ticks_per_rad;
}

double axis_angle_for_tick(const AxisConfig &axis, int tick) {
  return axis_reference_angle(axis) +
      (tick - axis.zero_tick) / (axis.direction * axis.ticks_per_rad);
}

int calibration_reference_tick(const AxisConfig &axis, int min_tick, int max_tick) {
  if (axis.angle_reference == AxisAngleReference::MinAngle) return min_tick;
  return (min_tick + max_tick + 1) / 2;
}

const char *axis_angle_reference_name(AxisAngleReference reference) {
  return reference == AxisAngleReference::MinAngle ? "min_angle" : "zero";
}

void derive_axis_tick_limits(AxisConfig &axis) {
  const double first = axis_tick_for_angle(axis, axis.min_angle_rad);
  const double second = axis_tick_for_angle(axis, axis.max_angle_rad);
  if (!std::isfinite(first) || !std::isfinite(second))
    throw std::invalid_argument("angle limits do not map to finite ticks: " + axis.name);
  const double lower = std::floor(std::min(first, second));
  const double upper = std::ceil(std::max(first, second));
  axis.min_tick = static_cast<int>(std::clamp(lower, 0.0, 4095.0));
  axis.max_tick = static_cast<int>(std::clamp(upper, 0.0, 4095.0));
  if (axis.min_tick >= axis.max_tick)
    throw std::invalid_argument("angle limits map to an invalid tick range: " + axis.name);
}

namespace {

std::filesystem::path calibration_path(const std::filesystem::path &value,
                                        const std::filesystem::path &config_path) {
  if (value.empty()) return {};
  auto result = value;
  const auto text = value.string();
  if (text == "~" || text.rfind("~/", 0) == 0) {
    const char *user_home = std::getenv("HOME");
    if (!user_home || !*user_home)
      throw std::invalid_argument("zero_calibration_path uses '~' but HOME is not set");
    result = text == "~" ? std::filesystem::path(user_home)
                          : std::filesystem::path(user_home) / text.substr(2);
  } else if (text.front() == '~') {
    throw std::invalid_argument("zero_calibration_path only supports '~' for the current user");
  }
  if (result.is_relative()) result = config_path.parent_path() / result;
  result = result.lexically_normal();
  if (result == config_path || (std::filesystem::exists(result) &&
                               std::filesystem::equivalent(result, config_path)))
    throw std::invalid_argument("zero_calibration_path must differ from the HAL config file");
  return result;
}

HalConfig parse_config(const Json &root) {
  HalConfig result;
  const auto backend = root.value("backend", "real");
  if (backend == "real") result.backend = HardwareBackend::Real;
  else if (backend == "mock") result.backend = HardwareBackend::Mock;
  else throw std::invalid_argument("backend must be 'real' or 'mock'");
  const auto &zenoh = root.at("zenoh");
  result.input_key = name(zenoh.at("input_key"));
  result.state_key = name(zenoh.at("state_key"));
  validate_key(result.input_key);
  validate_key(result.state_key);
  if (result.input_key == result.state_key) throw std::invalid_argument("command/state keys must differ");
  result.zenoh_config_path = zenoh.value("config_path", "");
  const auto &control = root.at("control");
  result.rate_hz = rate_hz(control);
  result.watchdog = watchdog(control);
  result.state_rate_hz = number(control.at("state_rate_hz"), 1, result.rate_hz, "state_rate_hz");
  result.feedback_rate_hz = number(control.at("feedback_rate_hz"), 1, result.rate_hz, "feedback_rate_hz");
  result.feedback_stale = std::chrono::milliseconds(
      integer(control.at("feedback_stale_ms"), 1, 10000, "feedback_stale_ms"));
  result.feedback_fault_on_error = control.value("feedback_fault_on_error", true);
  if (result.feedback_stale.count() <= 6000 / result.feedback_rate_hz)
    throw std::invalid_argument("feedback_stale_ms must exceed a six-axis feedback sweep");
  const auto &servos = root.at("sts3215");
  result.servo_device = name(servos.at("device"));
  result.servo_baud = integer(servos.at("baud"), 1, 1000000, "servo baud");
  if (std::set<int>{38400, 57600, 115200, 500000, 1000000}.count(result.servo_baud) == 0)
    throw std::invalid_argument("unsupported servo baud");
  result.speed = integer(servos.at("speed"), 1, 3400, "speed");
  result.acceleration = integer(servos.at("acceleration"), 1, 254, "acceleration");
  result.io_timeout_ms = integer(servos.at("io_timeout_ms"), 1, 20, "io_timeout_ms");
  result.zero_calibration_path = root.value("zero_calibration_path", "");
  const auto &esp32 = root.at("esp32");
  result.fan_device = name(esp32.at("device"));
  result.fan_baud = integer(esp32.at("baud"), 1, 1000000, "fan baud");
  if (result.fan_baud != 115200 && result.fan_baud != 921600)
    throw std::invalid_argument("unsupported ESP32 baud");
  if (result.fan_device == result.servo_device)
    throw std::invalid_argument("servo and ESP32 must use separate serial devices");

  const auto &axes = root.at("axes");
  const auto &fans = root.at("fans");
  if (!axes.is_array() || axes.size() != 6 || !fans.is_array() || fans.size() != 3)
    throw std::invalid_argument("HAL requires six axes and three fans");
  std::set<std::string> names;
  std::set<int> ids, channels;
  std::set<std::string> axis_names;
  for (std::size_t i = 0; i < 6; ++i) {
    const auto &item = axes.at(i);
    auto &axis = result.axes[i];
    axis.name = name(item.at("name"));
    axis.motor_id = integer(item.at("motor_id"), 1, 253, "motor_id");
    if (item.contains("mock") && !item.at("mock").is_boolean())
      throw std::invalid_argument("axis mock must be true or false: " + axis.name);
    axis.mock = item.value("mock", false);
    if (item.contains("speed")) axis.speed = integer(item.at("speed"), 1, 3400, "axis speed");
    if (item.contains("acceleration"))
      axis.acceleration = integer(item.at("acceleration"), 1, 254, "axis acceleration");
    axis.direction = integer(item.at("direction"), -1, 1, "direction");
    axis.ticks_per_rad = number(item.at("ticks_per_rad"), 1, 100000, "ticks_per_rad");
    axis.min_angle_rad = number(item.at("min_angle_rad"), -M_PI, 0, "min_angle_rad");
    axis.max_angle_rad = number(item.at("max_angle_rad"), 0, M_PI, "max_angle_rad");
    const auto reference = item.value("angle_reference", "zero");
    if (reference == "zero") axis.angle_reference = AxisAngleReference::Zero;
    else if (reference == "min_angle") axis.angle_reference = AxisAngleReference::MinAngle;
    else throw std::invalid_argument("angle_reference must be 'zero' or 'min_angle': " + axis.name);
    if (axis.direction == 0 ||
        (axis.angle_reference == AxisAngleReference::MinAngle && axis.direction != 1) ||
        axis.min_angle_rad >= axis.max_angle_rad ||
        !names.insert(axis.name).second || !ids.insert(axis.motor_id).second)
      throw std::invalid_argument("invalid/duplicate axis mapping or min_angle reference direction");
    derive_axis_tick_limits(axis);
    axis_names.insert(axis.name);
  }
  for (std::size_t i = 0; i < 3; ++i) {
    const auto &item = fans.at(i);
    auto &fan = result.fans[i];
    fan.name = name(item.at("name"));
    fan.y_axis_name = name(item.at("y_axis_name"));
    fan.x_axis_name = name(item.at("x_axis_name"));
    if (!axis_names.count(fan.y_axis_name) || !axis_names.count(fan.x_axis_name) ||
        fan.y_axis_name == fan.x_axis_name)
      throw std::invalid_argument("fan axis references must name two distinct axes");
    fan.channel = integer(item.at("channel"), 0, 2, "channel");
    if (!names.insert(fan.name).second || !channels.insert(fan.channel).second)
      throw std::invalid_argument("duplicate fan name/channel");
    const auto &table = item.at("calibration");
    if (!table.is_array() || table.size() < 2)
      throw std::invalid_argument("fan calibration needs at least two points");
    for (const auto &point : table) {
      if (!point.is_array() || point.size() != 2) throw std::invalid_argument("invalid LUT point");
      const double input = number(point.at(0), 0, 1, "LUT input");
      const double output = number(point.at(1), 0, 1, "LUT output");
      if (!fan.calibration.empty() && (input <= fan.calibration.back()[0] ||
                                       output < fan.calibration.back()[1]))
        throw std::invalid_argument("fan LUT must be monotonic");
      fan.calibration.push_back({input, output});
    }
    if (fan.calibration.front() != std::array<double, 2>{0, 0} ||
        fan.calibration.back()[0] != 1)
      throw std::invalid_argument("fan LUT must cover [0, 1] and map zero to zero");
  }
  return result;
}
}

void validate_axis_limits(const HalConfig &config) {
  for (const auto &axis : config.axes) {
    for (double angle : {0.0, axis.min_angle_rad, axis.max_angle_rad}) {
      const double tick = axis_tick_for_angle(axis, angle);
      if (tick < axis.min_tick || tick > axis.max_tick)
        throw std::invalid_argument("angle limits exceed tick limits: " + axis.name +
            " (zero_tick=" + std::to_string(axis.zero_tick) + ", angle=" +
            std::to_string(angle) + " maps to " + std::to_string(tick) +
            "; effective ticks [" + std::to_string(axis.min_tick) + ", " +
            std::to_string(axis.max_tick) + "]); check zero, direction, angle and measured limits");
    }
  }
}

HalConfig parse_hal_config(const Json &root) {
  auto result = parse_config(root);
  validate_axis_limits(result);
  return result;
}

HalConfig load_hal_config(std::filesystem::path path, bool apply_calibration) {
  path = resolve_config_path("fan_robot_hal", std::move(path));
  auto result = parse_config(load_config("fan_robot_hal", path));
  result.zero_calibration_path = calibration_path(result.zero_calibration_path, path);
  if (apply_calibration) {
    if (!result.zero_calibration_path.empty() &&
        std::filesystem::exists(result.zero_calibration_path))
      apply_zero_calibration(result, load_config("fan_robot_hal", result.zero_calibration_path));
    validate_axis_limits(result);
  }
  return result;
}
}
