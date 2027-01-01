#include "fan_robot_hal/device_registry.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace fan_robot_hal {

Targets DeviceRegistry::validate(const Json &command) const {
  validate_envelope(command);
  const bool enabled = command.at("enabled").get<bool>();
  Targets result;
  const auto parse = [&](const char *names_field, const char *values_field,
                         const auto &devices, auto &targets, auto validate_value) {
    const auto &names = command.at(names_field), &values = command.at(values_field);
    if (!names.is_array() || !values.is_array() || names.size() != values.size() ||
        names.size() > devices.size())
      throw std::invalid_argument("invalid paired target arrays");
    for (std::size_t i = 0; i < names.size(); ++i) {
      const auto key = name(names.at(i));
      const auto device = std::find_if(devices.begin(), devices.end(),
          [&](const auto &item) { return item.name == key; });
      if (device == devices.end()) throw std::invalid_argument("unknown device: " + key);
      const auto index = static_cast<std::size_t>(device - devices.begin());
      if (targets.count(index)) throw std::invalid_argument("duplicate target: " + key);
      targets.emplace(index, validate_value(values.at(i), index));
    }
  };
  parse("axis_names", "axis_angles_rad", config_.axes, result.axes,
      [&](const Json &value, std::size_t i) {
        const auto &axis = config_.axes[i];
        const double result = number(value, axis.min_angle_rad, axis.max_angle_rad, axis.name);
        servo_target(i, result);
        return result;
      });
  parse("fan_names", "fan_strengths", config_.fans, result.fans,
      [](const Json &value, std::size_t) { return number(value, 0, 1, "fan strength"); });
  if (enabled && result.axes.empty() && result.fans.empty())
    throw std::invalid_argument("enabled command must contain a target");
  if (!enabled && (!result.axes.empty() || !result.fans.empty()))
    throw std::invalid_argument("disabled command cannot contain motion or fan targets");
  return result;
}

ServoTarget DeviceRegistry::servo_target(std::size_t index, double angle) const {
  const auto &axis = config_.axes.at(index);
  if (!std::isfinite(angle) || angle < axis.min_angle_rad || angle > axis.max_angle_rad)
    throw std::invalid_argument("angle outside configured limits");
  const double tick = axis_tick_for_angle(axis, angle);
  if (!std::isfinite(tick) || tick < axis.min_tick || tick > axis.max_tick)
    throw std::invalid_argument("servo tick outside configured limits");
  return {axis.motor_id, static_cast<std::int16_t>(std::lround(tick))};
}

double DeviceRegistry::angle(std::size_t index, int tick) const {
  const auto &axis = config_.axes.at(index);
  return axis_angle_for_tick(axis, tick);
}

std::array<float, 3> DeviceRegistry::fan_output(const std::array<float, 3> &strengths) const {
  std::array<float, 3> result{};
  for (std::size_t i = 0; i < 3; ++i) {
    const double input = number(strengths[i], 0, 1, "fan strength");
    const auto &fan = config_.fans[i];
    const auto &table = fan.calibration;
    double output = 0;
    if (input > 0) {
      const auto upper = std::lower_bound(table.begin() + 1, table.end(), input,
          [](const auto &point, double value) { return point[0] < value; });
      const auto &lower = *(upper - 1);
      output = lower[1] + (input - lower[0]) *
          ((*upper)[1] - lower[1]) / ((*upper)[0] - lower[0]);
    }
    result[fan.channel] = static_cast<float>(output);
  }
  return result;
}
}
