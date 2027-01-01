#pragma once
#include <map>
#include "fan_robot_hal/config.hpp"

namespace fan_robot_hal {
struct ServoTarget {
  std::uint8_t id;
  std::int16_t tick;
};
struct Targets {
  std::map<std::size_t, double> axes;
  std::map<std::size_t, float> fans;
};
class DeviceRegistry {
public:
  explicit DeviceRegistry(const HalConfig &config) : config_(config) {}
  Targets validate(const Json &command) const;
  ServoTarget servo_target(std::size_t index, double angle) const;
  double angle(std::size_t index, int tick) const;
  std::array<float, 3> fan_output(const std::array<float, 3> &strengths) const;
private:
  const HalConfig &config_;
};
}
