#include "fan_robot_hal/servo_registry.hpp"

namespace fan_robot_hal {
ServoRegistry::ServoRegistry(const HalConfig &config,
                             const std::shared_ptr<ServoCommandPort> &port, ServoBusMode mode) {
  std::set<std::string> names;
  for (const auto &axis : config.axes) {
    auto device = servo_config(axis, config);
    if (device.id < 1 || device.id > 253 || servos_.count(device.id) ||
        !names.insert(device.name).second)
      throw std::invalid_argument("invalid/duplicate servo ID or name");
    if (config.backend == HardwareBackend::Mock || axis.mock) {
      auto servo = std::make_unique<MockServo>(device, mode);
      mock_servos_.push_back(servo.get());
      servos_.emplace(device.id, std::move(servo));
      continue;
    }
    auto state = std::make_shared<ServoState>();
    servos_.emplace(device.id, std::make_unique<FeetechServo>(device, port, state));
    endpoints_.push_back({std::move(device), std::move(state)});
  }
}
void ServoRegistry::open_mock_servos() {
  for (auto *servo : mock_servos_) servo->open();
}
void ServoRegistry::close_mock_servos() noexcept {
  for (auto *servo : mock_servos_) servo->close();
}
Servo &ServoRegistry::at(ServoId id) const {
  const auto found = servos_.find(id);
  if (found == servos_.end()) throw std::invalid_argument("unknown servo ID " + std::to_string(id));
  return *found->second;
}
}
