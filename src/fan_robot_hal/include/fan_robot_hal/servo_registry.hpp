#pragma once
#include <map>
#include "fan_robot_hal/servo.hpp"

namespace fan_robot_hal {
struct ServoEndpoint {
  ServoConfig config;
  std::shared_ptr<ServoState> state;
};

class ServoRegistry {
public:
  ServoRegistry(const HalConfig &, const std::shared_ptr<ServoCommandPort> &,
                ServoBusMode = ServoBusMode::Control);
  Servo &at(ServoId) const;
  void open_mock_servos();
  void close_mock_servos() noexcept;
  // Only physical servos participate in SDK startup and feedback polling.
  const std::vector<ServoEndpoint> &endpoints() const noexcept { return endpoints_; }
private:
  std::map<ServoId, std::unique_ptr<Servo>> servos_;
  std::vector<ServoEndpoint> endpoints_;
  std::vector<MockServo *> mock_servos_;
};
}
