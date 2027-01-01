#pragma once
#include "fan_robot_hal/devices.hpp"

namespace fan_robot_hal {

// Owns the devices for one backend. Construction never opens any serial ports.
class Hardware {
public:
  virtual ~Hardware() = default;
  virtual ServoBus &servos() noexcept = 0;
  virtual FanOutput &fans() noexcept = 0;
  virtual bool is_mock() const noexcept = 0;
};

std::unique_ptr<Hardware> make_hardware(
    const HalConfig &config, ServoBusMode mode = ServoBusMode::Control);

}
