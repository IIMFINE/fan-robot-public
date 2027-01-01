#include "fan_robot_hal/hardware.hpp"
#include <algorithm>
#include <stdexcept>

namespace fan_robot_hal {
namespace {

class RealHardware final : public Hardware {
public:
  RealHardware(const HalConfig &config, ServoBusMode mode)
      : servos_(make_scservo_bus(config, mode)), fans_(make_esp32_fan_output(config)) {}
  ServoBus &servos() noexcept override { return *servos_; }
  FanOutput &fans() noexcept override { return *fans_; }
  bool is_mock() const noexcept override { return false; }
private:
  std::unique_ptr<ServoBus> servos_;
  std::unique_ptr<FanOutput> fans_;
};

class MockHardware final : public Hardware {
public:
  MockHardware(const HalConfig &config, ServoBusMode mode)
      : servos_(make_mock_servo_bus(config, mode)), fans_(make_mock_fan_output()) {}
  ServoBus &servos() noexcept override { return *servos_; }
  FanOutput &fans() noexcept override { return *fans_; }
  bool is_mock() const noexcept override { return true; }
private:
  std::unique_ptr<ServoBus> servos_;
  std::unique_ptr<FanOutput> fans_;
};

}

std::unique_ptr<Hardware> make_hardware(const HalConfig &config, ServoBusMode mode) {
  switch (config.backend) {
    case HardwareBackend::Real:
      if (mode == ServoBusMode::Control && !config.zero_calibrated &&
          std::any_of(config.axes.begin(), config.axes.end(), [](const auto &axis) { return !axis.mock; }))
        throw std::runtime_error("hardware zero calibration is missing or mocked; run "
            "fan_robot_hal_calibrate_zero with the same --config before hardware startup");
      return std::make_unique<RealHardware>(config, mode);
    case HardwareBackend::Mock:
      return std::make_unique<MockHardware>(config, mode);
  }
  throw std::invalid_argument("unknown hardware backend");
}

}
