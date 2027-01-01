#include "fan_robot_hal/devices.hpp"
#include "fan_robot_hal/serial.hpp"
#include <cmath>
extern "C" {
#include "fan_protocol.h"
}

namespace fan_robot_hal {
namespace {
class Esp32FanOutput final : public FanOutput {
public:
  explicit Esp32FanOutput(HalConfig config) : config_(std::move(config)) {}
  ~Esp32FanOutput() override { close(); }
  void open() override { port_.open(config_.fan_device, config_.fan_baud); }
  void write(const std::array<float, 3> &throttle) override {
    fan_cmd_t command{};
    for (std::size_t i = 0; i < 3; ++i) {
      if (!std::isfinite(throttle[i]) || throttle[i] < 0 || throttle[i] > 1)
        throw std::invalid_argument("invalid ESP32 throttle");
      command.throttle[i] = throttle[i];
    }
    std::array<std::uint8_t, FAN_PROTO_THROTTLE_FRAME_LEN> frame{};
    if (fan_proto_encode_throttle(&command, frame.data(), frame.size()) != frame.size())
      throw std::runtime_error("ESP32 frame encoding failed");
    port_.write_all(frame.data(), frame.size(), Clock::now() +
                    std::chrono::milliseconds(config_.io_timeout_ms));
  }
  void close() noexcept override { port_.close(); }
private:
  HalConfig config_;
  SerialPort port_;
};
}
std::unique_ptr<FanOutput> make_esp32_fan_output(const HalConfig &config) {
  return std::make_unique<Esp32FanOutput>(config);
}
}
