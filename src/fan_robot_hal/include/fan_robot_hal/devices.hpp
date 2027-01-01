#pragma once
#include <stdexcept>
#include "fan_robot_hal/device_registry.hpp"
#include "fan_robot_hal/feetech_sdk_thread.hpp"

namespace fan_robot_hal {
class ServoBus {
public:
  virtual ~ServoBus() = default;
  virtual void open() = 0;
  virtual Servo &servo(std::uint8_t) {
    throw std::logic_error("this servo bus does not expose logical servo objects");
  }
  virtual void write_positions(const std::vector<ServoTarget> &targets) = 0;
  // Controller-facing path: returns after enqueue; the SDK worker may merge
  // requests. The legacy write_positions operation retains per-servo ACK
  // semantics for calibration and diagnostics.
  virtual void submit_positions(const std::vector<ServoTarget> &targets) { write_positions(targets); }
  // Reads the position cached by the serial worker; this method never touches
  // the serial port from the caller's thread.
  virtual int read_position(std::uint8_t id) { return servo(id).read_position(); }
  // Returns the worker-sampled snapshot, including its source timestamp. The
  // default keeps simple/fake buses source-compatible by sampling their
  // existing bounded read_position() implementation.
  virtual FeedbackSnapshot feedback(std::uint8_t id) {
    const auto tick = read_position(id);
    return {tick, tick >= 0 && tick <= 4095, Clock::now(), ServoStatus::Accepted};
  }
  // Set all logical axes to one torque state. Implementations may perform
  // bounded per-axis transactions; the default keeps simple test buses source
  // compatible.
  virtual bool set_torque_all(bool enabled) { (void)enabled; return true; }
  virtual void cancel_pending() noexcept {}
  virtual void close() noexcept = 0;
};
class FanOutput {
public:
  virtual ~FanOutput() = default;
  virtual void open() = 0;
  virtual void write(const std::array<float, 3> &throttle) = 0;
  virtual void disarm() { write({0, 0, 0}); }
  virtual void close() noexcept = 0;
};
std::unique_ptr<ServoBus> make_mock_servo_bus(
    const HalConfig &config, ServoBusMode mode = ServoBusMode::Control);
std::unique_ptr<FanOutput> make_mock_fan_output();
std::unique_ptr<ServoBus> make_scservo_bus(
    const HalConfig &config, ServoBusMode mode = ServoBusMode::Control);
std::unique_ptr<FanOutput> make_esp32_fan_output(const HalConfig &config);
}
