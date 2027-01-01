#include "fan_robot_hal/devices.hpp"
#include <map>

namespace fan_robot_hal {
namespace {
class MockServoBus final : public ServoBus {
public:
  MockServoBus(const HalConfig &config, ServoBusMode mode) {
    for (const auto &axis : config.axes) {
      servos_.emplace(axis.motor_id, std::make_unique<MockServo>(servo_config(axis, config), mode));
    }
  }
  void open() override {
    open_ = true;
    for (auto &[id, servo] : servos_) { (void)id; servo->open(); }
  }
  Servo &servo(std::uint8_t id) override {
    if (!open_) throw std::runtime_error("mock servo bus closed");
    return *servos_.at(id);
  }
  void write_positions(const std::vector<ServoTarget> &targets) override {
    if (!open_) throw std::runtime_error("mock servo bus closed");
    for (const auto &target : targets) servo(target.id).write_position(target.tick);
  }
  bool set_torque_all(bool enabled) override {
    if (!open_) return false;
    bool ok = true;
    const auto deadline = Clock::now() + std::chrono::milliseconds(80);
    for (auto &[id, servo] : servos_) {
      (void)id;
      const bool result = servo->set_torque(enabled ? TorqueState::Enabled : TorqueState::Disabled,
                                             deadline);
      ok = result && ok;
    }
    return ok;
  }
  FeedbackSnapshot feedback(std::uint8_t id) override { return servo(id).feedback(); }
  void close() noexcept override {
    open_ = false;
    for (auto &[id, servo] : servos_) { (void)id; servo->close(); }
  }
private:
  bool open_{};
  std::map<std::uint8_t, std::unique_ptr<MockServo>> servos_;
};
class MockFanOutput final : public FanOutput {
public:
  void open() override { open_ = true; }
  void write(const std::array<float, 3> &) override { if (!open_) throw std::runtime_error("mock fan output closed"); }
  void close() noexcept override { open_ = false; }
private: bool open_{};
};
}
std::unique_ptr<ServoBus> make_mock_servo_bus(const HalConfig &config, ServoBusMode mode) {
  return std::make_unique<MockServoBus>(config, mode);
}
std::unique_ptr<FanOutput> make_mock_fan_output() { return std::make_unique<MockFanOutput>(); }
}
