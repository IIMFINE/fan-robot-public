#include "fan_robot_hal/devices.hpp"
#include <algorithm>
#include <set>

namespace fan_robot_hal {
namespace {
class ScservoBus final : public ServoBus {
public:
  ScservoBus(const HalConfig &config, ServoBusMode mode)
      : config_(config), runtime_(std::make_shared<FeetechSdkThread>(config_, mode)),
        registry_(config_, runtime_, mode) {}
  ~ScservoBus() override { close(); }
  void open() override {
    try {
      if (!registry_.endpoints().empty()) runtime_->open(registry_.endpoints());
      registry_.open_mock_servos();
    } catch (...) {
      close();
      throw;
    }
  }
  Servo &servo(std::uint8_t id) override { return registry_.at(id); }
  void write_positions(const std::vector<ServoTarget> &targets) override {
    submit_position_targets(targets, true);
  }
  void submit_positions(const std::vector<ServoTarget> &targets) override {
    submit_position_targets(targets, false);
  }
  bool set_torque_all(bool enabled) override {
    const auto deadline = Clock::now() +
        std::chrono::milliseconds(std::max(20, config_.io_timeout_ms * 4 + 10));
    bool ok = true;
    for (const auto &axis : config_.axes) {
      auto &servo = registry_.at(axis.motor_id);
      auto future = servo.set_torque_with_ack(
          enabled ? TorqueState::Enabled : TorqueState::Disabled, deadline);
      const auto result = wait_for_command(future, deadline, axis.motor_id);
      ok = result.accepted() && ok;
    }
    return ok;
  }
  void cancel_pending() noexcept override { runtime_->cancel_pending(); }
private:
  void submit_position_targets(const std::vector<ServoTarget> &targets, bool require_ack) {
    if (targets.empty()) return;
    if (targets.size() > config_.axes.size()) throw std::invalid_argument("too many servo targets");
    std::set<std::uint8_t> ids;
    for (const auto &target : targets) {
      if (!ids.insert(target.id).second) throw std::invalid_argument("duplicate servo ID in position batch");
      (void)registry_.at(target.id);
    }
    const auto deadline = Clock::now() + std::chrono::milliseconds(std::max(20, config_.io_timeout_ms * 4 + 10));
    const BatchId batch = next_batch_++;
    std::vector<CommandFuture> futures;
    if (require_ack) futures.reserve(targets.size());
    for (const auto &target : targets) {
      CommandOptions options;
      options.batch = batch;
      options.require_ack = require_ack;
      auto &servo = registry_.at(target.id);
      if (require_ack)
        futures.push_back(servo.set_position_with_ack(target.tick, deadline, options));
      else if (!servo.set_position(target.tick, deadline, options))
        throw std::runtime_error("servo ID " + std::to_string(target.id) + " request rejected before enqueue");
    }
    for (std::size_t i = 0; i < futures.size(); ++i) {
      const auto result = wait_for_command(futures[i], deadline, targets[i].id);
      if (!result.accepted()) throw std::runtime_error(result.message());
    }
    ++submitted_batches_;
  }
  int read_position(std::uint8_t id) override { return registry_.at(id).read_position(); }
  FeedbackSnapshot feedback(std::uint8_t id) override { return registry_.at(id).feedback(); }
  void close() noexcept override {
    registry_.close_mock_servos();
    runtime_->close();
  }
  const HalConfig config_;
  const std::shared_ptr<FeetechSdkThread> runtime_;
  ServoRegistry registry_;
  BatchId next_batch_{};
  std::int64_t submitted_batches_{};
};
}
std::unique_ptr<ServoBus> make_scservo_bus(const HalConfig &config, ServoBusMode mode) {
  return std::make_unique<ScservoBus>(config, mode);
}
}
