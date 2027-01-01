#include "fan_robot_hal/devices.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <future>
#include <iostream>
#include <mutex>
#include <numeric>
#include <poll.h>
#include <pty.h>
#include <thread>
#include <unistd.h>

using namespace fan_robot_hal;
#define CHECK(x) do { if (!(x)) throw std::runtime_error("check failed: " #x); } while (false)
template<class F> void rejects(F function, const std::string &message) {
  try { function(); }
  catch (const std::exception &error) {
    CHECK(std::string(error.what()).find(message) != std::string::npos);
    return;
  }
  throw std::runtime_error("expected rejection: " + message);
}
template<class F> void eventually(F predicate) {
  const auto deadline = Clock::now() + std::chrono::seconds(1);
  while (!predicate()) {
    CHECK(Clock::now() < deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

void check_open_loop_submission() {
  struct CommandPort final : ServoCommandPort {
    bool accept{true};
    int open_loop_calls{}, acknowledged_calls{};
    ServoRequest last;
    bool open_loop_submit(ServoRequest request) override {
      ++open_loop_calls;
      last = std::move(request);
      return accept;
    }
    CommandFuture submit(ServoRequest request) override {
      ++acknowledged_calls;
      last = std::move(request);
      return completed_command(result_for(last, ServoStatus::Accepted));
    }
  };
  auto port = std::make_shared<CommandPort>();
  auto state = std::make_shared<ServoState>();
  ServoConfig config;
  config.id = 3;
  config.speed = 432;
  config.acceleration = 21;
  FeetechServo servo(config, port, state);
  const auto deadline = Clock::now() + std::chrono::seconds(1);
  CHECK(!servo.set_position(2100, deadline));
  CHECK(!servo.set_torque(TorqueState::Enabled, deadline));
  CHECK(port->open_loop_calls == 0);

  state->set_ready(true);
  CommandOptions options;
  options.sequence = 17;
  options.batch = 9;
  CHECK(servo.set_position(2100, deadline, options));
  CHECK(port->open_loop_calls == 1 && port->acknowledged_calls == 0);
  CHECK(port->last.id == 3 && port->last.feedback_sink == state);
  CHECK(port->last.operation == ServoOperation::SetPosition && port->last.tick == 2100);
  CHECK(port->last.speed == 432 && port->last.acceleration == 21);
  CHECK(port->last.options.sequence == 17 && port->last.options.batch == 9);
  CHECK(port->last.deadline == deadline && !port->last.completion);
  CHECK(servo.set_torque(TorqueState::Enabled, deadline));
  CHECK(port->last.operation == ServoOperation::SetTorque && port->last.torque == TorqueState::Enabled);
  CHECK(!port->last.completion && port->acknowledged_calls == 0);
  port->accept = false;
  CHECK(!servo.set_position(2200, deadline));
  CHECK(!servo.set_torque(TorqueState::Disabled, deadline));

  servo.write_position(2300);
  CHECK(port->acknowledged_calls == 1 && port->last.options.require_ack);
}

// Real SDK traffic, synthetic motors only. An outstanding ACK prevents any
// other write or feedback transaction from using the shared serial port.
class ServoEmulator {
public:
  ServoEmulator() {
    CHECK(::openpty(&master_, &slave_, path_, nullptr, nullptr) == 0);
    for (std::size_t id = 1; id <= 6; ++id) positions_[id] = 2048 + id;
    worker_ = std::thread([this] {
      try { serve(); }
      catch (...) { failure_ = std::current_exception(); }
    });
  }
  ~ServoEmulator() {
    stop();
    ::close(master_);
    ::close(slave_);
  }
  const char *path() const { return path_; }
  std::atomic<int> rejected_id{0}, silent_id{0};
  std::atomic<int> feedback_error_id{0}, wrong_mode_id{0}, rejected_torque_id{0};
  std::atomic<int> sync_writes{0};

  void set_position(std::size_t id, int position) { positions_.at(id) = position; }

  std::vector<Bytes> packets() {
    std::lock_guard lock(mutex_);
    return packets_;
  }
  std::vector<Bytes> position_writes() {
    std::lock_guard lock(mutex_);
    return writes_;
  }
  std::vector<Bytes> torque_writes() {
    std::lock_guard lock(mutex_);
    return torque_writes_;
  }
  void finish() {
    stop();
    if (failure_) std::rethrow_exception(failure_);
  }

private:
  void stop() {
    stopping_.store(true);
    if (worker_.joinable()) worker_.join();
  }
  void serve() {
    Bytes pending;
    while (!stopping_.load()) {
      pollfd descriptor{master_, POLLIN, 0};
      const int ready = ::poll(&descriptor, 1, 10);
      if (ready < 0 && errno == EINTR) continue;
      CHECK(ready >= 0);
      if (!ready) continue;
      std::array<std::uint8_t, 256> buffer{};
      const auto count = ::read(master_, buffer.data(), buffer.size());
      CHECK(count > 0);
      pending.insert(pending.end(), buffer.begin(), buffer.begin() + count);
      while (pending.size() >= 4) {
        CHECK(pending[0] == 255 && pending[1] == 255);
        const auto size = static_cast<std::size_t>(pending[3]) + 4;
        CHECK(size >= 6);
        if (pending.size() < size) break;
        Bytes packet(pending.begin(), pending.begin() + size);
        pending.erase(pending.begin(), pending.begin() + size);
        CHECK(pending.empty());
        respond(packet);
      }
    }
  }
  void respond(const Bytes &packet) {
    CHECK((std::accumulate(packet.begin() + 2, packet.end(), 0) & 255) == 255);
    {
      std::lock_guard lock(mutex_);
      packets_.push_back(packet);
    }
    const auto id = packet[2];
    if (id == 0xfe) {
      CHECK(packet[4] == 0x83 && packet[5] == 41 && packet[6] == 7);
      CHECK(packet.size() >= 16);
      const auto count = (packet.size() - 8) / 8;
      CHECK(count >= 2 && packet.size() == 8 + count * 8);
      {
        std::lock_guard lock(mutex_);
        for (std::size_t i = 0; i < count; ++i) {
          const auto offset = 7 + i * 8;
          Bytes write{255, 255, packet[offset], 14, 3, 41,
                      packet[offset + 1], packet[offset + 2], packet[offset + 3],
                      packet[offset + 4], packet[offset + 5], packet[offset + 6],
                      packet[offset + 7], 0};
          writes_.push_back(std::move(write));
        }
      }
      ++sync_writes;
      return;  // SyncWritePosEx has no response packet.
    }
    CHECK(id >= 1 && id <= 6);  // Broadcast/SyncWrite cannot satisfy this test.
    Bytes data;
    std::uint8_t error = 0;
    switch (packet[4]) {
      case 1:  // Ping.
        CHECK(packet.size() == 6);
        break;
      case 2: {
        CHECK(packet.size() == 8);
        const auto address = packet[5], count = packet[6];
        if (address == 33 && count == 1)
          data = {static_cast<std::uint8_t>(wrong_mode_id.load() == id ? 1 : 0)};
        else if (address == 40 && count == 1) data = {torque_[id]};
        else {
          CHECK(address == 56 && count == 15);
          data.assign(15, 0);
          const int measured_position = positions_[id].load();
          data[0] = measured_position & 255;
          data[1] = measured_position >> 8;
          if (feedback_error_id.load() == id) error = 32;
        }
        break;
      }
      case 3:
        CHECK(packet.size() >= 8);
        if (packet[5] == 40) {
          CHECK(packet.size() == 8);
          {
            std::lock_guard lock(mutex_);
            torque_writes_.push_back(packet);
          }
          if (rejected_torque_id.load() == id) error = 32;
          else torque_[id] = packet[6];
        } else {
          CHECK(packet[5] == 41 && packet.size() == 14);
          {
            std::lock_guard lock(mutex_);
            writes_.push_back(packet);
          }
          // Deliberately defer this ACK; no caller may interleave another packet.
          pollfd descriptor{master_, POLLIN, 0};
          CHECK(::poll(&descriptor, 1, 2) == 0);
          if (silent_id.load() == id) return;
          if (rejected_id.load() == id) error = 32;
        }
        break;
      default:
        throw std::runtime_error("unexpected servo instruction");
    }
    Bytes response{255, 255, id, static_cast<std::uint8_t>(data.size() + 2), error};
    response.insert(response.end(), data.begin(), data.end());
    response.push_back(static_cast<std::uint8_t>(
        ~std::accumulate(response.begin() + 2, response.end(), 0)));
    CHECK(::write(master_, response.data(), response.size()) ==
          static_cast<ssize_t>(response.size()));
  }

  int master_{-1}, slave_{-1};
  char path_[128]{};
  std::atomic<bool> stopping_{false};
  std::mutex mutex_;
  std::vector<Bytes> packets_;
  std::vector<Bytes> writes_;
  std::vector<Bytes> torque_writes_;
  std::array<std::uint8_t, 7> torque_{};
  std::array<std::atomic<int>, 7> positions_{};
  std::exception_ptr failure_;
  std::thread worker_;
};

void check_position(const Bytes &packet, std::uint8_t id, int tick,
                    const HalConfig &config) {
  CHECK(packet[2] == id);
  CHECK(packet[6] == config.acceleration);
  CHECK((packet[7] | (packet[8] << 8)) == tick);
  CHECK(packet[9] == 0 && packet[10] == 0);
  CHECK((packet[11] | (packet[12] << 8)) == config.speed);
}

void check_mixed_servos() {
  ServoEmulator emulator;
  auto config = parse_hal_config(load_config("fan_robot_hal"));
  config.servo_device = emulator.path();
  config.io_timeout_ms = 20;
  config.axes[0].mock = true;
  config.axes[2].mock = true;
  config.axes[5].mock = true;
  // These failures must be irrelevant because ID 6 is simulated.
  emulator.wrong_mode_id = 6;
  emulator.rejected_torque_id = 6;
  emulator.feedback_error_id = 6;
  auto bus = make_scservo_bus(config);
  auto &mock = bus->servo(6);
  CHECK(!mock.feedback().valid);
  CHECK(!mock.set_position(2100, Clock::now() + std::chrono::seconds(1)));
  bus->open();
  for (const auto &axis : config.axes) if (axis.mock)
    CHECK(bus->servo(axis.motor_id).set_torque(TorqueState::Enabled,
                                               Clock::now() + std::chrono::seconds(1)));
  for (const auto &axis : config.axes) {
    auto &motor = bus->servo(axis.motor_id);
    if (axis.mock) {
      CHECK(dynamic_cast<MockServo *>(&motor));
      CHECK(motor.read_position() == axis.zero_tick);
    } else {
      CHECK(dynamic_cast<FeetechServo *>(&motor));
      CHECK(motor.read_position() == 2048 + axis.motor_id);
    }
  }
  bus->write_positions({{6, 2200}, {2, 2112}, {1, 2100}, {4, 2114}});
  CHECK(mock.read_position() == 2200);
  CHECK(bus->servo(1).read_position() == 2100);
  CHECK(bus->servo(2).read_position() == 2050);  // Real feedback stays measured.
  auto writes = emulator.position_writes();
  CHECK(writes.size() == 2);
  check_position(writes[0], 2, 2112, config);
  check_position(writes[1], 4, 2114, config);

  bus->submit_positions({{2, 2122}, {3, 2233}, {4, 2124}});
  eventually([&] { return emulator.position_writes().size() == 4; });
  CHECK(bus->servo(3).read_position() == 2233);
  const auto snapshot = mock.feedback();
  std::this_thread::sleep_for(config.feedback_stale + std::chrono::milliseconds(10));
  const auto fresh = mock.feedback();
  CHECK(fresh.valid && fresh.position_tick == snapshot.position_tick);
  CHECK(fresh.sampled_at > snapshot.sampled_at);
  CHECK(Clock::now() - fresh.sampled_at < config.feedback_stale);
  CHECK(mock.set_torque(TorqueState::Enabled, Clock::now() + std::chrono::seconds(1)));
  auto expired = mock.set_position_with_ack(2300, Clock::now());
  CHECK(expired.get().status == ServoStatus::Expired);
  CommandOptions options;
  options.cancelled = std::make_shared<std::atomic<bool>>(true);
  auto cancelled = mock.set_position_with_ack(2300, Clock::now() + std::chrono::seconds(1), options);
  CHECK(cancelled.get().status == ServoStatus::Cancelled);
  CHECK(mock.read_position() == 2200);
  bus->close();
  CHECK(!mock.feedback().valid);
  CHECK(!mock.set_torque(TorqueState::Enabled, Clock::now() + std::chrono::seconds(1)));
  rejects([&] { mock.write_position(2100); }, "closed");

  // Failed real startup must leave simulated motors unavailable too.
  emulator.wrong_mode_id = 5;
  rejects([&] { bus->open(); }, "position mode");
  CHECK(!mock.feedback().valid);
  emulator.wrong_mode_id = 6;
  bus->open();
  CHECK(&bus->servo(6) == &mock);
  CHECK(mock.read_position() == config.axes[5].zero_tick);
  bus->close();

  auto calibration = make_scservo_bus(config, ServoBusMode::ZeroCalibration);
  calibration->open();
  CHECK(calibration->servo(6).read_position() == config.axes[5].zero_tick);
  rejects([&] { calibration->servo(6).write_position(2100); }, "zero calibration");
  CHECK(!calibration->servo(6).set_torque(TorqueState::Enabled,
                                       Clock::now() + std::chrono::seconds(1)));
  calibration->close();
  emulator.finish();
  // Includes probes, feedback and torque, not just position writes.
  for (const auto &packet : emulator.packets()) {
    if (packet[2] == 0xfe) {
      for (std::size_t i = 7; i + 1 < packet.size(); i += 8)
        CHECK(packet[i] == 2 || packet[i] == 4 || packet[i] == 5);
    } else {
      CHECK(packet[2] == 2 || packet[2] == 4 || packet[2] == 5);
    }
  }
}

int main() {
  try {
    check_open_loop_submission();
    check_mixed_servos();
    ServoEmulator emulator;
    auto config = parse_hal_config(load_config("fan_robot_hal"));
    config.servo_device = emulator.path();
    config.zero_calibrated = true;
    config.io_timeout_ms = 20;
    config.speed = 1234;
    config.acceleration = 77;
    auto bus = make_scservo_bus(config);
    bus->open();
    for (const auto &axis : config.axes) {
      CHECK(bus->servo(axis.motor_id).id() == axis.motor_id);
      CHECK(bus->servo(axis.motor_id).read_position() == 2048 + axis.motor_id);
    }

    // Sparse, non-ID order requests must address just those motor instances.
    bus->write_positions({{6, 2345}, {2, 1987}, {4, 2049}});
    auto writes = emulator.position_writes();
    CHECK(writes.size() == 3);
    check_position(writes[0], 6, 2345, config);
    check_position(writes[1], 2, 1987, config);
    check_position(writes[2], 4, 2049, config);
    CHECK(bus->servo(6).read_position() == 2054);  // Feedback is not the target.

    auto &motor = bus->servo(3);
    CHECK(motor.id() == 3);
    // Only the addressed instance's measured cache changes or becomes invalid.
    emulator.set_position(3, 2250);
    eventually([&] { return motor.read_position() == 2250; });
    emulator.feedback_error_id = 3;
    eventually([&] {
      try { motor.read_position(); }
      catch (const std::runtime_error &) { return true; }
      return false;
    });
    rejects([&] { motor.read_position(); }, "fan1.y");
    for (const auto &axis : config.axes)
      if (axis.motor_id != 3)
        CHECK(bus->servo(axis.motor_id).read_position() == 2048 + axis.motor_id);
    emulator.set_position(3, 2260);
    emulator.feedback_error_id = 0;
    eventually([&] {
      try { return motor.read_position() == 2260; }
      catch (const std::runtime_error &) { return false; }
    });
    motor.write_position(2200);  // Public entry must not deadlock in the worker.
    writes = emulator.position_writes();
    CHECK(writes.size() == 4);
    check_position(writes.back(), 3, 2200, config);

    // The controller-facing path allows the worker to merge compatible
    // per-servo requests into one frame; the diagnostic path above requires
    // individual ACKs and therefore stays single-servo.
    bus->submit_positions({{1, 2101}, {2, 2102}});
    eventually([&] { return emulator.sync_writes == 1; });
    writes = emulator.position_writes();
    CHECK(writes.size() == 6);
    check_position(writes[4], 1, 2101, config);
    check_position(writes[5], 2, 2102, config);

    rejects([&] { bus->write_positions({{1, 2100}, {42, 2000}}); }, "unknown servo ID");
    CHECK(emulator.position_writes().size() == 6);

    // Concurrent public calls and background feedback must share one worker.
    auto single = std::async(std::launch::async, [&] { bus->servo(1).write_position(2150); });
    auto multiple = std::async(std::launch::async, [&] {
      bus->write_positions({{2, 2151}, {5, 2152}});
    });
    single.get();
    multiple.get();
    writes = emulator.position_writes();
    CHECK(writes.size() == 9);
    const std::size_t batch_start = writes[6][2] == 1 ? 7 : 6;
    check_position(writes[batch_start], 2, 2151, config);
    check_position(writes[batch_start + 1], 5, 2152, config);
    check_position(writes[batch_start == 7 ? 6 : 8], 1, 2150, config);

    // A failed motor ACK stops subsequent targets and reaches the caller.
    emulator.rejected_id = 2;
    rejects([&] { bus->write_positions({{6, 2000}, {2, 2050}, {4, 2070}}); }, "ID 2");
    writes = emulator.position_writes();
    CHECK(writes.size() == 11);
    check_position(writes[9], 6, 2000, config);
    check_position(writes[10], 2, 2050, config);
    emulator.rejected_id = 0;
    emulator.silent_id = 5;
    rejects([&] { bus->servo(5).write_position(2000); }, "ID 5");
    emulator.silent_id = 0;
    bus->servo(4).write_position(2070);  // Exceptions must not kill the bus worker.
    CHECK(emulator.position_writes().size() == 13);
    bus->close();
    rejects([&] { motor.write_position(2000); }, "closed");
    CHECK(!motor.set_position(2000, Clock::now() + std::chrono::seconds(1)));
    CHECK(!motor.set_torque(TorqueState::Enabled, Clock::now() + std::chrono::seconds(1)));
    for (const auto &axis : config.axes)
      rejects([&] { bus->servo(axis.motor_id).read_position(); }, "feedback is not available");

    // A late probe failure must neither enable torque nor expose earlier caches.
    emulator.wrong_mode_id = 5;
    const auto torque_before = emulator.torque_writes().size();
    rejects([&] { bus->open(); }, "position mode: fan2.y");
    // Partial startup unloads every axis that answered the probe.
    CHECK(emulator.torque_writes().size() >= torque_before + 4);
    for (const auto &axis : config.axes)
      rejects([&] { bus->servo(axis.motor_id).read_position(); }, "feedback is not available");
    emulator.wrong_mode_id = 0;

    // A torque failure must also invalidate all feedback sampled during startup.
    emulator.rejected_torque_id = 4;
    rejects([&] { bus->open(); }, "failed to set servo torque: fan1.x");
    const auto torque_writes = emulator.torque_writes();
    CHECK(torque_writes.size() >= torque_before + 10);
    CHECK(std::any_of(torque_writes.begin() + static_cast<std::ptrdiff_t>(torque_before + 4),
                      torque_writes.end(), [](const auto &packet) { return packet[2] == 4; }));
    for (const auto &axis : config.axes)
      rejects([&] { bus->servo(axis.motor_id).read_position(); }, "feedback is not available");
    emulator.rejected_torque_id = 0;

    // Existing motor references survive close/open and receive fresh measurements.
    emulator.set_position(3, 2270);
    bus->open();
    CHECK(&bus->servo(3) == &motor);
    CHECK(motor.read_position() == 2270);
    bus->close();

    auto calibration = make_scservo_bus(config, ServoBusMode::ZeroCalibration);
    calibration->open();
    CHECK(!calibration->servo(1).set_position(2100, Clock::now() + std::chrono::seconds(1)));
    CHECK(!calibration->servo(1).set_torque(TorqueState::Enabled, Clock::now() + std::chrono::seconds(1)));
    rejects([&] { calibration->servo(1).write_position(2100); }, "zero calibration");
    rejects([&] { calibration->write_positions({{2, 2100}, {3, 2200}}); }, "zero calibration");
    CHECK(emulator.position_writes().size() == 13);
    calibration->close();
    emulator.finish();
    std::cout << "Servo bus: motor lifecycle, independent feedback, serialized I/O, ACK failures and calibration guards passed\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
