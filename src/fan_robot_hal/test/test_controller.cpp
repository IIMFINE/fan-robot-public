#include "fan_robot_hal/controller.hpp"
#include <cmath>
#include <iostream>

using namespace fan_robot_hal;
using namespace std::chrono_literals;
#define CHECK(x) do { if (!(x)) throw std::runtime_error("check failed: " #x); } while (false)
template<class F> void rejects(F f) {
  bool rejected = false;
  try { f(); } catch (const std::exception &) { rejected = true; }
  CHECK(rejected);
}
struct FakeServos : ServoBus {
  std::vector<std::string> &events;
  std::vector<ServoTarget> last;
  bool fail_write{}, fail_feedback{}, closed{};
  explicit FakeServos(std::vector<std::string> &events) : events(events) {}
  void open() override { closed = false; }
  void write_positions(const std::vector<ServoTarget> &targets) override {
    events.push_back("servo");
    if (fail_write) throw std::runtime_error("injected servo write failure");
    last = targets;
  }
  int read_position(std::uint8_t) override {
    if (fail_feedback) throw std::runtime_error("injected feedback failure");
    return 2048;
  }
  FeedbackSnapshot feedback(std::uint8_t id) override {
    (void)id;
    if (fail_feedback) throw std::runtime_error("injected feedback failure");
    return {2048, true, Clock::now(), ServoStatus::Accepted, true, true, Clock::now()};
  }
  void close() noexcept override { closed = true; }
};
struct FakeFans : FanOutput {
  std::vector<std::string> &events;
  std::array<float, 3> last{};
  bool closed{}, fail_write{};
  explicit FakeFans(std::vector<std::string> &events) : events(events) {}
  void open() override { closed = false; }
  void write(const std::array<float, 3> &value) override {
    events.push_back(value == std::array<float, 3>{} ? "zero" : "fan");
    if (fail_write) throw std::runtime_error("injected fan write failure");
    last = value;
  }
  void close() noexcept override { closed = true; }
};
struct FakeHardware : Hardware {
  FakeServos servo_bus;
  FakeFans fan_output;
  explicit FakeHardware(std::vector<std::string> &events) : servo_bus(events), fan_output(events) {}
  ServoBus &servos() noexcept override { return servo_bus; }
  FanOutput &fans() noexcept override { return fan_output; }
  bool is_mock() const noexcept override { return true; }
};
Json command(std::int64_t sequence, std::string id = "app-a") {
  return {{"stream_id", id}, {"sequence", sequence}, {"source_time_ns", 1}, {"enabled", true},
          {"axis_names", {"fan0.y"}}, {"axis_angles_rad", {0.1}},
          {"fan_names", {"fan0"}}, {"fan_strengths", {0.4}}};
}
int main() {
  try {
    auto config = parse_hal_config(load_config("fan_robot_hal"));
    // Test mapping independent of name, ID, array order and fan channel.
    config.axes[0].motor_id = 42;
    config.axes[1].direction = -1;
    std::swap(config.fans[0].channel, config.fans[2].channel);
    config.fans[0].calibration = {{0, 0}, {0.5, 0.25}, {1, 1}};
    DeviceRegistry registry(config);
    CHECK(registry.servo_target(0, 0).tick == 2048);
    CHECK(registry.servo_target(1, 0).tick == 2048);
    CHECK(registry.servo_target(0, 0.1).id == 42);
    CHECK(registry.servo_target(0, 0.1).tick == 2113);
    CHECK(registry.servo_target(1, 0.1).tick == 1983);
    CHECK(std::abs(registry.fan_output({0.4F, 0, 0})[2] - 0.2F) < 1e-6);
    auto invalid = command(0);
    invalid["axis_names"] = {"fan0.y", "fan0.y"};
    invalid["axis_angles_rad"] = {0.1, 0.2};
    rejects([&] { registry.validate(invalid); });
    invalid["axis_names"] = {"missing"};
    rejects([&] { registry.validate(invalid); });

    std::vector<std::string> events;
    FakeHardware hardware(events);
    auto &servos = hardware.servo_bus;
    auto &fans = hardware.fan_output;
    HalController controller(config, hardware);
    const Time start{};
    CHECK(controller.start(start));
    CHECK(events == std::vector<std::string>{"zero"});
    events.clear();
    CHECK(controller.submit(command(0), start));
    controller.tick(start + 1ms);
    CHECK((events == std::vector<std::string>{"servo", "fan"}));
    CHECK(servos.last.size() == 1 && servos.last[0].id == 42);
    CHECK(std::abs(fans.last[2] - 0.2F) < 1e-6);
    // Multiple sparse commands before a tick must merge, never erase other axes.
    auto partial = command(1);
    partial["fan_names"] = Json::array();
    partial["fan_strengths"] = Json::array();
    CHECK(controller.submit(partial, start + 10ms));
    partial["sequence"] = 2;
    partial["axis_names"] = {"fan1.x"};
    partial["axis_angles_rad"] = {-0.1};
    CHECK(controller.submit(partial, start + 11ms));
    controller.tick(start + 12ms);
    CHECK(servos.last.size() == 2);
    CHECK(!controller.submit(partial, start + 60ms));
    partial["sequence"] = 3;
    CHECK(controller.submit(partial, start + 70ms));
    // Axis-only traffic cannot keep fan0's stale throttle alive.
    events.clear();
    controller.tick(start + 80ms);
    CHECK(events == std::vector<std::string>{"zero"});
    const auto writes = controller.state(start + 81ms)["servo_write_batches"];
    controller.tick(start + 90ms);
    CHECK(controller.state(start + 90ms)["servo_write_batches"] == writes);
    CHECK(!controller.submit(command(2), start + 160ms));
    CHECK(controller.submit(command(0, "app-b"), start + 161ms));
    controller.tick(start + 162ms);
    CHECK(!controller.submit(command(100, "app-a"), start + 300ms));

    auto disabled = command(1, "app-b");
    disabled["enabled"] = false;
    disabled["axis_names"] = Json::array();
    disabled["axis_angles_rad"] = Json::array();
    disabled["fan_names"] = Json::array();
    disabled["fan_strengths"] = Json::array();
    CHECK(controller.submit(disabled, start + 163ms));
    events.clear();
    controller.tick(start + 164ms);
    CHECK(events == std::vector<std::string>{"zero"});
    // A disabled packet's axis targets were not applied; a fan-only restart can't replay them.
    auto fan_only = command(2, "app-b");
    fan_only["axis_names"] = Json::array();
    fan_only["axis_angles_rad"] = Json::array();
    rejects([&] { controller.submit(fan_only, start + 165ms); });

    CHECK(controller.submit(command(3, "app-b"), start + 167ms));
    servos.fail_write = true;
    events.clear();
    controller.tick(start + 168ms);
    CHECK((events == std::vector<std::string>{"servo", "zero"}));
    CHECK(controller.state(start + 169ms)["state"] == "FAULT");
    CHECK(servos.closed && fans.closed);
    CHECK(!controller.submit(command(4, "app-b"), start + 170ms));

    MessageCodec codec("HalCommand"), state_codec("HalState");
    CHECK(codec.decode(codec.encode(disabled))["enabled"] == false);
    CHECK(state_codec.decode(state_codec.encode(controller.state(start + 171ms)))["state"] == "FAULT");

    auto json_config = load_config("fan_robot_hal");
    json_config["axes"][1]["motor_id"] = json_config["axes"][0]["motor_id"];
    rejects([&] { parse_hal_config(json_config); });
    json_config = load_config("fan_robot_hal");
    json_config["fans"][0]["calibration"] = {{0, 0.2}, {1, 1}};
    rejects([&] { parse_hal_config(json_config); });
    json_config = load_config("fan_robot_hal");
    json_config["axes"][0]["angle_reference"] = "invalid";
    rejects([&] { parse_hal_config(json_config); });
    json_config = load_config("fan_robot_hal");
    json_config["axes"][0]["max_angle_rad"] = -0.1;
    rejects([&] { parse_hal_config(json_config); });

    events.clear();
    FakeHardware bad_hardware(events);
    auto &bad_servos = bad_hardware.servo_bus;
    auto &bad_fans = bad_hardware.fan_output;
    bad_servos.fail_feedback = true;
    HalController failed_start(parse_hal_config(load_config("fan_robot_hal")), bad_hardware);
    CHECK(!failed_start.start(start));
    CHECK(bad_servos.closed && bad_fans.closed);
    CHECK(failed_start.state(start)["state"] == "FAULT");
    std::cout << "HAL: mapping, atomic validation, sparse targets, stop, watchdog and fault checks passed\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
