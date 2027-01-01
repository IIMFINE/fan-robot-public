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

int main() {
  try {
    auto root = load_config("fan_robot_hal");
    // Old configurations retain real hardware behavior; typos must never select a fallback.
    root.erase("backend");
    CHECK(parse_hal_config(root).backend == HardwareBackend::Real);
    for (const Json backend : {Json("virtual"), Json(""), Json(false), Json(nullptr)}) {
      root["backend"] = backend;
      rejects([&] { parse_hal_config(root); });
    }

    root["backend"] = "real";
    for (auto &axis : root["axes"]) axis.erase("mock");
    for (const auto &axis : parse_hal_config(root).axes) CHECK(!axis.mock);
    root["axes"][0]["mock"] = true;
    root["axes"][1]["mock"] = false;
    CHECK(parse_hal_config(root).axes[0].mock);
    CHECK(!parse_hal_config(root).axes[1].mock);
    for (const Json value : {Json("true"), Json(1), Json(0), Json(nullptr), Json::array()}) {
      root["axes"][0]["mock"] = value;
      rejects([&] { parse_hal_config(root); });
    }
    root["axes"][0]["mock"] = true;
    auto config = parse_hal_config(root);
    config.servo_device = "/nonexistent/fan-robot-servo";
    config.fan_device = "/nonexistent/fan-robot-fan";
    // Real control needs calibrated zeros, but capture must work before calibration.
    rejects([&] { make_hardware(config); });
    CHECK(!make_hardware(config, ServoBusMode::ZeroCalibration)->is_mock());
    config.zero_calibrated = true;
    auto real = make_hardware(config);
    CHECK(!real->is_mock());
    HalController real_controller(config, *real);
    CHECK(!real_controller.start(Time{}));
    CHECK(real_controller.state(Time{})["state"] == "FAULT");
    CHECK(real_controller.state(Time{})["mock"] == false);

    // All-mock axes need neither a servo port nor calibrated hardware zeros.
    // The global real backend still selects the physical ESP32 fan output.
    for (auto &axis : config.axes) axis.mock = true;
    config.zero_calibrated = false;
    auto mock_axes = make_hardware(config);
    CHECK(!mock_axes->is_mock());
    mock_axes->servos().open();
    for (const auto &axis : config.axes) {
      auto &motor = mock_axes->servos().servo(axis.motor_id);
      CHECK(dynamic_cast<MockServo *>(&motor));
      CHECK(motor.read_position() == axis.zero_tick);
    }
    for (const auto &axis : config.axes)
      CHECK(mock_axes->servos().servo(axis.motor_id).set_torque(
          TorqueState::Enabled, Clock::now() + std::chrono::seconds(1)));
    mock_axes->servos().write_positions({{1, 2111}, {6, 2222}});
    CHECK(mock_axes->servos().servo(1).read_position() == 2111);
    CHECK(mock_axes->servos().servo(6).read_position() == 2222);
    rejects([&] { mock_axes->fans().open(); });
    mock_axes->servos().close();
    CHECK(!mock_axes->servos().servo(1).feedback().valid);
    mock_axes->servos().open();
    CHECK(mock_axes->servos().servo(1).read_position() == config.axes[0].zero_tick);
    mock_axes->servos().close();

    root["backend"] = "mock";
    root["sts3215"]["device"] = "/nonexistent/fan-robot-servo";
    root["esp32"]["device"] = "/nonexistent/fan-robot-fan";
    config = parse_hal_config(root);
    auto mock = make_hardware(config);
    CHECK(mock->is_mock());
    HalController controller(config, *mock);
    const Time start{};
    CHECK(controller.start(start));
    CHECK(controller.state(start)["axis_torque_enabled"] ==
          Json::array({false, false, false, false, false, false}));
    CHECK(controller.state(start)["axis_torque_valid"] ==
          Json::array({true, true, true, true, true, true}));
    auto &servo = mock->servos().servo(1);
    CHECK(servo.id() == 1);
    CHECK(dynamic_cast<MockServo *>(&mock->servos().servo(2)));  // Global override beats false.
    CHECK(servo.read_position() == config.axes[0].zero_tick);
    CHECK(servo.set_torque(TorqueState::Enabled, Clock::now() + 1s));
    servo.write_position(2100);
    CHECK(servo.read_position() == 2100);
    CHECK(controller.state(start)["mock"] == true);
    Json command = {
      {"stream_id", "hardware-test"}, {"sequence", 0}, {"source_time_ns", 1}, {"enabled", true},
      {"axis_names", {"fan0.y"}}, {"axis_angles_rad", {0.1}},
      {"fan_names", {"fan0"}}, {"fan_strengths", {0.4}}
    };
    CHECK(controller.submit(command, start));
    for (int i = 1; i <= 5; ++i) controller.tick(start + i * 1ms);
    auto state = controller.state(start + 5ms);
    CHECK(state["state"] == "ACTIVE");
    CHECK(state["axis_torque_enabled"] == Json::array({true, true, true, true, true, true}));
    CHECK(state["axis_feedback_valid"][0] == true);
    CHECK(std::abs(state["axis_angles_rad"][0].get<double>() - 0.1) < 0.002);
    CHECK(std::abs(state["fan_strengths"][0].get<double>() - 0.4) < 1e-6);
    controller.tick(start + config.watchdog);
    CHECK(controller.state(start + config.watchdog)["axis_torque_enabled"] ==
          Json::array({false, false, false, false, false, false}));
    CHECK(controller.state(start + config.watchdog)["axis_torque_valid"] ==
          Json::array({true, true, true, true, true, true}));
    CHECK(controller.state(start + config.watchdog)["state"] == "READY");
    CHECK(controller.state(start + config.watchdog)["fan_strengths"] == Json::array({0, 0, 0}));
    controller.shutdown();
    CHECK(controller.state(start + config.watchdog)["state"] == "STOPPED");
    CHECK(!servo.feedback().valid);
    auto mock_calibration = make_hardware(config, ServoBusMode::ZeroCalibration);
    mock_calibration->servos().open();
    auto &calibration_motor = mock_calibration->servos().servo(1);
    CHECK(calibration_motor.read_position() == config.axes[0].zero_tick);
    CHECK(!calibration_motor.set_position(2100, Clock::now() + 1s));
    CHECK(!calibration_motor.set_torque(TorqueState::Enabled, Clock::now() + 1s));
    CHECK(calibration_motor.set_torque(TorqueState::Disabled, Clock::now() + 1s));
    mock_calibration->servos().close();
    std::cout << "Hardware: runtime selection, real calibration guard and mock control checks passed\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
