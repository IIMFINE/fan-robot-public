#include "fan_robot_app/config.hpp"
#include "fan_robot_app/controller.hpp"
#include "fan_robot_app/kinematics.hpp"
#include <cmath>
#include <iostream>

using namespace fan_robot_app;
using namespace std::chrono_literals;
#define CHECK(x) do { if (!(x)) throw std::runtime_error("check failed: " #x); } while (false)
template<class F> void rejects(F f) {
  bool rejected = false;
  try { f(); } catch (const std::exception &) { rejected = true; }
  CHECK(rejected);
}
Directions forward(const AppConfig &config, double y, double x) {
  Directions result{};
  for (std::size_t i = 0; i < 3; ++i) {
    const double a = config.fans[i].azimuth_rad;
    const double radial = -std::cos(y) * std::cos(x);
    const double tangent = -std::sin(x);
    result[i] = {std::cos(a) * radial - std::sin(a) * tangent,
                 std::sin(a) * radial + std::cos(a) * tangent,
                 std::sin(y) * std::cos(x)};
  }
  return result;
}
Json command(const AppConfig &config, std::int64_t seq, const std::string &id = "rl-a") {
  return {{"stream_id", id}, {"sequence", seq}, {"source_time_ns", 1},
          {"enabled", true}, {"throttle", {0.1, 0.2, 0.3}},
          {"direction", forward(config, 0.82, 0.1)}};
}
int main() {
  try {
    auto config = load_app_config();
    config.center_confirm_samples = 1;
    config.observation_confirm_samples = 1;
    for (double y : {0.0, 0.2, 0.82, 1.4}) {
      for (double x : {-0.45, 0.0, 0.1, 0.45}) {
        const auto result = inverse_kinematics(forward(config, y, x), config);
        for (const auto &angles : result) {
          CHECK(std::abs(angles[0] - y) < 1e-6);
          CHECK(std::abs(angles[1] - x) < 1e-6);
        }
      }
    }
    auto bad_direction = forward(config, 0, 0);
    bad_direction[0] = {0, 1, 0};
    rejects([&] { inverse_kinematics(bad_direction, config); });
    bad_direction[0] = {0, 0, 0};
    rejects([&] { inverse_kinematics(bad_direction, config); });
    rejects([&] { inverse_kinematics(forward(config, 1.5, 0), config); });

    MessageCodec input("FanCommand"), output("HalCommand");
    AppController controller(config, "app-test");
    const Time start{};
    const auto startup = output.decode(output.encode(controller.tick(start)));
    CHECK(!startup["enabled"].get<bool>());
    CHECK(!startup.contains("servo_torque_enabled"));
    CHECK(controller.request_state("active", start));
    const Json hal_state = {
      {"stream_id", "hal-test"}, {"sequence", 0}, {"source_time_ns", 1},
      {"state", "READY"}, {"fault", ""}, {"axis_angles_rad", {0, 0, 0, 0, 0, 0}},
      {"axis_feedback_valid", {true, true, true, true, true, true}},
      {"axis_torque_enabled", {true, true, true, true, true, true}},
      {"axis_torque_valid", {true, true, true, true, true, true}},
      {"axis_feedback_age_ms", {1, 1, 1, 1, 1, 1}},
      {"axis_torque_age_ms", {1, 1, 1, 1, 1, 1}},
    };
    const Json perception_state = {
      {"stream_id", "perception-test"}, {"sequence", 0}, {"source_time_ns", 1},
      {"accepted_stream_id", "app-test"}, {"accepted_sequence", 1},
      {"transition_id", "transition"}, {"detection_enabled", true},
      {"camera_ready", true}, {"fault", ""},
    };
    CHECK(controller.submit_hal_state(hal_state, start));
    CHECK(controller.submit_perception_state(perception_state, start));
    const auto preparing = output.decode(output.encode(controller.tick(start + 1ms)));
    CHECK(preparing["enabled"] == true);
    CHECK(!preparing.contains("servo_torque_enabled"));
    for (const auto &strength : preparing["fan_strengths"])
      CHECK(std::abs(strength.get<double>() - 0.1) < 1e-5);
    const auto ready = output.decode(output.encode(controller.tick(start + 2ms)));
    CHECK(ready["enabled"] == true);
    for (const auto &strength : ready["fan_strengths"])
      CHECK(std::abs(strength.get<double>() - 0.1) < 1e-5);
    const Json observation = {
      {"schema_version", 2}, {"sequence", 1}, {"source_time_ns", 1},
      {"observed", true}, {"valid", true}, {"measurement_age_ms", 1.0},
    };
    CHECK(controller.submit_observation(observation, start + 3ms));
    auto sample = input.decode(input.encode(command(config, 10)));
    CHECK(controller.submit(sample, start));
    const auto applied = output.decode(output.encode(controller.tick(start + 4ms)));
    CHECK(applied["enabled"] == true);
    CHECK(!applied.contains("servo_torque_enabled"));
    CHECK(applied["axis_names"] == Json({"fan0.y", "fan0.x", "fan1.y", "fan1.x", "fan2.y", "fan2.x"}));
    CHECK(std::abs(applied["axis_angles_rad"][0].get<double>() - 0.82) < 1e-6);
    CHECK(!applied.contains("servo_id") && !applied.contains("position_tick"));
    CHECK(!controller.submit(command(config, 10), start + 20ms));
    CHECK(!controller.submit(command(config, 0, "other"), start + 20ms));
    CHECK(!controller.tick(start + 100ms)["enabled"].get<bool>());
    CHECK(!controller.request_state("active", start + 101ms));
    auto hal_disabled = hal_state;
    hal_disabled["sequence"] = 1;
    hal_disabled["axis_torque_enabled"] = {false, false, false, false, false, false};
    CHECK(controller.submit_hal_state(hal_disabled, start + 102ms));
    CHECK(controller.tick(start + 103ms)["enabled"] == false);
    CHECK(controller.snapshot(start + 104ms)["state"] == "closed");
    CHECK(controller.request_state("active", start + 105ms));
    auto bad = command(config, 1, "rl-b");
    bad["throttle"][2] = 1.1;
    rejects([&] { controller.submit(bad, start + 106ms); });
    rejects([&] { input.encode(Json{{"sequence", 0}}); });
    bad = command(config, -1);
    rejects([&] { controller.submit(bad, start + 200ms); });

    auto json_config = load_config("fan_robot_hal");
    json_config["app"] = load_config("fan_robot_app");
    json_config["app"]["zenoh"]["output_key"] = "fan_robot/**";
    rejects([&] { parse_app_config(json_config); });
    json_config = load_config("fan_robot_hal");
    json_config["app"] = load_config("fan_robot_app");
    json_config["app"]["fans"][1]["azimuth_rad"] = "invalid";
    rejects([&] { parse_app_config(json_config); });
    std::cout << "App: IK, wire schemas, timeout, restart and invalid-input checks passed\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
