#pragma once
#include <array>
#include <string>
#include "fan_robot_app/communication.hpp"

namespace fan_robot_app {
struct Axis {
  std::string name;
  double min_rad{};
  double max_rad{};
};
struct Fan {
  std::string name;
  double azimuth_rad{};
  Axis y;
  Axis x;
};
struct AppConfig {
  std::string input_key;
  std::string output_key;
  std::string hal_state_key;
  std::string perception_control_key;
  std::string perception_state_key;
  std::string observation_key;
  std::string robot_state_key;
  std::string zenoh_config_path;
  double rate_hz{};
  std::chrono::milliseconds watchdog{};
  std::array<double, 3> active_fan_strengths{};
  double center_tolerance_rad{0.03};
  std::size_t center_confirm_samples{3};
  std::chrono::milliseconds activation_timeout{5000};
  std::chrono::milliseconds hal_state_timeout{300};
  std::chrono::milliseconds perception_state_timeout{300};
  std::size_t observation_confirm_samples{3};
  std::chrono::milliseconds observation_max_age{120};
  std::chrono::milliseconds observation_timeout{300};
  std::chrono::milliseconds web_request_timeout{500};
  std::string web_host{"0.0.0.0"};
  std::uint16_t web_port{8080};
  std::array<Fan, 3> fans;
};
using Directions = std::array<std::array<double, 3>, 3>;
using Angles = std::array<std::array<double, 2>, 3>;
}
