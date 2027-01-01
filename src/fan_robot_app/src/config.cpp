#include "fan_robot_app/config.hpp"
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>

namespace fan_robot_app {

AppConfig parse_app_config(const Json &root) {
  AppConfig config;
  const auto &app = root.at("app");
  const auto &zenoh = app.at("zenoh");
  const auto &control = app.at("control");
  config.input_key = name(zenoh.at("input_key"));
  config.output_key = name(zenoh.at("output_key"));
  config.hal_state_key = name(zenoh.value("hal_state_key", "fan_robot/hal/state"));
  config.perception_control_key = name(zenoh.value(
      "perception_control_key", "fan_robot/perception/control"));
  config.perception_state_key = name(zenoh.value(
      "perception_state_key", "fan_robot/perception/state"));
  config.observation_key = name(zenoh.value(
      "observation_key", "fan_robot/rl/eval/ball_position"));
  config.robot_state_key = name(zenoh.value(
      "robot_state_key", "fan_robot/app/state"));
  validate_key(config.input_key);
  validate_key(config.output_key);
  for (const auto &key : {config.hal_state_key, config.perception_control_key,
                          config.perception_state_key, config.observation_key,
                          config.robot_state_key}) validate_key(key);
  if (config.input_key == config.output_key) throw std::invalid_argument("input/output keys must differ");
  config.zenoh_config_path = zenoh.value("config_path", "");
  config.rate_hz = rate_hz(control);
  config.watchdog = watchdog(control);
  const auto lifecycle = app.value("lifecycle", Json::object());
  if (!lifecycle.is_object()) throw std::invalid_argument("app.lifecycle must be a table");
  if (lifecycle.contains("active_fan_strengths")) {
    const auto &strengths = lifecycle.at("active_fan_strengths");
    if (!strengths.is_array() || strengths.size() != 3)
      throw std::invalid_argument("lifecycle.active_fan_strengths needs three values");
    for (std::size_t i = 0; i < 3; ++i)
      config.active_fan_strengths[i] = number(strengths.at(i), 0, 1, "active_fan_strengths");
  }
  config.center_tolerance_rad = number(
      lifecycle.value("center_tolerance_rad", config.center_tolerance_rad), 1e-6, M_PI,
      "center_tolerance_rad");
  config.center_confirm_samples = static_cast<std::size_t>(integer(
      lifecycle.value("center_confirm_samples", config.center_confirm_samples), 1, 1000,
      "center_confirm_samples"));
  config.activation_timeout = std::chrono::milliseconds(integer(
      lifecycle.value("activation_timeout_ms", config.activation_timeout.count()), 100, 600000,
      "activation_timeout_ms"));
  config.hal_state_timeout = std::chrono::milliseconds(integer(
      lifecycle.value("hal_state_timeout_ms", config.hal_state_timeout.count()), 10, 60000,
      "hal_state_timeout_ms"));
  config.perception_state_timeout = std::chrono::milliseconds(integer(
      lifecycle.value("perception_state_timeout_ms", config.perception_state_timeout.count()),
      10, 60000, "perception_state_timeout_ms"));
  config.observation_confirm_samples = static_cast<std::size_t>(integer(
      lifecycle.value("observation_confirm_samples", config.observation_confirm_samples), 1,
      1000, "observation_confirm_samples"));
  config.observation_max_age = std::chrono::milliseconds(integer(
      lifecycle.value("observation_max_age_ms", config.observation_max_age.count()), 1, 60000,
      "observation_max_age_ms"));
  config.observation_timeout = std::chrono::milliseconds(integer(
      lifecycle.value("observation_timeout_ms", config.observation_timeout.count()), 10, 60000,
      "observation_timeout_ms"));
  const auto web = app.value("web", Json::object());
  if (!web.is_object()) throw std::invalid_argument("app.web must be a table");
  config.web_host = name(web.value("host", config.web_host));
  config.web_port = static_cast<std::uint16_t>(integer(
      web.value("port", config.web_port), 1, 65535, "web.port"));
  const auto &fans = root.at("fans");
  const auto &app_fans = app.at("fans");
  const auto &axes = root.at("axes");
  if (!fans.is_array() || fans.size() != 3 || !app_fans.is_array() ||
      app_fans.size() != 3 || !axes.is_array() || axes.size() != 6)
    throw std::invalid_argument("HAL config requires three fans and six axes");
  std::map<std::string, Axis> axis_by_name;
  for (const auto &item : axes) {
    Axis axis;
    axis.name = name(item.at("name"));
    axis.min_rad = number(item.at("min_angle_rad"), -M_PI, 0, "min_angle_rad");
    axis.max_rad = number(item.at("max_angle_rad"), 0, M_PI, "max_angle_rad");
    if (axis.min_rad >= axis.max_rad || !axis_by_name.emplace(axis.name, axis).second)
      throw std::invalid_argument("invalid/duplicate HAL axis range");
  }
  std::set<std::string> names;
  for (std::size_t i = 0; i < 3; ++i) {
    const auto &item = fans.at(i);
    const auto &app_item = app_fans.at(i);
    auto &fan = config.fans[i];
    const auto hal_name = name(item.at("name"));
    fan.name = name(app_item.at("name"));
    if (fan.name != hal_name)
      throw std::invalid_argument("App and HAL fan names must match");
    if (!names.insert(fan.name).second) throw std::invalid_argument("duplicate fan/axis name");
    fan.azimuth_rad = number(app_item.at("azimuth_rad"), -2 * M_PI, 2 * M_PI,
                             "azimuth_rad");
    const auto y_name = name(item.at("y_axis_name"));
    const auto x_name = name(item.at("x_axis_name"));
    if (y_name == x_name) throw std::invalid_argument("fan axes must be distinct");
    const auto y = axis_by_name.find(y_name), x = axis_by_name.find(x_name);
    if (y == axis_by_name.end() || x == axis_by_name.end())
      throw std::invalid_argument("fan references an unknown HAL axis");
    fan.y = y->second;
    fan.x = x->second;
    if (fan.y.min_rad <= -M_PI || fan.y.max_rad >= M_PI ||
        fan.x.min_rad <= -M_PI / 2 || fan.x.max_rad >= M_PI / 2 ||
        !names.insert(fan.y.name).second || !names.insert(fan.x.name).second)
      throw std::invalid_argument("invalid axis range, IK branch or duplicate name");
  }
  return config;
}

AppConfig load_app_config(std::filesystem::path hal_path, std::filesystem::path app_path) {
  auto hal_config = load_config("fan_robot_hal", std::move(hal_path));
  const auto app_config = load_config("fan_robot_app", std::move(app_path));
  hal_config["app"] = {
      {"zenoh", app_config.at("zenoh")},
      {"control", app_config.at("control")},
      {"fans", app_config.at("fans")},
      {"lifecycle", app_config.value("lifecycle", Json::object())},
      {"web", app_config.value("web", Json::object())},
  };
  return parse_app_config(hal_config);
}
}
