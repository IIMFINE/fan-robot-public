#include "fan_robot_hal/zero_calibration.hpp"
#include "fan_robot_hal/hardware.hpp"
#include <algorithm>
#include <iostream>

namespace {
void wait_for_enter(const std::string &prompt) {
  std::cout << prompt << "\nPress Enter to continue, or type anything to cancel: " << std::flush;
  std::string line;
  if (!std::getline(std::cin, line) || !line.empty())
    throw std::runtime_error("zero calibration cancelled; no file was written");
}
}

int main(int argc, char **argv) {
  using namespace fan_robot_hal;
  try {
    std::filesystem::path path;
    bool mock_override = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--config" && i + 1 < argc) path = argv[++i];
      else if (arg == "--mock") mock_override = true;
      else if (arg == "--help") {
        std::cout << "fan_robot_hal_calibrate_zero [--config PATH] [--mock]\n"
                     "Select backend in the HAL config (real or mock); --mock overrides it.\n"
                     "Manually rotate each joint to its two mechanical stops; capture the configured angle reference.\n"
                     "Writes zero_calibration_path from the HAL configuration.\n"
                     "Hardware mode releases torque for manual positioning and leaves it off.\n"
                     "Mock axes use the configured angle limits as simulated endpoints.\n"
                     "Mock output is marked mock=true and cannot enable hardware startup.\n";
        return 0;
      } else throw std::invalid_argument("unknown/incomplete argument: " + arg);
    }
    auto config = load_hal_config(path, false);
    if (mock_override) config.backend = HardwareBackend::Mock;
    if (config.zero_calibration_path.empty())
      throw std::invalid_argument("set zero_calibration_path in the HAL configuration first");
    auto hardware = make_hardware(config, ServoBusMode::ZeroCalibration);
    const bool mock = hardware->is_mock();
    if (mock && std::filesystem::exists(config.zero_calibration_path) &&
        !load_config("fan_robot_hal", config.zero_calibration_path).at("mock").get<bool>())
      throw std::runtime_error("mock calibration cannot overwrite a hardware calibration file");

    auto &servos = hardware->servos();
    const bool has_real_axes = !mock && std::any_of(config.axes.begin(), config.axes.end(),
        [](const auto &axis) { return !axis.mock; });
    if (has_real_axes)
      wait_for_enter("Stop the HAL and fan outputs. Support all gimbals before torque is released.");
    servos.open();
    const auto calibration = capture_zero_calibration(config, servos, mock,
        [](const AxisConfig &axis, bool second) {
          wait_for_enter("Torque is off. " + axis.name + " (ID " + std::to_string(axis.motor_id) +
              "): rotate manually to the " + (second ? "SECOND (opposite)" : "FIRST") +
              " mechanical stop and hold still.\nThe two stops define the minimum and maximum "
              "encoder ticks. Do not force the stop.");
        });
    servos.close();
    apply_zero_calibration(config, calibration);
    save_zero_calibration(config.zero_calibration_path, calibration);
    for (const auto &axis : calibration.at("axes"))
      std::cout << axis.at("name").get<std::string>() << " (ID " << axis.at("motor_id")
                << "): min_tick=" << axis.at("min_tick") << ", max_tick=" << axis.at("max_tick")
                << ", zero_tick=" << axis.at("zero_tick") << '\n';
    std::cout << "Saved " << (mock ? "mock" : "hardware") << " zeros to "
              << config.zero_calibration_path << '\n';
    if (has_real_axes) std::cout << "Servo torque remains off; joints have not been moved to their angle reference.\n";
    try { validate_axis_limits(config); }
    catch (const std::exception &error) {
      std::cerr << "Zeros were saved, but HAL startup will reject these limits: " << error.what()
                << "\nUpdate the angle limits in the HAL config or the mechanical setup, then run "
                   "--validate-config.\n";
      return 2;
    }
    return 0;
  } catch (const std::exception &error) {
    std::cerr << "fan_robot_hal_calibrate_zero: " << error.what() << '\n';
    return 1;
  }
}
