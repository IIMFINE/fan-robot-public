#pragma once
#include <array>
#include <vector>
#include "fan_robot_hal/communication.hpp"

namespace fan_robot_hal {
enum class HardwareBackend { Real, Mock };
enum class AxisAngleReference { Zero, MinAngle };

struct AxisConfig {
  std::string name;
  std::uint8_t motor_id{};
  // Simulation fallback; hardware startup requires reference ticks from the calibration file.
  int zero_tick{2048};
  int direction{}, min_tick{}, max_tick{};
  double ticks_per_rad{}, min_angle_rad{}, max_angle_rad{};
  // Zero: zero_tick maps to 0 rad (the X-axis/middle-tick convention).
  // MinAngle: zero_tick maps to min_angle_rad at min_tick (the Y-axis convention).
  AxisAngleReference angle_reference{AxisAngleReference::Zero};
  std::optional<std::uint16_t> speed;
  std::optional<std::uint8_t> acceleration;
  bool mock{false};
};
struct FanConfig {
  std::string name;
  std::string y_axis_name;
  std::string x_axis_name;
  std::size_t channel{};
  std::vector<std::array<double, 2>> calibration;
};
struct HalConfig {
  HardwareBackend backend{HardwareBackend::Real};
  std::string input_key, state_key, zenoh_config_path;
  double rate_hz{}, state_rate_hz{}, feedback_rate_hz{};
  std::chrono::milliseconds watchdog{}, feedback_stale{};
  bool feedback_fault_on_error{true};
  std::string servo_device, fan_device;
  int servo_baud{}, fan_baud{}, io_timeout_ms{};
  std::uint16_t speed{};
  std::uint8_t acceleration{};
  bool zero_calibrated{};
  std::filesystem::path zero_calibration_path;
  std::array<AxisConfig, 6> axes;
  std::array<FanConfig, 3> fans;
};

// Derive the inclusive raw encoder range represented by an axis's configured
// angle range. The tick fields remain runtime state; they are not part of the
// main TOML schema.
void derive_axis_tick_limits(AxisConfig &axis);

double axis_reference_angle(const AxisConfig &axis);
double axis_tick_for_angle(const AxisConfig &axis, double angle);
double axis_angle_for_tick(const AxisConfig &axis, int tick);
int calibration_reference_tick(const AxisConfig &axis, int min_tick, int max_tick);
const char *axis_angle_reference_name(AxisAngleReference reference);

HalConfig parse_hal_config(const Json &root);
void validate_axis_limits(const HalConfig &config);
// Calibration reads the base mapping even when the previous zero file is invalid.
HalConfig load_hal_config(std::filesystem::path path = {}, bool apply_zero_calibration = true);
}
