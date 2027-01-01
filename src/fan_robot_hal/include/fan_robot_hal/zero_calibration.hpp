#pragma once
#include <functional>
#include "fan_robot_hal/devices.hpp"

namespace fan_robot_hal {

// Validate the complete name/ID mapping before replacing any zeros.
// A mock file can supply ticks but never marks the hardware calibrated.
void apply_zero_calibration(HalConfig &config, const Json &calibration);

// Called before sampling each real axis's two mechanical stops (first, then second).
// The caller positions and holds that axis, or throws to cancel without saving.
using PositionAtEndpoint = std::function<void(const AxisConfig &, bool second)>;

// The bus must be open in ZeroCalibration mode, with torque disabled.
// Each endpoint requires ten distinct, fresh feedback frames within three ticks.
// Mock axes use the configured tick bounds as simulated endpoints.
Json capture_zero_calibration(const HalConfig &config, ServoBus &servos, bool mock,
                              const PositionAtEndpoint &position_at_endpoint);
void save_zero_calibration(const std::filesystem::path &path, const Json &calibration);

}
