#include "fan_robot_app/kinematics.hpp"
#include <cmath>
#include <algorithm>
#include <stdexcept>

namespace fan_robot_app {
Angles inverse_kinematics(const Directions &direction, const AppConfig &config) {
  Angles result{};
  for (std::size_t i = 0; i < 3; ++i) {
    const auto &d = direction[i];
    const double norm = std::hypot(d[0], d[1], d[2]);
    if (!std::isfinite(norm) || std::abs(norm - 1) > 1e-3)
      throw std::invalid_argument("direction must be a finite unit vector");
    const auto &fan = config.fans[i];
    const double c = std::cos(fan.azimuth_rad), s = std::sin(fan.azimuth_rad);
    const double vx = (c * d[0] + s * d[1]) / norm;
    const double vy = (-s * d[0] + c * d[1]) / norm;
    const double vz = d[2] / norm;
    if (std::hypot(vx, vz) < 1e-6) throw std::invalid_argument("singular fan direction");
    const double y = std::remainder(std::atan2(vx, vz) + M_PI / 2, 2 * M_PI);
    const double x = std::atan2(-vy, std::hypot(vx, vz));
    const auto limit = [](double value, const Axis &axis) {
      if (value < axis.min_rad - 1e-6 || value > axis.max_rad + 1e-6)
        throw std::invalid_argument("unreachable axis angle: " + axis.name);
      // Only absorb float32 roundoff at an otherwise reachable boundary.
      return std::clamp(value, axis.min_rad, axis.max_rad);
    };
    result[i] = {limit(y, fan.y), limit(x, fan.x)};
  }
  return result;
}
}
