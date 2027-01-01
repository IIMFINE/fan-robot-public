#pragma once
#include "fan_robot_app/types.hpp"
namespace fan_robot_app {
Angles inverse_kinematics(const Directions &direction, const AppConfig &config);
}
