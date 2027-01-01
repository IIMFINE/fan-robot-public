#pragma once
#include "fan_robot_app/types.hpp"
namespace fan_robot_app {
AppConfig load_app_config(std::filesystem::path hal_path = {},
                          std::filesystem::path app_path = {});
AppConfig parse_app_config(const Json &root);
}
