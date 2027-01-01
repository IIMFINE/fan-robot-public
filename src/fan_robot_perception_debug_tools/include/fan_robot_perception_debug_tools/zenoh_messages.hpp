#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

#include <nlohmann/json.hpp>

namespace fan_robot_perception_debug_tools {

nlohmann::json deserialize_observation_message(std::string_view payload);

std::vector<std::uint8_t> serialize_jpeg_publication_request(bool enabled);
bool deserialize_jpeg_publication_state(std::string_view payload);

} // namespace fan_robot_perception_debug_tools
