#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

#include "fan_robot_perception/types.hpp"

namespace fan_robot_perception {

struct PerceptionControlMessage {
  std::string stream_id;
  std::int64_t sequence{};
  std::int64_t source_time_ns{};
  std::string transition_id;
  bool enabled{};
};

struct PerceptionStateMessage {
  std::string stream_id;
  std::int64_t sequence{};
  std::int64_t source_time_ns{};
  std::string accepted_stream_id;
  std::int64_t accepted_sequence{-1};
  std::string transition_id;
  bool detection_enabled{};
  bool camera_ready{};
  std::string fault;
};

std::vector<std::uint8_t>
serialize_observation(const TrackedObservation &observation);
TrackedObservation deserialize_observation(std::string_view payload);

std::vector<std::uint8_t> serialize_jpeg_publication_request(bool enabled);
bool deserialize_jpeg_publication_request(std::string_view payload);

std::vector<std::uint8_t> serialize_jpeg_publication_state(bool enabled);
bool deserialize_jpeg_publication_state(std::string_view payload);

std::vector<std::uint8_t>
serialize_perception_control(const PerceptionControlMessage &control);
PerceptionControlMessage
deserialize_perception_control(std::string_view payload);
std::vector<std::uint8_t>
serialize_perception_state(const PerceptionStateMessage &state);

} // namespace fan_robot_perception
