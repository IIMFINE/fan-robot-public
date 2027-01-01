#include "fan_robot_perception/observation.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <fan_robot_idl/interpreter.h>

namespace fan_robot_perception {
namespace {

constexpr std::uint64_t kObservationSchemaVersion = 2;

using SchemaHandle = std::unique_ptr<fan_robot_idl_schema_t,
                                     decltype(&fan_robot_idl_schema_free)>;
using MessageHandle = std::unique_ptr<fan_robot_idl_message_t,
                                      decltype(&fan_robot_idl_message_free)>;
using ValueHandle =
    std::unique_ptr<fan_robot_idl_value_t, decltype(&fan_robot_idl_value_free)>;
using BytesHandle =
    std::unique_ptr<fan_robot_idl_bytes_t, decltype(&fan_robot_idl_bytes_free)>;
using ErrorHandle =
    std::unique_ptr<fan_robot_idl_error_t, decltype(&fan_robot_idl_error_free)>;

std::string error_text(fan_robot_idl_error_t *error,
                       fan_robot_idl_status status) {
  ErrorHandle owned(error, &fan_robot_idl_error_free);
  if (error == nullptr) {
    return "fan_robot_idl status " + std::to_string(status);
  }
  const auto view = fan_robot_idl_error_message(error);
  return std::string(reinterpret_cast<const char *>(view.data), view.len);
}

SchemaHandle load_schema(std::string_view file_name) {
  const auto path =
      std::filesystem::path(
          ament_index_cpp::get_package_share_directory("fan_robot_msg")) /
      "msg" / file_name;
  if (!std::filesystem::is_regular_file(path)) {
    throw std::runtime_error(std::string(file_name) +
                             " was not found: " + path.string());
  }

  const auto path_string = path.string();
  fan_robot_idl_schema_t *parsed = nullptr;
  fan_robot_idl_error_t *error = nullptr;
  const auto status = fan_robot_idl_parse_file(
      reinterpret_cast<const std::uint8_t *>(path_string.data()),
      path_string.size(), &parsed, &error);
  if (status != FAN_ROBOT_IDL_STATUS_SUCCESS) {
    throw std::runtime_error("failed to load " + path_string + ": " +
                             error_text(error, status));
  }
  return SchemaHandle(parsed, &fan_robot_idl_schema_free);
}

const SchemaHandle &observation_schema() {
  static const SchemaHandle schema = load_schema("TrackedObservation.idl");
  return schema;
}

const SchemaHandle &jpeg_request_schema() {
  static const SchemaHandle schema = load_schema("JpegPublicationRequest.idl");
  return schema;
}

const SchemaHandle &jpeg_state_schema() {
  static const SchemaHandle schema = load_schema("JpegPublicationState.idl");
  return schema;
}

const SchemaHandle &perception_control_schema() {
  static const SchemaHandle schema = load_schema("PerceptionControl.idl");
  return schema;
}

const SchemaHandle &perception_state_schema() {
  static const SchemaHandle schema = load_schema("PerceptionState.idl");
  return schema;
}

MessageHandle new_message(const fan_robot_idl_schema_t *schema,
                          std::string_view name) {
  fan_robot_idl_message_t *message = nullptr;
  const auto status = fan_robot_idl_message_new(schema, &message);
  if (status != FAN_ROBOT_IDL_STATUS_SUCCESS) {
    throw std::runtime_error("failed to create " + std::string(name) +
                             " message: fan_robot_idl status " +
                             std::to_string(status));
  }
  return MessageHandle(message, &fan_robot_idl_message_free);
}

void set_field(fan_robot_idl_message_t *message, std::string_view name,
               const ValueHandle &value) {
  if (!value) {
    throw std::runtime_error("failed to allocate field '" + std::string(name) +
                             "'");
  }
  fan_robot_idl_error_t *error = nullptr;
  const auto status = fan_robot_idl_message_set(
      message, reinterpret_cast<const std::uint8_t *>(name.data()), name.size(),
      value.get(), &error);
  if (status != FAN_ROBOT_IDL_STATUS_SUCCESS) {
    throw std::invalid_argument("invalid field '" + std::string(name) +
                                "': " + error_text(error, status));
  }
}

void set_bool(fan_robot_idl_message_t *message, std::string_view name,
              bool value) {
  set_field(message, name,
            ValueHandle(fan_robot_idl_value_new_bool(value ? 1 : 0),
                        &fan_robot_idl_value_free));
}

void set_i64(fan_robot_idl_message_t *message, std::string_view name,
             std::int64_t value) {
  set_field(message, name,
            ValueHandle(fan_robot_idl_value_new_i64(value),
                        &fan_robot_idl_value_free));
}

void set_u64(fan_robot_idl_message_t *message, std::string_view name,
             std::uint64_t value) {
  set_field(message, name,
            ValueHandle(fan_robot_idl_value_new_u64(value),
                        &fan_robot_idl_value_free));
}

void set_f64(fan_robot_idl_message_t *message, std::string_view name,
             double value) {
  set_field(message, name,
            ValueHandle(fan_robot_idl_value_new_f64(value),
                        &fan_robot_idl_value_free));
}

void set_string(fan_robot_idl_message_t *message, std::string_view name,
                std::string_view value) {
  set_field(
      message, name,
      ValueHandle(fan_robot_idl_value_new_string(
                      reinterpret_cast<const std::uint8_t *>(value.data()),
                      value.size()),
                  &fan_robot_idl_value_free));
}

template <typename ValueAt>
void set_f64_array(fan_robot_idl_message_t *message, std::string_view name,
                   std::size_t size, ValueAt value_at) {
  ValueHandle array(fan_robot_idl_value_new_array(), &fan_robot_idl_value_free);
  if (!array) {
    throw std::runtime_error("failed to allocate field '" + std::string(name) +
                             "'");
  }
  for (std::size_t index = 0; index < size; ++index) {
    ValueHandle value(fan_robot_idl_value_new_f64(value_at(index)),
                      &fan_robot_idl_value_free);
    if (!value ||
        fan_robot_idl_value_array_push(array.get(), value.get()) == 0) {
      throw std::runtime_error("failed to append field '" + std::string(name) +
                               "'");
    }
  }
  set_field(message, name, array);
}

std::vector<std::uint8_t> encode_message(const fan_robot_idl_message_t *message,
                                         std::string_view name) {
  fan_robot_idl_bytes_t *encoded = nullptr;
  fan_robot_idl_error_t *error = nullptr;
  const auto status =
      fan_robot_idl_message_encode_msgpack(message, &encoded, &error);
  if (status != FAN_ROBOT_IDL_STATUS_SUCCESS) {
    throw std::invalid_argument("failed to encode " + std::string(name) + ": " +
                                error_text(error, status));
  }
  BytesHandle bytes(encoded, &fan_robot_idl_bytes_free);
  const auto view = fan_robot_idl_bytes_view(bytes.get());
  return std::vector<std::uint8_t>(view.data, view.data + view.len);
}

MessageHandle decode_message(const fan_robot_idl_schema_t *schema,
                             std::string_view payload, std::string_view name) {
  fan_robot_idl_message_t *decoded = nullptr;
  fan_robot_idl_error_t *error = nullptr;
  const auto status = fan_robot_idl_message_decode_msgpack(
      schema, reinterpret_cast<const std::uint8_t *>(payload.data()),
      payload.size(), &decoded, &error);
  if (status != FAN_ROBOT_IDL_STATUS_SUCCESS) {
    throw std::invalid_argument("invalid " + std::string(name) +
                                " MessagePack: " + error_text(error, status));
  }
  return MessageHandle(decoded, &fan_robot_idl_message_free);
}

ValueHandle get_field(const fan_robot_idl_message_t *message,
                      std::string_view name) {
  fan_robot_idl_value_t *value = nullptr;
  fan_robot_idl_error_t *error = nullptr;
  const auto status = fan_robot_idl_message_get(
      message, reinterpret_cast<const std::uint8_t *>(name.data()), name.size(),
      &value, &error);
  if (status != FAN_ROBOT_IDL_STATUS_SUCCESS) {
    throw std::invalid_argument("invalid field '" + std::string(name) +
                                "': " + error_text(error, status));
  }
  return ValueHandle(value, &fan_robot_idl_value_free);
}

bool get_bool(const fan_robot_idl_message_t *message, std::string_view name) {
  const auto value = get_field(message, name);
  std::uint8_t result = 0;
  if (fan_robot_idl_value_as_bool(value.get(), &result) == 0) {
    throw std::invalid_argument(std::string(name) + " must be boolean");
  }
  return result != 0;
}

std::int64_t get_i64(const fan_robot_idl_message_t *message,
                     std::string_view name) {
  const auto value = get_field(message, name);
  std::int64_t result = 0;
  if (fan_robot_idl_value_as_i64(value.get(), &result) == 0) {
    throw std::invalid_argument(std::string(name) + " must be an integer");
  }
  return result;
}

std::uint64_t get_u64(const fan_robot_idl_message_t *message,
                      std::string_view name) {
  const auto value = get_field(message, name);
  std::uint64_t result = 0;
  if (fan_robot_idl_value_as_u64(value.get(), &result) == 0) {
    throw std::invalid_argument(std::string(name) +
                                " must be a non-negative integer");
  }
  return result;
}

double get_f64(const fan_robot_idl_message_t *message, std::string_view name) {
  const auto value = get_field(message, name);
  double result = 0.0;
  if (fan_robot_idl_value_as_f64(value.get(), &result) == 0) {
    throw std::invalid_argument(std::string(name) + " must be numeric");
  }
  return result;
}

std::string get_string(const fan_robot_idl_message_t *message,
                       std::string_view name) {
  const auto value = get_field(message, name);
  const auto view = fan_robot_idl_value_bytes_view(value.get());
  if (view.len == 0) {
    return {};
  }
  if (view.data == nullptr) {
    throw std::invalid_argument(std::string(name) + " must be a string");
  }
  return std::string(reinterpret_cast<const char *>(view.data), view.len);
}

std::vector<double> get_f64_array(const fan_robot_idl_message_t *message,
                                  std::string_view name,
                                  std::size_t expected_size) {
  const auto array = get_field(message, name);
  if (fan_robot_idl_value_array_len(array.get()) != expected_size) {
    throw std::invalid_argument(std::string(name) + " must contain " +
                                std::to_string(expected_size) + " values");
  }
  std::vector<double> result;
  result.reserve(expected_size);
  for (std::size_t index = 0; index < expected_size; ++index) {
    ValueHandle value(fan_robot_idl_value_array_get(array.get(), index),
                      &fan_robot_idl_value_free);
    double number = 0.0;
    if (!value || fan_robot_idl_value_as_f64(value.get(), &number) == 0) {
      throw std::invalid_argument(std::string(name) + " contains a non-number");
    }
    result.push_back(number);
  }
  return result;
}

void validate_observation(const TrackedObservation &observation) {
  if (observation.orientation_valid && !observation.valid) {
    throw std::invalid_argument(
        "orientation cannot be valid when observation is invalid");
  }
  if (!observation.orientation_valid) {
    return;
  }

  double squared_norm = 0.0;
  for (int index = 0; index < 4; ++index) {
    if (!std::isfinite(observation.orientation_wxyz[index])) {
      throw std::invalid_argument("orientation contains non-finite values");
    }
    squared_norm += observation.orientation_wxyz[index] *
                    observation.orientation_wxyz[index];
  }
  if (std::abs(squared_norm - 1.0) > 1e-5) {
    throw std::invalid_argument("orientation quaternion must be normalized");
  }
}

} // namespace

std::vector<std::uint8_t>
serialize_observation(const TrackedObservation &observation) {
  validate_observation(observation);
  auto message = new_message(observation_schema().get(), "TrackedObservation");
  set_u64(message.get(), "schema_version", kObservationSchemaVersion);
  set_u64(message.get(), "sequence", observation.sequence);
  set_i64(message.get(), "source_time_ns", observation.source_time_ns);
  set_string(message.get(), "frame_id", observation.frame_id);
  set_string(message.get(), "object_id", observation.object_id);
  set_bool(message.get(), "observed", observation.observed);
  set_bool(message.get(), "valid", observation.valid);
  set_bool(message.get(), "orientation_valid", observation.orientation_valid);
  set_f64(message.get(), "measurement_age_ms", observation.measurement_age_ms);
  set_f64(message.get(), "reprojection_error_px",
          observation.reprojection_error_px);
  set_f64_array(message.get(), "position", 3, [&](std::size_t index) {
    return observation.position_m[static_cast<int>(index)];
  });
  set_f64_array(message.get(), "velocity", 3, [&](std::size_t index) {
    return observation.velocity_mps[static_cast<int>(index)];
  });
  set_f64_array(message.get(), "orientation", 4, [&](std::size_t index) {
    return observation.orientation_wxyz[static_cast<int>(index)];
  });
  set_f64_array(message.get(), "covariance", 36, [&](std::size_t index) {
    return observation.covariance(static_cast<int>(index / 6),
                                  static_cast<int>(index % 6));
  });
  return encode_message(message.get(), "TrackedObservation");
}

TrackedObservation deserialize_observation(std::string_view payload) {
  const auto message =
      decode_message(observation_schema().get(), payload, "TrackedObservation");
  if (get_u64(message.get(), "schema_version") != kObservationSchemaVersion) {
    throw std::invalid_argument("unsupported observation schema_version");
  }

  TrackedObservation observation;
  observation.sequence = get_u64(message.get(), "sequence");
  observation.source_time_ns = get_i64(message.get(), "source_time_ns");
  observation.frame_id = get_string(message.get(), "frame_id");
  observation.object_id = get_string(message.get(), "object_id");
  observation.observed = get_bool(message.get(), "observed");
  observation.valid = get_bool(message.get(), "valid");
  observation.orientation_valid = get_bool(message.get(), "orientation_valid");
  observation.measurement_age_ms = get_f64(message.get(), "measurement_age_ms");
  observation.reprojection_error_px =
      get_f64(message.get(), "reprojection_error_px");

  const auto position = get_f64_array(message.get(), "position", 3);
  const auto velocity = get_f64_array(message.get(), "velocity", 3);
  const auto orientation = get_f64_array(message.get(), "orientation", 4);
  const auto covariance = get_f64_array(message.get(), "covariance", 36);
  for (int axis = 0; axis < 3; ++axis) {
    observation.position_m[axis] = position[static_cast<std::size_t>(axis)];
    observation.velocity_mps[axis] = velocity[static_cast<std::size_t>(axis)];
  }
  for (int index = 0; index < 4; ++index) {
    observation.orientation_wxyz[index] =
        orientation[static_cast<std::size_t>(index)];
  }
  for (int row = 0; row < 6; ++row) {
    for (int column = 0; column < 6; ++column) {
      observation.covariance(row, column) =
          covariance[static_cast<std::size_t>(row * 6 + column)];
    }
  }
  validate_observation(observation);
  return observation;
}

std::vector<std::uint8_t> serialize_jpeg_publication_request(bool enabled) {
  auto message =
      new_message(jpeg_request_schema().get(), "JpegPublicationRequest");
  set_bool(message.get(), "enabled", enabled);
  return encode_message(message.get(), "JpegPublicationRequest");
}

bool deserialize_jpeg_publication_request(std::string_view payload) {
  const auto message = decode_message(jpeg_request_schema().get(), payload,
                                      "JpegPublicationRequest");
  return get_bool(message.get(), "enabled");
}

std::vector<std::uint8_t> serialize_jpeg_publication_state(bool enabled) {
  auto message = new_message(jpeg_state_schema().get(), "JpegPublicationState");
  set_bool(message.get(), "jpeg_enabled", enabled);
  return encode_message(message.get(), "JpegPublicationState");
}

bool deserialize_jpeg_publication_state(std::string_view payload) {
  const auto message = decode_message(jpeg_state_schema().get(), payload,
                                      "JpegPublicationState");
  return get_bool(message.get(), "jpeg_enabled");
}

std::vector<std::uint8_t>
serialize_perception_control(const PerceptionControlMessage &control) {
  auto message = new_message(perception_control_schema().get(), "PerceptionControl");
  set_string(message.get(), "stream_id", control.stream_id);
  set_i64(message.get(), "sequence", control.sequence);
  set_i64(message.get(), "source_time_ns", control.source_time_ns);
  set_string(message.get(), "transition_id", control.transition_id);
  set_bool(message.get(), "enabled", control.enabled);
  return encode_message(message.get(), "PerceptionControl");
}

PerceptionControlMessage deserialize_perception_control(std::string_view payload) {
  const auto message = decode_message(perception_control_schema().get(), payload,
                                      "PerceptionControl");
  PerceptionControlMessage control;
  control.stream_id = get_string(message.get(), "stream_id");
  control.sequence = get_i64(message.get(), "sequence");
  control.source_time_ns = get_i64(message.get(), "source_time_ns");
  control.transition_id = get_string(message.get(), "transition_id");
  control.enabled = get_bool(message.get(), "enabled");
  if (control.stream_id.empty() || control.sequence < 0 || control.source_time_ns < 0)
    throw std::invalid_argument("invalid PerceptionControl envelope");
  return control;
}

std::vector<std::uint8_t>
serialize_perception_state(const PerceptionStateMessage &state) {
  auto message = new_message(perception_state_schema().get(), "PerceptionState");
  set_string(message.get(), "stream_id", state.stream_id);
  set_i64(message.get(), "sequence", state.sequence);
  set_i64(message.get(), "source_time_ns", state.source_time_ns);
  set_string(message.get(), "accepted_stream_id", state.accepted_stream_id);
  set_i64(message.get(), "accepted_sequence", state.accepted_sequence);
  set_string(message.get(), "transition_id", state.transition_id);
  set_bool(message.get(), "detection_enabled", state.detection_enabled);
  set_bool(message.get(), "camera_ready", state.camera_ready);
  set_string(message.get(), "fault", state.fault);
  return encode_message(message.get(), "PerceptionState");
}

} // namespace fan_robot_perception
