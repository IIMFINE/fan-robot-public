#include "fan_robot_perception_debug_tools/zenoh_messages.hpp"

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

namespace fan_robot_perception_debug_tools {
namespace {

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

std::vector<std::uint8_t>
encode_bool_message(const fan_robot_idl_schema_t *schema,
                    std::string_view message_name, std::string_view field_name,
                    bool value) {
  fan_robot_idl_message_t *raw_message = nullptr;
  const auto create_status = fan_robot_idl_message_new(schema, &raw_message);
  if (create_status != FAN_ROBOT_IDL_STATUS_SUCCESS) {
    throw std::runtime_error("failed to create " + std::string(message_name) +
                             " message");
  }
  MessageHandle message(raw_message, &fan_robot_idl_message_free);
  ValueHandle field(fan_robot_idl_value_new_bool(value ? 1 : 0),
                    &fan_robot_idl_value_free);
  if (!field) {
    throw std::runtime_error("failed to allocate field '" +
                             std::string(field_name) + "'");
  }

  fan_robot_idl_error_t *error = nullptr;
  const auto set_status = fan_robot_idl_message_set(
      message.get(), reinterpret_cast<const std::uint8_t *>(field_name.data()),
      field_name.size(), field.get(), &error);
  if (set_status != FAN_ROBOT_IDL_STATUS_SUCCESS) {
    throw std::invalid_argument("invalid field '" + std::string(field_name) +
                                "': " + error_text(error, set_status));
  }

  fan_robot_idl_bytes_t *raw_bytes = nullptr;
  error = nullptr;
  const auto encode_status =
      fan_robot_idl_message_encode_msgpack(message.get(), &raw_bytes, &error);
  if (encode_status != FAN_ROBOT_IDL_STATUS_SUCCESS) {
    throw std::invalid_argument("failed to encode " +
                                std::string(message_name) + ": " +
                                error_text(error, encode_status));
  }
  BytesHandle bytes(raw_bytes, &fan_robot_idl_bytes_free);
  const auto view = fan_robot_idl_bytes_view(bytes.get());
  return std::vector<std::uint8_t>(view.data, view.data + view.len);
}

} // namespace

nlohmann::json deserialize_observation_message(std::string_view payload) {
  const auto message =
      decode_message(observation_schema().get(), payload, "TrackedObservation");
  return {
      {"schema_version", get_u64(message.get(), "schema_version")},
      {"sequence", get_u64(message.get(), "sequence")},
      {"source_time_ns", get_i64(message.get(), "source_time_ns")},
      {"frame_id", get_string(message.get(), "frame_id")},
      {"object_id", get_string(message.get(), "object_id")},
      {"observed", get_bool(message.get(), "observed")},
      {"valid", get_bool(message.get(), "valid")},
      {"orientation_valid", get_bool(message.get(), "orientation_valid")},
      {"measurement_age_ms", get_f64(message.get(), "measurement_age_ms")},
      {"reprojection_error_px",
       get_f64(message.get(), "reprojection_error_px")},
      {"position", get_f64_array(message.get(), "position", 3)},
      {"velocity", get_f64_array(message.get(), "velocity", 3)},
      {"orientation", get_f64_array(message.get(), "orientation", 4)},
      {"covariance", get_f64_array(message.get(), "covariance", 36)},
  };
}

std::vector<std::uint8_t> serialize_jpeg_publication_request(bool enabled) {
  return encode_bool_message(jpeg_request_schema().get(),
                             "JpegPublicationRequest", "enabled", enabled);
}

bool deserialize_jpeg_publication_state(std::string_view payload) {
  const auto message = decode_message(jpeg_state_schema().get(), payload,
                                      "JpegPublicationState");
  return get_bool(message.get(), "jpeg_enabled");
}

} // namespace fan_robot_perception_debug_tools
