#include <cstdint>
#include <cstring>

#include <fan_robot_idl/interpreter.h>

int main() {
  static constexpr char source[] = "uint64 sequence\nbool valid\n";
  static constexpr char name[] = "CppSample";

  fan_robot_idl_schema_t *schema = nullptr;
  fan_robot_idl_error_t *error = nullptr;
  const fan_robot_idl_status status = fan_robot_idl_parse_text(
      reinterpret_cast<const std::uint8_t *>(source), std::strlen(source),
      reinterpret_cast<const std::uint8_t *>(name), std::strlen(name), &schema,
      &error);
  if (status != FAN_ROBOT_IDL_STATUS_SUCCESS || schema == nullptr ||
      error != nullptr) {
    fan_robot_idl_error_free(error);
    return 1;
  }

  fan_robot_idl_schema_free(schema);
  return 0;
}
