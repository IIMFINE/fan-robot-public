#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <fan_robot_idl/interpreter.h>

static int slice_equals(fan_robot_idl_byte_slice_t value,
                        const char *expected) {
  const size_t expected_len = strlen(expected);
  return value.len == expected_len &&
         memcmp(value.data, expected, expected_len) == 0;
}

int main(void) {
  static const char source[] =
      "uint64 sequence\n"
      "float32[3][] values\n"
      "bool valid\n";
  static const char name[] = "Sample";

  fan_robot_idl_schema_t *schema = NULL;
  fan_robot_idl_error_t *error = NULL;
  fan_robot_idl_status status = fan_robot_idl_parse_text(
      (const uint8_t *)source, strlen(source), (const uint8_t *)name,
      strlen(name), &schema, &error);

  assert(status == FAN_ROBOT_IDL_STATUS_SUCCESS);
  assert(schema != NULL);
  assert(error == NULL);
  assert(slice_equals(fan_robot_idl_schema_name(schema), "Sample"));
  assert(fan_robot_idl_schema_field_count(schema) == 3);
  assert(slice_equals(fan_robot_idl_schema_field_name(schema, 1), "values"));

  fan_robot_idl_scalar_type scalar = FAN_ROBOT_IDL_SCALAR_TYPE_BOOL;
  assert(fan_robot_idl_schema_field_scalar(schema, 1, &scalar) != 0);
  assert(scalar == FAN_ROBOT_IDL_SCALAR_TYPE_FLOAT32);
  assert(fan_robot_idl_schema_field_dimension_count(schema, 1) == 2);

  uint8_t variable = 0;
  uint32_t extent = 0;
  assert(fan_robot_idl_schema_field_dimension(schema, 1, 0, &variable,
                                              &extent) != 0);
  assert(variable == 0 && extent == 3);
  assert(fan_robot_idl_schema_field_dimension(schema, 1, 1, &variable,
                                              &extent) != 0);
  assert(variable == 1 && extent == 0);

  assert(fan_robot_idl_schema_has_field(schema, (const uint8_t *)"sequence",
                                        strlen("sequence")) != 0);
  fan_robot_idl_message_t *message = NULL;
  assert(fan_robot_idl_message_new(schema, &message) ==
         FAN_ROBOT_IDL_STATUS_SUCCESS);
  assert(message != NULL);
  assert(fan_robot_idl_message_has_field(
             message, (const uint8_t *)"sequence", strlen("sequence")) != 0);
  assert(fan_robot_idl_message_is_set(message, (const uint8_t *)"sequence",
                                      strlen("sequence")) == 0);

  fan_robot_idl_value_t *sequence = fan_robot_idl_value_new_f64(12.8);
  assert(sequence != NULL);
  error = NULL;
  assert(fan_robot_idl_message_set(
             message, (const uint8_t *)"sequence", strlen("sequence"),
             sequence, &error) == FAN_ROBOT_IDL_STATUS_SUCCESS);
  assert(error == NULL);
  fan_robot_idl_value_free(sequence);

  fan_robot_idl_value_t *values = fan_robot_idl_value_new_array();
  assert(values != NULL);
  for (size_t row = 0; row < 3; ++row) {
    fan_robot_idl_value_t *inner = fan_robot_idl_value_new_array();
    assert(inner != NULL);
    for (size_t column = 0; column < row; ++column) {
      fan_robot_idl_value_t *element =
          fan_robot_idl_value_new_i64((int64_t)(row * 10 + column));
      assert(element != NULL);
      assert(fan_robot_idl_value_array_push(inner, element) != 0);
      fan_robot_idl_value_free(element);
    }
    assert(fan_robot_idl_value_array_push(values, inner) != 0);
    fan_robot_idl_value_free(inner);
  }
  error = NULL;
  assert(fan_robot_idl_message_set(message, (const uint8_t *)"values",
                                   strlen("values"), values,
                                   &error) == FAN_ROBOT_IDL_STATUS_SUCCESS);
  assert(error == NULL);
  fan_robot_idl_value_free(values);

  fan_robot_idl_value_t *valid = fan_robot_idl_value_new_i64(-1);
  assert(valid != NULL);
  error = NULL;
  assert(fan_robot_idl_message_set(message, (const uint8_t *)"valid",
                                   strlen("valid"), valid,
                                   &error) == FAN_ROBOT_IDL_STATUS_SUCCESS);
  assert(error == NULL);
  fan_robot_idl_value_free(valid);

  fan_robot_idl_bytes_t *encoded = NULL;
  error = NULL;
  assert(fan_robot_idl_message_encode_msgpack(message, &encoded, &error) ==
         FAN_ROBOT_IDL_STATUS_SUCCESS);
  assert(encoded != NULL && error == NULL);
  fan_robot_idl_byte_slice_t encoded_view = fan_robot_idl_bytes_view(encoded);
  assert(encoded_view.data != NULL && encoded_view.len != 0);

  fan_robot_idl_message_t *decoded = NULL;
  error = NULL;
  assert(fan_robot_idl_message_decode_msgpack(
             schema, encoded_view.data, encoded_view.len, &decoded,
             &error) == FAN_ROBOT_IDL_STATUS_SUCCESS);
  assert(decoded != NULL && error == NULL);

  fan_robot_idl_value_t *decoded_sequence = NULL;
  assert(fan_robot_idl_message_get(
             decoded, (const uint8_t *)"sequence", strlen("sequence"),
             &decoded_sequence, &error) == FAN_ROBOT_IDL_STATUS_SUCCESS);
  fan_robot_idl_value_kind kind = FAN_ROBOT_IDL_VALUE_KIND_BOOL;
  assert(fan_robot_idl_value_get_kind(decoded_sequence, &kind) != 0);
  assert(kind == FAN_ROBOT_IDL_VALUE_KIND_UINT64);
  uint64_t sequence_number = 0;
  assert(fan_robot_idl_value_as_u64(decoded_sequence, &sequence_number) != 0);
  assert(sequence_number == 12);
  fan_robot_idl_value_free(decoded_sequence);

  fan_robot_idl_value_t *decoded_values = NULL;
  assert(fan_robot_idl_message_get(decoded, (const uint8_t *)"values",
                                   strlen("values"), &decoded_values,
                                   &error) == FAN_ROBOT_IDL_STATUS_SUCCESS);
  assert(fan_robot_idl_value_array_len(decoded_values) == 3);
  fan_robot_idl_value_t *second_row =
      fan_robot_idl_value_array_get(decoded_values, 1);
  assert(second_row != NULL);
  assert(fan_robot_idl_value_array_len(second_row) == 1);
  fan_robot_idl_value_t *first_value =
      fan_robot_idl_value_array_get(second_row, 0);
  double number = 0.0;
  assert(first_value != NULL);
  assert(fan_robot_idl_value_as_f64(first_value, &number) != 0);
  assert(number == 10.0);
  fan_robot_idl_value_free(first_value);
  fan_robot_idl_value_free(second_row);
  fan_robot_idl_value_free(decoded_values);

  fan_robot_idl_message_free(decoded);
  fan_robot_idl_bytes_free(encoded);
  fan_robot_idl_message_free(message);
  fan_robot_idl_schema_free(schema);

  static const char invalid[] = "unknown value\n";
  schema = NULL;
  error = NULL;
  status = fan_robot_idl_parse_text(
      (const uint8_t *)invalid, strlen(invalid), (const uint8_t *)name,
      strlen(name), &schema, &error);
  assert(status == FAN_ROBOT_IDL_STATUS_PARSE_ERROR);
  assert(schema == NULL);
  assert(error != NULL);
  assert(fan_robot_idl_error_get_code(error) ==
         FAN_ROBOT_IDL_ERROR_CODE_UNKNOWN_TYPE);
  assert(fan_robot_idl_error_line(error) == 1);
  assert(fan_robot_idl_error_column(error) == 1);
  assert(slice_equals(fan_robot_idl_error_message(error),
                      "unknown type 'unknown'"));
  fan_robot_idl_error_free(error);

  puts("C API tests passed");
  return 0;
}
