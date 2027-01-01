# fan_robot_idl_interpreter

Rust parser with a cbindgen-generated C API and a PyO3 `abi3-py310` Python
extension for the lightweight `fan_robot_idl` format.

## Build in an ament workspace

The build requires Rust 1.85 or newer, Cargo, CMake, and Python 3.10 or newer.
Cargo downloads the pinned cbindgen and PyO3 dependencies on the first build.

```bash
colcon build --packages-select fan_robot_idl_interpreter
source install/setup.bash
```

## Python

The same `interpreter.abi3.so` can be imported by GIL-enabled CPython 3.10,
3.11, and 3.12 on the same platform:

```python
from fan_robot_idl.interpreter import parse_file

schema = parse_file("Sample.idl")
message = schema.new_message()

assert message.has_field("sequence")
assert not message.is_set("sequence")

message["sequence"] = 12
message["values"] = [1.0, 2.0, 3.0]
message["valid"] = True
payload = message.encode_msgpack()

decoded = schema.decode_msgpack(payload)
decoded["values"][0] = 4.0
```

`DynamicMessage` provides mapping-style field access. `DynamicArray` provides
indexed access, assignment, `append`, and deletion; array mutations update the
owning message immediately. Fixed dimensions reject length-changing operations,
while each `[]` dimension may have an independent length.

Numeric input is converted to the declared IDL type using C-style casts. A
floating-point value assigned to an integer is truncated, narrow integers are
truncated to their target width, and zero/nonzero values convert to `bool`.
Non-finite floating-point values are rejected.

MessagePack maps are decoded against the schema. Unknown fields are discarded,
duplicate field names are rejected, and encoding fails until every declared
field has a value.

## C and C++

The installed C/C++ compatible header is generated from the Rust `extern "C"`
declarations:

```c
#include <fan_robot_idl/interpreter.h>

fan_robot_idl_schema_t *schema = NULL;
fan_robot_idl_error_t *error = NULL;
fan_robot_idl_status status = fan_robot_idl_parse_file(
    (const uint8_t *)path, strlen(path), &schema, &error);

fan_robot_idl_message_t *message = NULL;
fan_robot_idl_message_new(schema, &message);

fan_robot_idl_value_t *sequence = fan_robot_idl_value_new_u64(12);
fan_robot_idl_message_set(
    message, (const uint8_t *)"sequence", strlen("sequence"), sequence, &error);
fan_robot_idl_value_free(sequence);

fan_robot_idl_bytes_t *payload = NULL;
fan_robot_idl_message_encode_msgpack(message, &payload, &error);
fan_robot_idl_byte_slice_t view = fan_robot_idl_bytes_view(payload);
```

An ament consumer should depend on `fan_robot_idl_interpreter` and link with
`fan_robot_idl_interpreter`. Schema, message, value, encoded-byte, and error
handles have matching `_free()` functions. `fan_robot_idl_message_set()` copies
the input value. `fan_robot_idl_message_get()` and
`fan_robot_idl_value_array_get()` return new owned value handles.
