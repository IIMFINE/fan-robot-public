from pathlib import Path

import pytest

from fan_robot_idl.interpreter import (
    DynamicArray,
    IdlParseError,
    IdlValueError,
    ScalarType,
    parse_file,
    parse_text,
)


def test_parse_text() -> None:
    schema = parse_text(
        "uint64 sequence\nfloat32[3][] values\nbool valid\n",
        message_name="Sample",
    )

    assert schema.name == "Sample"
    assert [field.name for field in schema.fields] == ["sequence", "values", "valid"]
    assert schema.fields[1].type.scalar == ScalarType.FLOAT32
    assert schema.fields[1].type.dimensions == [3, None]


def test_parse_file(tmp_path: Path) -> None:
    path = tmp_path / "Telemetry.idl"
    path.write_text("float64 timestamp\nbytes payload\n", encoding="utf-8")

    schema = parse_file(path)

    assert schema.name == "Telemetry"
    assert len(schema.fields) == 2


def test_structured_error() -> None:
    with pytest.raises(IdlParseError) as captured:
        parse_text("unknown value\n", message_name="Broken")

    assert captured.value.code == "unknown_type"
    assert captured.value.source_name == "Broken"
    assert captured.value.line == 1
    assert captured.value.column == 1


def test_dynamic_message_build_encode_and_decode() -> None:
    schema = parse_text(
        "uint8 small\nint32 count\nfloat32[2][] samples\nbool active\nstring label\n",
        message_name="Dynamic",
    )
    message = schema.new_message()

    assert schema.has_field("small")
    assert message.has_field("small")
    assert not message.is_set("small")
    assert "small" not in message

    message["small"] = 300
    message["count"] = 12.8
    message["samples"] = [[], [1, 2.5]]
    message["active"] = -1
    message["label"] = "robot"

    assert message["small"] == 44
    assert message["count"] == 12
    assert message["active"] is True
    assert message.is_set("small")
    assert "small" in message
    assert message.keys() == ["small", "count", "samples", "active", "label"]

    samples = message["samples"]
    assert isinstance(samples, DynamicArray)
    samples[0].append(3)
    samples[1][0] = 4.25
    assert samples.to_list() == [[3.0], [4.25, 2.5]]

    with pytest.raises(IdlValueError):
        samples.append([])

    payload = message.encode_msgpack()
    decoded = schema.decode_msgpack(payload)
    assert decoded["small"] == 44
    assert decoded["samples"].to_list() == [[3.0], [4.25, 2.5]]


def test_dynamic_message_discards_unknown_fields() -> None:
    schema = parse_text("uint64 sequence\n", message_name="Known")
    payload = b"\x82\xa8sequence\x07\xa6future\x63"

    message = schema.decode_msgpack(payload)

    assert message["sequence"] == 7
    assert not message.has_field("future")
    assert message.keys() == ["sequence"]
    assert message.encode_msgpack() == b"\x81\xa8sequence\x07"


def test_dynamic_message_rejects_encoding_unset_fields() -> None:
    schema = parse_text("uint64 sequence\nbool valid\n", message_name="Incomplete")
    message = schema.new_message()
    message["sequence"] = 1

    with pytest.raises(IdlValueError) as captured:
        message.encode_msgpack()

    assert captured.value.code == "field_unset"
