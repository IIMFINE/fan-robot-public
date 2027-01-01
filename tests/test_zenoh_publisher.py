from __future__ import annotations

import numpy as np
import pytest
import zenoh

from fan_robot_rl_eval.communication.zenoh_publisher import (
    DEFAULT_FAN_COMMAND_KEY,
    FAN_COMMAND_ENCODING,
    ZenohFanCommandPublisher,
    fan_command_schema,
    fan_command_schema_path,
    encode_fan_command_sample,
)


def encode(throttle=None, direction=None, **overrides):
    fields = dict(enabled=True, stream_id="test-stream", sequence=9, source_time_ns=123)
    fields.update(overrides)
    return encode_fan_command_sample(
        [0.1, 0.2, 0.3] if throttle is None else throttle,
        np.eye(3) if direction is None else direction,
        **fields,
    )


def test_named_schema_and_wire_contract():
    assert fan_command_schema_path().name == "FanCommand.idl"
    message = fan_command_schema().decode_msgpack(encode())
    assert message["stream_id"] == "test-stream"
    assert message["sequence"] == 9
    assert message["source_time_ns"] == 123
    assert message["enabled"] is True
    assert message["throttle"].to_list() == pytest.approx([0.1, 0.2, 0.3])
    np.testing.assert_allclose(message["direction"].to_list(), np.eye(3))
    for obsolete in ("episode", "step", "sim_time_s", "frame_id", "gimbal_rad"):
        assert not message.has_field(obsolete)


@pytest.mark.parametrize("overrides", [
    {"throttle": [0.1, 0.2]},
    {"throttle": [0.1, 0.2, 1.1]},
    {"direction": np.zeros((3, 2))},
    {"direction": np.ones((3, 3))},
    {"direction": np.full((3, 3), np.nan)},
    {"stream_id": ""},
    {"sequence": -1},
    {"sequence": 1.5},
    {"sequence": 2**63},
    {"source_time_ns": -1},
])
def test_reject_invalid_commands(overrides):
    with pytest.raises(ValueError):
        encode(**overrides)


def test_disabled_directions_may_be_zero():
    message = fan_command_schema().decode_msgpack(
        encode(direction=np.zeros((3, 3)), enabled=False)
    )
    assert message["enabled"] is False


def test_publisher_discovers_peers_sequences_and_stops(monkeypatch):
    calls = []
    configs = []

    class FakePublisher:
        def put(self, payload):
            calls.append(("put", fan_command_schema().decode_msgpack(payload)))

        def undeclare(self):
            calls.append(("undeclare",))

    class FakeSession:
        def declare_publisher(self, key_expr, *, encoding):
            calls.append(("declare", key_expr, encoding))
            return FakePublisher()

        def close(self):
            calls.append(("close",))

    def open_session(config):
        configs.append(config)
        return FakeSession()

    monkeypatch.setattr(zenoh, "open", open_session)
    with ZenohFanCommandPublisher() as publisher:
        publisher.publish([0.1, 0.2, 0.3], np.eye(3), enabled=True)
        stream_id = publisher.stream_id

    assert calls[0] == ("declare", DEFAULT_FAN_COMMAND_KEY, FAN_COMMAND_ENCODING)
    assert calls[1][1]["sequence"] == 0
    assert calls[2][1]["sequence"] == 1
    assert calls[1][1]["stream_id"] == calls[2][1]["stream_id"] == stream_id
    assert calls[2][1]["enabled"] is False
    assert calls[3:] == [("undeclare",), ("close",)]
    assert configs[0].get_json("mode") == '"peer"'
    assert "7007" not in str(configs[0])
    with ZenohFanCommandPublisher() as restarted:
        assert restarted.stream_id != stream_id


def test_declaration_failure_closes_session(monkeypatch):
    calls = []

    class FakeSession:
        def declare_publisher(self, key_expr, *, encoding):
            raise RuntimeError("declaration failed")

        def close(self):
            calls.append("close")

    monkeypatch.setattr(zenoh, "open", lambda config: FakeSession())
    with pytest.raises(RuntimeError, match="declaration failed"):
        ZenohFanCommandPublisher()
    assert calls == ["close"]
