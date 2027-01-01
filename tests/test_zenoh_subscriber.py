from __future__ import annotations

import numpy as np
import pytest
import zenoh

from fan_robot_rl_eval.communication.zenoh_subscriber import (
    DEFAULT_BALL_POSITION_KEY,
    ZenohBallPositionSubscriber,
    decode_ball_position_sample,
    observation_schema,
    observation_schema_path,
)


class FakeSample:
    def __init__(self, payload: bytes) -> None:
        self.payload = type("Payload", (), {"to_bytes": lambda self: payload})()


def observation_payload(
    position: list[float] | None = None, *, valid: bool = True
) -> bytes:
    message = observation_schema().new_message()
    message["schema_version"] = 2
    message["sequence"] = 1
    message["source_time_ns"] = 123456
    message["frame_id"] = "fan_robot_world"
    message["object_id"] = "ball-01"
    message["observed"] = valid
    message["valid"] = valid
    message["orientation_valid"] = False
    message["measurement_age_ms"] = 3.5 if valid else -1.0
    message["reprojection_error_px"] = 0.4
    message["position"] = position or [0.01, -0.02, 0.18]
    message["velocity"] = [0.0, 0.0, 0.0]
    message["orientation"] = [1.0, 0.0, 0.0, 0.0]
    message["covariance"] = [0.0] * 36
    return message.encode_msgpack()


def test_observation_schema_is_found_through_ament_index() -> None:
    path = observation_schema_path()

    assert path.parts[-3:] == ("fan_robot_msg", "msg", "TrackedObservation.idl")
    assert path.is_file()


def test_decode_ball_position_sample() -> None:
    position = decode_ball_position_sample(observation_payload())

    np.testing.assert_allclose(position, [0.01, -0.02, 0.18])


@pytest.mark.parametrize(
    "payload",
    [b"[]", b'{"position":[0.01,-0.02,0.18]}', observation_payload(valid=False)],
)
def test_decode_ball_position_sample_rejects_invalid_payload(payload: bytes) -> None:
    with pytest.raises((TypeError, ValueError)):
        decode_ball_position_sample(payload)


def test_subscriber_clears_position_on_invalid_frame_and_closes_resources(monkeypatch) -> None:
    calls = []
    callback = None

    class FakeSubscriber:
        def undeclare(self) -> None:
            calls.append(("undeclare",))

    class FakeSession:
        def declare_subscriber(self, key_expr, handler):
            nonlocal callback
            calls.append(("declare", key_expr))
            callback = handler
            return FakeSubscriber()

        def close(self) -> None:
            calls.append(("close",))

    monkeypatch.setattr(zenoh, "open", lambda config: FakeSession())

    with ZenohBallPositionSubscriber() as subscriber:
        assert subscriber.latest_position() is None
        callback(FakeSample(observation_payload()))
        np.testing.assert_allclose(subscriber.latest_position(), [0.01, -0.02, 0.18])
        callback(FakeSample(observation_payload(valid=False)))
        assert subscriber.latest_position() is None

    assert calls == [
        ("declare", DEFAULT_BALL_POSITION_KEY),
        ("undeclare",),
        ("close",),
    ]
