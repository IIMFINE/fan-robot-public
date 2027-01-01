"""Zenoh peer publisher for fan strength and world-frame jet directions."""

from __future__ import annotations

import time
import uuid
from functools import lru_cache
from pathlib import Path
from typing import Any

import numpy as np
import zenoh
from ament_index_python.packages import get_package_share_path

from fan_robot_idl.interpreter import parse_file

DEFAULT_FAN_COMMAND_KEY = "fan_robot/rl/fan_command"
FAN_COMMAND_ENCODING = zenoh.Encoding("application/msgpack")


def fan_command_schema_path() -> Path:
    path = get_package_share_path("fan_robot_msg") / "msg/FanCommand.idl"
    if not path.is_file():
        raise FileNotFoundError(f"FanCommand.idl was not found: {path}")
    return path


@lru_cache(maxsize=1)
def fan_command_schema():
    return parse_file(fan_command_schema_path())


def encode_fan_command_sample(
    throttle: Any,
    direction: Any,
    *,
    enabled: bool,
    stream_id: str,
    sequence: int,
    source_time_ns: int,
) -> bytes:
    """Encode a command with the shared IDL; direction uses fan_robot_world."""
    throttle_array = np.asarray(throttle, dtype=np.float64)
    direction_array = np.asarray(direction, dtype=np.float64)
    if throttle_array.shape != (3,):
        raise ValueError("throttle must have shape (3,)")
    if direction_array.shape != (3, 3):
        raise ValueError("direction must have shape (3, 3)")
    if not np.all(np.isfinite(throttle_array)) or np.any(
        (throttle_array < 0.0) | (throttle_array > 1.0)
    ):
        raise ValueError("throttle must contain finite values in [0, 1]")
    if not np.all(np.isfinite(direction_array)):
        raise ValueError("direction must contain only finite values")
    if enabled and not np.all(
        np.abs(np.linalg.norm(direction_array, axis=1) - 1.0) <= 1e-3
    ):
        raise ValueError("enabled directions must be unit vectors")
    if not isinstance(stream_id, str) or not 1 <= len(stream_id) <= 128:
        raise ValueError("stream_id must contain 1..128 characters")
    if any(
        isinstance(value, bool) or not isinstance(value, (int, np.integer))
        or not 0 <= int(value) <= np.iinfo(np.int64).max
        for value in (sequence, source_time_ns)
    ):
        raise ValueError("sequence and source_time_ns must be non-negative int64 values")
    message = fan_command_schema().new_message()
    message["stream_id"] = stream_id
    message["sequence"] = int(sequence)
    message["source_time_ns"] = int(source_time_ns)
    message["enabled"] = bool(enabled)
    message["throttle"] = throttle_array.tolist()
    message["direction"] = direction_array.tolist()
    return message.encode_msgpack()


class ZenohFanCommandPublisher:
    """Own a peer session; each publisher lifetime has a distinct command stream."""

    def __init__(
        self,
        *,
        key_expr: str = DEFAULT_FAN_COMMAND_KEY,
        config_path: str | Path | None = None,
    ) -> None:
        fan_command_schema()
        config = zenoh.Config.from_file(str(config_path)) if config_path else zenoh.Config()
        if config_path is None:
            config.insert_json5("mode", '"peer"')
        self._session = zenoh.open(config)
        try:
            self._publisher = self._session.declare_publisher(
                key_expr, encoding=FAN_COMMAND_ENCODING,
            )
        except Exception:
            self._session.close()
            raise
        self._closed = False
        self._sequence = 0
        self.stream_id = str(uuid.uuid4())
        self.key_expr = key_expr

    def publish(self, throttle: Any, direction: Any, *, enabled: bool) -> None:
        if self._closed:
            raise RuntimeError("cannot publish after the Zenoh publisher is closed")
        self._publisher.put(encode_fan_command_sample(
            throttle, direction, enabled=enabled, stream_id=self.stream_id,
            sequence=self._sequence, source_time_ns=time.monotonic_ns(),
        ))
        self._sequence += 1

    def close(self) -> None:
        if self._closed:
            return
        try:
            # Best effort; the App and HAL watchdogs cover lost shutdown packets.
            self.publish(np.zeros(3), np.zeros((3, 3)), enabled=False)
        finally:
            self._closed = True
            try:
                self._publisher.undeclare()
            finally:
                self._session.close()

    def __enter__(self) -> "ZenohFanCommandPublisher":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
