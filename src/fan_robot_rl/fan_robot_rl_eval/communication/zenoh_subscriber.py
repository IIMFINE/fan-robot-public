"""Independent Zenoh subscriber for externally observed ball positions."""

from __future__ import annotations

import logging
import threading
import time
from functools import lru_cache
from pathlib import Path
from typing import Any

import numpy as np
import zenoh
from ament_index_python.packages import get_package_share_path
from fan_robot_idl.interpreter import parse_file

DEFAULT_BALL_POSITION_KEY = "fan_robot/rl/eval/ball_position"
DEFAULT_ROBOT_STATE_KEY = "fan_robot/app/state"
LOGGER = logging.getLogger(__name__)


def observation_schema_path() -> Path:
    """Locate TrackedObservation.idl through the ament resource index."""
    path = get_package_share_path("fan_robot_msg") / "msg/TrackedObservation.idl"
    if not path.is_file():
        raise FileNotFoundError(f"TrackedObservation.idl was not found: {path}")
    return path


@lru_cache(maxsize=1)
def observation_schema():
    return parse_file(observation_schema_path())


def decode_ball_position_sample(payload: bytes) -> np.ndarray:
    """Decode a world-frame ball position from a MessagePack Zenoh payload."""
    message = observation_schema().decode_msgpack(payload)
    if not message["valid"]:
        raise ValueError("ball position observation is invalid")

    position = np.asarray(message["position"].to_list(), dtype=np.float32)
    if position.shape != (3,):
        raise ValueError(f"position must have shape (3,), got {position.shape}")
    if not np.all(np.isfinite(position)):
        raise ValueError("position must contain only finite values")
    return position


class ZenohBallPositionSubscriber:
    """Cache the latest valid world-frame ball position received over Zenoh."""

    def __init__(
        self,
        *,
        key_expr: str = DEFAULT_BALL_POSITION_KEY,
        config_path: str | Path | None = None,
        timeout_ms: int = 300,
    ) -> None:
        self._lock = threading.Lock()
        self._latest_position: np.ndarray | None = None
        self._closed = False
        self._timeout_s = timeout_ms / 1000.0
        self._last_received = 0.0
        self.key_expr = key_expr

        config = zenoh.Config.from_file(str(config_path)) if config_path else zenoh.Config()
        self._session = zenoh.open(config)
        try:
            self._subscriber = self._session.declare_subscriber(key_expr, self._on_sample)
        except Exception:
            self._session.close()
            raise

    def _on_sample(self, sample: Any) -> None:
        if self._closed:
            return
        try:
            position = decode_ball_position_sample(sample.payload.to_bytes())
        except (AttributeError, TypeError, ValueError):
            LOGGER.warning("ignoring invalid ball position sample on %s", self.key_expr)
            with self._lock:
                self._latest_position = None
                self._last_received = 0.0
            return

        with self._lock:
            self._latest_position = position
            self._last_received = time.monotonic()

    def latest_position(self) -> np.ndarray | None:
        """Return a copy of the latest valid position, or ``None`` before any sample."""
        with self._lock:
            if (
                self._latest_position is None
                or time.monotonic() - self._last_received >= self._timeout_s
            ):
                self._latest_position = None
                return None
            return self._latest_position.copy()

    def clear(self) -> None:
        with self._lock:
            self._latest_position = None
            self._last_received = 0.0

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._subscriber.undeclare()
        finally:
            self._session.close()

    def __enter__(self) -> "ZenohBallPositionSubscriber":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()


@lru_cache(maxsize=1)
def robot_state_schema():
    path = get_package_share_path("fan_robot_msg") / "msg/RobotState.idl"
    if not path.is_file():
        raise FileNotFoundError(f"RobotState.idl was not found: {path}")
    return parse_file(path)


def decode_robot_state_sample(payload: bytes) -> dict[str, Any]:
    message = robot_state_schema().decode_msgpack(payload)
    return {
        "stream_id": str(message["stream_id"]),
        "sequence": int(message["sequence"]),
        "source_time_ns": int(message["source_time_ns"]),
        "requested_state": str(message["requested_state"]),
        "state": str(message["state"]),
        "phase": str(message["phase"]),
        "transition_id": str(message["transition_id"]),
        "reason": str(message["reason"]),
        "rl_enabled": bool(message["rl_enabled"]),
    }


class ZenohRobotStateSubscriber:
    """Cache App lifecycle state and clear it when the publisher goes stale."""

    def __init__(
        self,
        *,
        key_expr: str = DEFAULT_ROBOT_STATE_KEY,
        config_path: str | Path | None = None,
        timeout_ms: int = 300,
    ) -> None:
        self._lock = threading.Lock()
        self._latest: dict[str, Any] | None = None
        self._last_received = 0.0
        self._timeout_s = timeout_ms / 1000.0
        self._closed = False
        self.key_expr = key_expr
        config = zenoh.Config.from_file(str(config_path)) if config_path else zenoh.Config()
        self._session = zenoh.open(config)
        try:
            self._subscriber = self._session.declare_subscriber(key_expr, self._on_sample)
        except Exception:
            self._session.close()
            raise

    def _on_sample(self, sample: Any) -> None:
        if self._closed:
            return
        try:
            state = decode_robot_state_sample(sample.payload.to_bytes())
        except (AttributeError, TypeError, ValueError):
            with self._lock:
                self._latest = None
                self._last_received = 0.0
            return
        with self._lock:
            if self._latest is not None and state["stream_id"] == self._latest["stream_id"] and \
                    state["sequence"] <= self._latest["sequence"]:
                return
            self._latest = state
            self._last_received = time.monotonic()

    def latest_state(self) -> dict[str, Any] | None:
        with self._lock:
            if self._latest is None or time.monotonic() - self._last_received >= self._timeout_s:
                self._latest = None
                return None
            return dict(self._latest)

    def clear(self) -> None:
        with self._lock:
            self._latest = None
            self._last_received = 0.0

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._subscriber.undeclare()
        finally:
            self._session.close()

    def __enter__(self) -> "ZenohRobotStateSubscriber":
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()
