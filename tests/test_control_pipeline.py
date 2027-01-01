"""Cross-process contract checks. Run inside Docker after colcon build and source."""
from __future__ import annotations

import math
import json
import re
import shutil
import subprocess
import threading
import time
import uuid
import urllib.request
from pathlib import Path

import numpy as np
import pytest
import zenoh
from ament_index_python.packages import get_package_share_path
from fan_robot_idl.interpreter import parse_file
from fan_robot_rl_eval.communication.zenoh_publisher import ZenohFanCommandPublisher

try:
    import tomllib
except ModuleNotFoundError:
    import tomli as tomllib


def _toml_key(key):
    return key if re.fullmatch(r"[A-Za-z0-9_-]+", key) else json.dumps(key)


def _toml_value(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, str):
        return json.dumps(value, ensure_ascii=False)
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("TOML does not accept non-finite test values")
        return repr(value)
    if isinstance(value, list):
        return "[" + ", ".join(_toml_value(item) for item in value) + "]"
    raise TypeError(f"unsupported TOML test value: {type(value).__name__}")


def _toml_lines(mapping, prefix=()):
    lines, nested = [], []
    for key, value in mapping.items():
        if isinstance(value, dict) or (
            isinstance(value, list) and value and all(isinstance(item, dict) for item in value)
        ):
            nested.append((key, value))
        else:
            lines.append(f"{_toml_key(key)} = {_toml_value(value)}")
    for key, value in nested:
        table = ".".join(_toml_key(part) for part in prefix + (key,))
        if isinstance(value, dict):
            lines += ["", f"[{table}]"] + _toml_lines(value, prefix + (key,))
        else:
            for item in value:
                lines += ["", f"[[{table}]]"] + _toml_lines(item, prefix + (key,))
    return lines


def dump_toml(mapping):
    return "\n".join(_toml_lines(mapping)) + "\n"


@pytest.mark.parametrize("backend,hal_args", [("mock", []), ("real", ["--mock"])])
def test_peer_discovery_app_hal_stop_and_restart(tmp_path, backend, hal_args):
    app_exe, hal_exe = shutil.which("fan_robot_app"), shutil.which("fan_robot_hal")
    assert app_exe and hal_exe, "build and source App/HAL before this test"
    suffix = uuid.uuid4().hex
    fan_key, hal_key, state_key = [f"fan_robot/test/{suffix}/{part}" for part in ("fan", "hal", "state")]
    hal_config = tomllib.loads((get_package_share_path("fan_robot_hal") / "config/default.toml").read_text())
    app_config = tomllib.loads((get_package_share_path("fan_robot_app") / "config/default.toml").read_text())
    app_config["zenoh"].update(input_key=fan_key, output_key=hal_key)
    hal_config["zenoh"].update(input_key=hal_key, state_key=state_key)
    hal_config["control"]["state_rate_hz"] = 50
    hal_config["backend"] = backend
    hal_config["zero_calibration_path"] = str(tmp_path / "axes_zero.toml")
    app_path, hal_path = tmp_path / "app.toml", tmp_path / "hal.toml"
    app_path.write_text(dump_toml(app_config))
    hal_path.write_text(dump_toml(hal_config))
    share = get_package_share_path("fan_robot_msg") / "msg"
    hal_schema = parse_file(share / "HalCommand.idl")
    state_schema = parse_file(share / "HalState.idl")
    commands, states = [], []
    lock = threading.Lock()

    def on_command(sample):
        message = hal_schema.decode_msgpack(sample.payload.to_bytes())
        with lock:
            commands.append({
                "enabled": message["enabled"],
                "axis_names": message["axis_names"].to_list(),
                "angles": message["axis_angles_rad"].to_list(),
                "fan_names": message["fan_names"].to_list(),
                "strengths": message["fan_strengths"].to_list(),
            })

    def on_state(sample):
        message = state_schema.decode_msgpack(sample.payload.to_bytes())
        with lock:
            states.append({
                "state": message["state"], "mock": message["mock"],
                "servo_writes": message["servo_write_batches"],
                "strengths": message["fan_strengths"].to_list(),
            })

    config = zenoh.Config()
    config.insert_json5("mode", '"peer"')
    session = zenoh.open(config)
    subscribers = [
        session.declare_subscriber(hal_key, on_command),
        session.declare_subscriber(state_key, on_state),
    ]
    output = (tmp_path / "process.log").open("w")
    processes = []
    publisher = None
    try:
        # Separate processes, no explicit endpoints, hardware never opened.
        app = subprocess.Popen([
            app_exe, "--config", str(hal_path), "--app-config", str(app_path)
        ], cwd="/tmp", stdout=output, stderr=output)
        hal = subprocess.Popen([hal_exe, "--config", str(hal_path), *hal_args], cwd="/tmp", stdout=output, stderr=output)
        processes.extend([app, hal])
        publisher = ZenohFanCommandPublisher(key_expr=fan_key)
        y, x = 0.82, 0.12
        radial, tangent = -math.cos(y) * math.cos(x), -math.sin(x)
        directions = np.array([
            [math.cos(a) * radial - math.sin(a) * tangent,
             math.sin(a) * radial + math.cos(a) * tangent,
             math.sin(y) * math.cos(x)]
            for a in (0, 2 * math.pi / 3, 4 * math.pi / 3)
        ])

        def wait_for(predicate, *, send=False, timeout=8):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                assert all(p.poll() is None for p in processes), (tmp_path / "process.log").read_text()
                if send:
                    publisher.publish([0.2, 0.3, 0.4], directions, enabled=True)
                with lock:
                    if predicate():
                        return
                time.sleep(0.02)
            pytest.fail((tmp_path / "process.log").read_text() + f"\ncommands={commands[-2:]} states={states[-3:]}")

        # RL traffic alone cannot activate hardware while the App is in startup.
        wait_for(lambda: bool(states) and states[-1]["state"] == "READY" and bool(commands) and not commands[-1]["enabled"], send=True)

        # Explicit activation starts preparation; without a perception process it
        # stays in the zero-fan activating phase and never grants RL control.
        urllib.request.urlopen(urllib.request.Request(
            "http://127.0.0.1:8080/api/state",
            data=b'{"state":"active"}',
            headers={"content-type": "application/json"},
            method="POST",
        )).read()
        wait_for(lambda: bool(commands) and commands[-1]["enabled"] and all(v == 0 for v in commands[-1]["strengths"]), send=True)

        # Closing is explicit and immediately removes torque/fan targets.
        urllib.request.urlopen(urllib.request.Request(
            "http://127.0.0.1:8080/api/state",
            data=b'{"state":"closed"}',
            headers={"content-type": "application/json"},
            method="POST",
        )).read()
        wait_for(lambda: bool(commands) and not commands[-1]["enabled"] and states[-1]["state"] == "READY", timeout=3)
        time.sleep(0.15)
        with lock:
            stopped_writes = states[-1]["servo_writes"]
            assert states[-1]["strengths"] == [0, 0, 0]
        time.sleep(0.15)
        with lock:
            assert states[-1]["servo_writes"] == stopped_writes

        with lock:
            assert states[-1]["strengths"] == [0, 0, 0]
    finally:
        if publisher is not None:
            publisher.close()
        for process in processes:
            if process.poll() is None:
                process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=3)
        for subscriber in subscribers:
            subscriber.undeclare()
        session.close()
        output.close()
