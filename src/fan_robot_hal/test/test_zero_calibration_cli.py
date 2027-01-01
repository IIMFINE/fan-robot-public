"""Exercise the real calibration executable and SDK against synthetic serial ports only."""

import os
import json
import math
from pathlib import Path
import re
import select
import subprocess
import sys
import tempfile
import threading
import time
import unittest

try:
    import tomllib
except ModuleNotFoundError:
    import tomli as tomllib


CALIBRATOR, HAL, DEFAULT_CONFIG = sys.argv[1:4]
del sys.argv[1:4]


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


class ServoEmulator:
    def __init__(self, failure=None):
        self.master, self.slave = os.openpty()
        self.path = os.ttyname(self.slave)
        self.failure = failure
        self.stop = threading.Event()
        self.packets = []
        self.errors = []
        self.torque = {motor: 1 for motor in range(1, 7)}
        self.reads = {motor: 0 for motor in range(1, 7)}
        self.positions = {motor: 2048 + motor * 20 for motor in range(1, 7)}
        self.endpoint = None
        self.failure_injected = False
        self.thread = threading.Thread(target=self.serve)

    def position_at_endpoint(self, motor, second):
        # Every real axis must have acknowledged torque-off before any prompt.
        real_ids = {packet[2] for packet in self.packets if packet[4] == 1}
        confirmed_ids = {packet[2] for packet in self.packets
                         if packet[4:7] == b"\x02\x28\x01"}
        assert real_ids <= confirmed_ids
        assert all(self.torque[axis] == 0 for axis in real_ids)
        self.endpoint = (motor, second)
        # Alternate the order to verify raw ticks are sorted regardless of direction.
        offset = 1000 if second != (motor % 2 == 0) else -1000
        if self.failure == "same_stop":
            offset = 0
        self.positions[motor] = 2048 + motor * 20 + offset
        if self.failure == "wrap":
            self.positions[motor] = 80 if second else 4000

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, *_):
        self.stop.set()
        self.thread.join(timeout=2)
        os.close(self.master)
        os.close(self.slave)
        assert not self.thread.is_alive()
        assert not self.errors, self.errors
        # No position, EEPROM, mode, or torque-enable writes are permitted.
        assert all(p[4] in (1, 2) or (p[4] == 3 and p[5:-1] == b"\x28\x00")
                   for p in self.packets), self.packets

    def serve(self):
        pending = bytearray()
        try:
            while not self.stop.is_set():
                if not select.select([self.master], [], [], 0.02)[0]:
                    continue
                pending.extend(os.read(self.master, 256))
                while len(pending) >= 4 and len(pending) >= pending[3] + 4:
                    size = pending[3] + 4
                    packet = bytes(pending[:size])
                    del pending[:size]
                    assert packet[:2] == b"\xff\xff" and sum(packet[2:]) % 256 == 255
                    self.packets.append(packet)
                    motor, instruction = packet[2], packet[4]
                    assert motor in self.torque
                    data, error = [], 0
                    if instruction == 1:
                        pass  # Ping.
                    elif instruction == 3:
                        assert packet[5:-1] == b"\x28\x00"
                        if self.failure != "torque_stuck":
                            self.torque[motor] = 0
                    elif instruction == 2:
                        address, count = packet[5:7]
                        if address == 33 and count == 1:
                            data = [1 if self.failure == "wrong_mode" else 0]
                        elif address == 40 and count == 1:
                            data = [self.torque[motor]]
                        else:
                            assert address == 56 and count == 15
                            self.reads[motor] += 1
                            if self.failure == "timeout" and self.reads[motor] > 2:
                                continue
                            tick = self.positions[motor]
                            if self.failure == "moving" and self.endpoint and motor == 1:
                                tick += (self.reads[motor] % 2) * 10
                            if (self.failure == "unheld_axes_move" and self.endpoint
                                    and motor != self.endpoint[0]):
                                tick += (self.reads[motor] % 2) * 10
                            if self.failure == "second_timeout" and self.endpoint == (1, True):
                                continue
                            if self.failure == "invalid_position":
                                tick = 4096
                            # Fail an already captured axis exactly once while the
                            # last axis is being captured. A later good frame must
                            # not hide any of these errors from calibration.
                            if (self.failure in ("transient_timeout", "transient_error",
                                                 "transient_invalid_position")
                                    and self.endpoint == (6, True) and motor == 1
                                    and not self.failure_injected):
                                self.failure_injected = True
                                if self.failure == "transient_timeout":
                                    continue
                                if self.failure == "transient_error":
                                    error = 8
                                if self.failure == "transient_invalid_position":
                                    tick = 4096
                            data = [tick & 255, tick >> 8] + [0] * 13
                    else:
                        raise AssertionError(f"unexpected instruction {instruction}")
                    response = [motor, len(data) + 2, error, *data]
                    response.append(~sum(response) & 255)
                    os.write(self.master, bytes([255, 255, *response]))
        except Exception as error:
            self.errors.append(error)


class CalibrationCliTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="fan-robot-zero-cli-")
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.config_path = self.directory / "hal.toml"
        self.zero_path = self.directory / "calibration/axes_zero.toml"
        self.config = tomllib.loads(Path(DEFAULT_CONFIG).read_text())
        self.config["backend"] = "real"
        self.config["zero_calibration_path"] = "calibration/axes_zero.toml"
        self.config["sts3215"]["device"] = str(self.directory / "no-real-servo")
        self.config["sts3215"]["io_timeout_ms"] = 20
        self.config["esp32"]["device"] = str(self.directory / "no-real-fan")
        self.config["control"].update(rate_hz=500, feedback_rate_hz=500)
        for axis in self.config["axes"]:
            axis.update(min_angle_rad=-0.3, max_angle_rad=0.3)
        # Exercise a reversed X-axis installation; the Y min-angle reference
        # intentionally assumes the encoder's minimum tick is the lower angle.
        self.config["axes"][1]["direction"] = -1

    def run_calibration(self, emulator=None, *, mock=False, input_text=None):
        if emulator:
            self.config["sts3215"]["device"] = emulator.path
        self.config_path.write_text(dump_toml(self.config))
        args = [CALIBRATOR, "--config", str(self.config_path), *(["--mock"] if mock else [])]
        if emulator is None:
            return subprocess.run(args, input=input_text or "", text=True, capture_output=True,
                                  cwd="/tmp", timeout=10)
        replies = iter((input_text if input_text is not None else "\n" * 13).splitlines(True))
        prompt = b"Press Enter to continue, or type anything to cancel: "
        output, pending = bytearray(), bytearray()
        with subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              stderr=subprocess.PIPE, cwd="/tmp") as process:
            try:
                deadline = time.monotonic() + 30
                while True:
                    if time.monotonic() > deadline:
                        raise AssertionError("calibration CLI timed out: " + output.decode())
                    if not select.select([process.stdout], [], [], 0.05)[0]:
                        continue
                    chunk = os.read(process.stdout.fileno(), 4096)
                    if not chunk:
                        break
                    output.extend(chunk)
                    pending.extend(chunk)
                    while prompt in pending:
                        end = pending.index(prompt) + len(prompt)
                        message = bytes(pending[:end])
                        del pending[:end]
                        match = re.search(rb"\(ID (\d+)\): rotate manually to the (FIRST|SECOND)", message)
                        if match:
                            emulator.position_at_endpoint(int(match[1]), match[2] == b"SECOND")
                        reply = next(replies, None)
                        if reply is None:
                            process.stdin.close()
                        else:
                            process.stdin.write(reply.encode())
                            process.stdin.flush()
                process.wait(timeout=2)
                return subprocess.CompletedProcess(args, process.returncode, output.decode(),
                                                   process.stderr.read().decode())
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()

    def run_hal(self, *args):
        return subprocess.run([HAL, "--config", str(self.config_path), *args],
                              text=True, capture_output=True, cwd="/tmp", timeout=5)

    def save_previous(self):
        self.zero_path.parent.mkdir(exist_ok=True)
        self.zero_path.write_text(dump_toml({
            "schema_version": 1, "mock": False,
            "axes": [{"name": axis["name"], "motor_id": axis["motor_id"], "zero_tick": 2048}
                     for axis in self.config["axes"]],
        }))
        return self.zero_path.read_bytes()

    def test_capture_real_sdk_and_reload(self):
        # Recalibration must be possible even if an earlier file was damaged.
        self.zero_path.parent.mkdir()
        self.zero_path.write_text("damaged = [")
        with ServoEmulator() as emulator:
            result = self.run_calibration(emulator)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertEqual(list(emulator.torque.values()), [0] * 6)
        calibration = tomllib.loads(self.zero_path.read_text())
        self.assertFalse(calibration["mock"])
        self.assertEqual(calibration["method"], "axis_reference")
        self.assertEqual([axis["min_tick"] for axis in calibration["axes"]],
                         [1068, 1088, 1108, 1128, 1148, 1168])
        self.assertEqual([axis["max_tick"] for axis in calibration["axes"]],
                         [3068, 3088, 3108, 3128, 3148, 3168])
        self.assertEqual([axis["zero_tick"] for axis in calibration["axes"]],
                         [1068, 2088, 1108, 2128, 1148, 2168])
        self.assertEqual(tomllib.loads(self.config_path.read_text()), self.config)
        validation = self.run_hal("--validate-config")
        self.assertEqual(validation.returncode, 0, validation.stderr)
        self.assertIn("hardware zero calibration: ready", validation.stdout)

    def test_failures_preserve_previous_file(self):
        previous = self.save_previous()
        for failure in ("moving", "timeout", "second_timeout", "torque_stuck", "wrong_mode",
                        "invalid_position", "same_stop", "wrap"):
            with self.subTest(failure=failure), ServoEmulator(failure) as emulator:
                result = self.run_calibration(emulator)
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertEqual(self.zero_path.read_bytes(), previous)

    def test_default_feedback_rate_only_requires_current_axis_held_still(self):
        default_control = tomllib.loads(Path(DEFAULT_CONFIG).read_text())["control"]
        self.config["control"] = default_control
        with ServoEmulator("unheld_axes_move") as emulator:
            result = self.run_calibration(emulator)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        calibration = tomllib.loads(self.zero_path.read_text())
        self.assertEqual([axis["zero_tick"] for axis in calibration["axes"]],
                         [1068, 2088, 1108, 2128, 1148, 2168])

    def test_transient_error_on_previous_axis_aborts_calibration(self):
        previous = self.save_previous()
        for failure in ("transient_timeout", "transient_error", "transient_invalid_position"):
            with self.subTest(failure=failure), ServoEmulator(failure) as emulator:
                result = self.run_calibration(emulator)
                self.assertTrue(emulator.failure_injected)
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertEqual(self.zero_path.read_bytes(), previous)

    def test_mixed_axes_capture_and_reject_simulated_zeros_for_real_motor(self):
        self.config["axes"][0]["mock"] = True
        self.config["axes"][5]["mock"] = True
        with ServoEmulator() as emulator:
            result = self.run_calibration(emulator)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            self.assertEqual({packet[2] for packet in emulator.packets}, {2, 3, 4, 5})
            self.assertEqual(list(emulator.torque.values()), [1, 0, 0, 0, 0, 1])
        calibration = tomllib.loads(self.zero_path.read_text())
        self.assertFalse(calibration["mock"])
        self.assertEqual([axis["mock"] for axis in calibration["axes"]],
                         [True, False, False, False, False, True])
        self.assertEqual([axis["zero_tick"] for axis in calibration["axes"]],
                         [2048, 2088, 1108, 2128, 1148, 2048])
        validation = self.run_hal("--validate-config")
        self.assertEqual(validation.returncode, 0, validation.stderr)
        self.assertIn("hardware zero calibration: ready", validation.stdout)
        self.config["axes"][0]["mock"] = False
        self.config_path.write_text(dump_toml(self.config))
        startup = self.run_hal()
        self.assertEqual(startup.returncode, 1, startup.stdout + startup.stderr)
        self.assertIn("hardware zero calibration is missing or mocked", startup.stderr)

    def test_cancellation_preserves_previous_file(self):
        previous = self.save_previous()
        for input_text in ("cancel\n", "\ncancel\n", "\n", "\n\ncancel\n", "\n" * 12):
            with self.subTest(input_text=input_text), ServoEmulator() as emulator:
                result = self.run_calibration(emulator, input_text=input_text)
                self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
                self.assertIn("cancelled", result.stderr)
                self.assertEqual(self.zero_path.read_bytes(), previous)
                if input_text == "cancel\n":
                    self.assertEqual(emulator.packets, [])

    def test_measured_zeros_saved_with_incompatible_limits(self):
        self.config["axes"] = tomllib.loads(Path(DEFAULT_CONFIG).read_text())["axes"]
        for axis in self.config["axes"]:
            axis.update(min_angle_rad=-2.0, max_angle_rad=2.0)
        with ServoEmulator() as emulator:
            result = self.run_calibration(emulator)
            self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
            self.assertIn("Zeros were saved", result.stderr)
        self.assertTrue(self.zero_path.is_file())
        validation = self.run_hal("--validate-config")
        self.assertEqual(validation.returncode, 1, validation.stdout + validation.stderr)
        self.assertIn("angle limits exceed tick limits", validation.stderr)

    def test_mock_file_cannot_authorize_hardware_or_replace_real_zeros(self):
        result = self.run_calibration(mock=True)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        calibration = tomllib.loads(self.zero_path.read_text())
        self.assertTrue(calibration["mock"])
        self.assertEqual([axis["zero_tick"] for axis in calibration["axes"]], [2048] * 6)
        self.config["zero_calibrated"] = True
        self.config_path.write_text(dump_toml(self.config))
        self.assertIn("not ready", self.run_hal("--validate-config").stdout)
        override = self.run_hal("--mock", "--validate-config")
        self.assertEqual(override.returncode, 0, override.stderr)
        self.assertIn("backend: mock", override.stdout)
        hardware = self.run_hal()
        self.assertEqual(hardware.returncode, 1)
        self.assertIn("missing or mocked", hardware.stderr)
        previous = self.save_previous()
        result = self.run_calibration(mock=True)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("cannot overwrite", result.stderr)
        self.assertEqual(self.zero_path.read_bytes(), previous)

    def test_config_selects_mock_without_cli_override(self):
        self.config["backend"] = "mock"
        result = self.run_calibration(input_text="")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertTrue(tomllib.loads(self.zero_path.read_text())["mock"])
        validation = self.run_hal("--validate-config")
        self.assertEqual(validation.returncode, 0, validation.stderr)
        self.assertIn("backend: mock", validation.stdout)
        previous = self.save_previous()
        result = self.run_calibration(input_text="")
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("cannot overwrite", result.stderr)
        self.assertEqual(self.zero_path.read_bytes(), previous)

    def test_real_backend_with_all_axes_mocked_needs_no_interaction_or_ports(self):
        for axis in self.config["axes"]:
            axis["mock"] = True
        result = self.run_calibration(input_text="")
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        calibration = tomllib.loads(self.zero_path.read_text())
        self.assertFalse(calibration["mock"])
        self.assertTrue(all(axis["mock"] for axis in calibration["axes"]))
        self.assertNotIn("Press Enter", result.stdout)

    def test_invalid_backend_rejected_by_both_executables(self):
        self.config["backend"] = "moock"
        calibration = self.run_calibration(input_text="")
        validation = self.run_hal("--validate-config")
        for result in (calibration, validation):
            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
            self.assertIn("backend must be 'real' or 'mock'", result.stderr)
        self.assertFalse(self.zero_path.exists())

    def test_missing_file_does_not_authorize_hardware(self):
        self.config["zero_calibrated"] = True
        for axis in self.config["axes"]:
            axis["zero_tick"] = 2200
        for path in ("calibration/axes_zero.toml", ""):
            with self.subTest(path=path):
                self.config["zero_calibration_path"] = path
                self.config_path.write_text(dump_toml(self.config))
                hardware = self.run_hal()
                self.assertEqual(hardware.returncode, 1)
                self.assertIn("missing or mocked", hardware.stderr)


if __name__ == "__main__":
    unittest.main()
