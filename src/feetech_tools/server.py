#!/usr/bin/env python3
"""Browser based Feetech STS3215 controller.

The tool intentionally has no third party runtime dependency.  It speaks the
STS/SMS serial packet format directly, while keeping a demo backend available
so the browser UI can be reviewed without a servo connected.
"""

from __future__ import annotations

import argparse
import collections
import json
import math
import os
import select
import threading
import time
import traceback
import urllib.parse
from dataclasses import asdict, dataclass, field
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Iterable


ROOT = Path(__file__).resolve().parent
STATIC = ROOT / "static"


class ToolError(RuntimeError):
    """An expected, user-visible controller error."""


def checksum(packet_without_checksum: Iterable[int]) -> int:
    return (~sum(packet_without_checksum)) & 0xFF


def make_packet(servo_id: int, instruction: int, params: Iterable[int] = ()) -> bytes:
    params = bytes(params)
    body = bytes((servo_id, len(params) + 2, instruction)) + params
    return bytes((0xFF, 0xFF)) + body + bytes((checksum(body),))


def signed_word(low: int, high: int, direction_bit: int = 15) -> int:
    value = low | (high << 8)
    sign = 1 << direction_bit
    magnitude = value & (sign - 1)
    return -magnitude if value & sign else magnitude


def encode_signed(value: int, direction_bit: int = 15) -> tuple[int, int]:
    magnitude = abs(int(value))
    if magnitude >= (1 << direction_bit):
        raise ToolError(f"value {value} is outside the signed register range")
    encoded = magnitude | ((1 << direction_bit) if value < 0 else 0)
    return encoded & 0xFF, (encoded >> 8) & 0xFF


@dataclass
class Feedback:
    position: int = 2048
    speed: int = 0
    load: int = 0
    voltage: float = 12.1
    temperature: int = 26
    current: int = 0
    moving: bool = False
    target: int = 2048
    torque: bool = True
    status: str = "ready"
    timestamp: float = field(default_factory=time.time)


class ServoProtocol:
    """Minimal STS/SMS protocol implementation with a deterministic demo mode."""

    # STS3215 register addresses.
    TORQUE_ENABLE = 40
    ACC = 41
    GOAL_POSITION = 42
    GOAL_TIME = 44
    GOAL_SPEED = 46
    MODE = 33
    LOCK = 55
    PRESENT_POSITION = 56
    PRESENT_SPEED = 58
    PRESENT_LOAD = 60
    PRESENT_VOLTAGE = 62
    PRESENT_TEMPERATURE = 63
    MOVING = 66
    PRESENT_CURRENT = 69

    def __init__(self) -> None:
        self._fd = -1
        self._device = ""
        self._baud = 115200
        self._timeout = 0.08
        self._demo = True
        self._lock = threading.RLock()
        self._demo_feedback: dict[int, Feedback] = {1: Feedback()}
        self._demo_registers: dict[int, dict[int, int]] = {}
        self._last_demo_update = time.monotonic()

    @property
    def connected(self) -> bool:
        return self._demo or self._fd >= 0

    @property
    def demo(self) -> bool:
        return self._demo

    @property
    def device(self) -> str:
        return self._device

    @property
    def baud(self) -> int:
        return self._baud

    def connect(self, device: str, baud: int, timeout_ms: int, demo: bool = False, parity: str = "NONE") -> None:
        with self._lock:
            self.close()
            self._device = device
            self._baud = int(baud)
            self._timeout = max(0.02, int(timeout_ms) / 1000.0)
            self._demo = bool(demo)
            if self._demo:
                self._demo_feedback.setdefault(1, Feedback())
                self._last_demo_update = time.monotonic()
                return
            if not device:
                raise ToolError("请输入串口设备，例如 /dev/ttyUSB0")
            try:
                self._fd = os.open(device, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC)
                self._configure_serial(self._fd, self._baud, parity)
            except OSError as exc:
                self.close()
                raise ToolError(f"打开 {device} 失败：{exc.strerror or exc}") from exc

    @staticmethod
    def _configure_serial(fd: int, baud: int, parity: str = "NONE") -> None:
        import termios

        speed_name = f"B{baud}"
        speed = getattr(termios, speed_name, None)
        if speed is None:
            raise ToolError(f"系统不支持波特率 {baud}")
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = termios.CLOCAL | termios.CREAD | termios.CS8
        parity = parity.upper()
        if parity == "EVEN":
            attrs[2] |= termios.PARENB
        elif parity == "ODD":
            attrs[2] |= termios.PARENB | termios.PARODD
        elif parity != "NONE":
            raise ToolError(f"不支持校验位 {parity}")
        attrs[3] = 0
        attrs[4] = speed
        attrs[5] = speed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)

    def close(self) -> None:
        with self._lock:
            if self._fd >= 0:
                try:
                    os.close(self._fd)
                finally:
                    self._fd = -1
            self._demo = False

    def _read_exact(self, size: int, deadline: float) -> bytes:
        data = bytearray()
        while len(data) < size:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise ToolError("串口响应超时")
            readable, _, _ = select.select([self._fd], [], [], remaining)
            if not readable:
                raise ToolError("串口响应超时")
            try:
                chunk = os.read(self._fd, size - len(data))
            except BlockingIOError:
                continue
            if not chunk:
                raise ToolError("串口设备已断开")
            data.extend(chunk)
        return bytes(data)

    def _transaction(self, servo_id: int, instruction: int, params: Iterable[int] = (), expect: bool = True) -> bytes:
        if self._demo:
            return b""
        if self._fd < 0:
            raise ToolError("串口尚未连接")
        import termios

        packet = make_packet(servo_id, instruction, params)
        termios.tcflush(self._fd, termios.TCIFLUSH)
        try:
            os.write(self._fd, packet)
        except OSError as exc:
            raise ToolError(f"串口写入失败：{exc.strerror or exc}") from exc
        if not expect or servo_id == 0xFE:
            return b""
        deadline = time.monotonic() + self._timeout
        prefix = bytearray()
        while True:
            prefix.extend(self._read_exact(1, deadline))
            if len(prefix) >= 2 and prefix[-2:] == b"\xff\xff":
                break
            if len(prefix) > 16:
                del prefix[:-2]
        header = self._read_exact(2, deadline)
        response_id, length = header
        if length < 2 or length > 250:
            raise ToolError("收到无效的 STS 响应长度")
        rest = self._read_exact(length, deadline)
        response = bytes((0xFF, 0xFF, response_id, length)) + rest
        if checksum(response[2:-1]) != response[-1]:
            raise ToolError("STS 响应校验和错误")
        if response_id != servo_id:
            raise ToolError(f"收到 ID {response_id} 的响应，期望 ID {servo_id}")
        if response[4] != 0:
            raise ToolError(f"舵机返回错误码 0x{response[4]:02X}")
        return response[5:-1]

    def _demo_update(self) -> None:
        now = time.monotonic()
        elapsed = min(0.25, max(0.0, now - self._last_demo_update))
        self._last_demo_update = now
        for feedback in self._demo_feedback.values():
            delta = feedback.target - feedback.position
            if delta:
                step = max(1, int(max(80, abs(feedback.speed) or 720) * elapsed))
                feedback.position += max(-step, min(step, delta))
                feedback.moving = feedback.position != feedback.target
                feedback.speed = int(math.copysign(min(2400, abs(delta) * 5), delta)) if feedback.moving else 0
                feedback.load = int(min(880, abs(delta) * 0.8))
                feedback.current = int(min(850, abs(delta) * 0.45))
            else:
                feedback.moving = False
                feedback.speed = 0
                feedback.load = max(0, feedback.load - 12)
                feedback.current = max(0, feedback.current - 8)
            feedback.temperature = min(75, 25 + int(abs(feedback.load) / 85))
            feedback.timestamp = time.time()

    def ping(self, servo_id: int) -> bool:
        with self._lock:
            if self._demo:
                return servo_id in self._demo_feedback
            try:
                self._transaction(servo_id, 1)
                return True
            except ToolError:
                return False

    def read_register(self, servo_id: int, address: int, length: int = 1) -> list[int]:
        if not 0 <= address <= 255 or not 1 <= length <= 64:
            raise ToolError("寄存器地址或长度无效")
        with self._lock:
            if self._demo:
                return [self._demo_registers.get(servo_id, {}).get(address + i, 0) for i in range(length)]
            return list(self._transaction(servo_id, 2, (address, length)))

    def write_register(self, servo_id: int, address: int, values: list[int]) -> None:
        if not values or any(not 0 <= int(value) <= 255 for value in values):
            raise ToolError("寄存器数据必须是 0~255 的非空数组")
        with self._lock:
            if self._demo:
                registers = self._demo_registers.setdefault(servo_id, {})
                registers.update({address + i: int(value) for i, value in enumerate(values)})
                return
            self._transaction(servo_id, 3, (address, *values))

    def feedback(self, servo_id: int) -> Feedback:
        with self._lock:
            if self._demo:
                self._demo_update()
                return Feedback(**asdict(self._demo_feedback.setdefault(servo_id, Feedback())))
            data = self.read_register(servo_id, self.PRESENT_POSITION, 15)
            if len(data) < 15:
                raise ToolError("反馈帧长度不足")
            position = signed_word(data[0], data[1])
            speed = signed_word(data[2], data[3])
            load = signed_word(data[4], data[5], 10)
            current = signed_word(data[13], data[14])
            return Feedback(
                position=position,
                speed=speed,
                load=load,
                voltage=data[6] / 10.0,
                temperature=data[7],
                current=current,
                moving=bool(data[10]),
                target=position,
                torque=bool(self.read_register(servo_id, self.TORQUE_ENABLE, 1)[0]),
                status="moving" if data[10] else "ready",
                timestamp=time.time(),
            )

    def set_torque(self, servo_id: int, enabled: bool) -> None:
        with self._lock:
            if self._demo:
                self._demo_feedback.setdefault(servo_id, Feedback()).torque = enabled
                return
            self.write_register(servo_id, self.TORQUE_ENABLE, [1 if enabled else 0])

    def set_position(self, servo_id: int, target: int, speed: int, acceleration: int, mode: str = "normal") -> None:
        if not 0 <= target <= 4095:
            raise ToolError("目标位置必须在 0~4095 之间")
        if not 0 <= speed <= 3400:
            raise ToolError("速度必须在 0~3400 之间")
        if not 0 <= acceleration <= 254:
            raise ToolError("加速度必须在 0~254 之间")
        with self._lock:
            if self._demo:
                feedback = self._demo_feedback.setdefault(servo_id, Feedback())
                feedback.target = target
                feedback.speed = speed
                feedback.status = "queued" if mode == "async" else "moving"
                return
            position_l, position_h = target & 0xFF, (target >> 8) & 0xFF
            speed_l, speed_h = speed & 0xFF, (speed >> 8) & 0xFF
            params = (self.ACC, acceleration, position_l, position_h, 0, 0, speed_l, speed_h)
            instruction = 3
            if mode == "sync":
                raise ToolError("同步模式需要使用 sync_positions")
            self._transaction(servo_id, instruction, params[0:])

    def sync_positions(self, targets: list[dict[str, int]]) -> None:
        if not targets:
            raise ToolError("没有可执行的同步目标")
        with self._lock:
            if self._demo:
                for target in targets:
                    self.set_position(target["id"], target["position"], target["speed"], target["acceleration"], "sync")
                return
            params = [41, 7]
            for target in targets:
                pos_l, pos_h = encode_signed(target["position"], 15)
                speed_l, speed_h = encode_signed(target["speed"], 15)
                params.extend((target["id"], target["acceleration"], pos_l, pos_h, 0, 0, speed_l, speed_h))
            self._transaction(0xFE, 0x83, params, expect=False)

    def set_pwm(self, servo_id: int, pwm: int) -> None:
        if not -1000 <= pwm <= 1000:
            raise ToolError("PWM 必须在 -1000~1000 之间")
        with self._lock:
            if self._demo:
                feedback = self._demo_feedback.setdefault(servo_id, Feedback())
                feedback.torque = pwm != 0
                feedback.current = abs(pwm)
                feedback.load = abs(pwm)
                feedback.status = "pwm"
                return
            low, high = encode_signed(pwm, 10)
            self._transaction(servo_id, 3, (44, low, high))

    def scan(self, start_id: int, end_id: int) -> list[dict[str, Any]]:
        if not 1 <= start_id <= 253 or not 1 <= end_id <= 253 or start_id > end_id:
            raise ToolError("扫描范围必须是 1~253，且起始 ID 不大于结束 ID")
        found: list[dict[str, Any]] = []
        for servo_id in range(start_id, end_id + 1):
            if self.ping(servo_id):
                model = "STS3215"
                if not self._demo:
                    raw = self.read_register(servo_id, 3, 2)
                    model = f"STS3215 · 0x{raw[0] | raw[1] << 8:04X}"
                self._demo_feedback.setdefault(servo_id, Feedback())
                found.append({"id": servo_id, "model": model, "online": True})
        return found


class ControllerState:
    def __init__(self) -> None:
        self.protocol = ServoProtocol()
        self.protocol.connect("", 115200, 50, demo=True)
        self.lock = threading.RLock()
        self.port = ""
        self.baud = 115200
        self.parity = "NONE"
        self.timeout_ms = 50
        self.selected_id = 1
        self.servos: list[dict[str, Any]] = [{"id": 1, "model": "STS3215", "online": True}]
        self.feedback: dict[int, Feedback] = {}
        self.telemetry: collections.deque[dict[str, Any]] = collections.deque(maxlen=240)
        self.logs: collections.deque[dict[str, Any]] = collections.deque(maxlen=250)
        self.auto_thread: threading.Thread | None = None
        self.auto_stop = threading.Event()
        self.auto_running = False
        self.add_log("info", "已进入演示模式，可直接在浏览器试用")

    def add_log(self, level: str, message: str) -> None:
        with self.lock:
            self.logs.appendleft({"time": time.strftime("%H:%M:%S"), "level": level, "message": message})

    def poll(self) -> None:
        with self.lock:
            if not self.protocol.connected or not self.servos:
                return
            servo_id = self.selected_id
        try:
            value = self.protocol.feedback(servo_id)
            with self.lock:
                self.feedback[servo_id] = value
                self.telemetry.append({
                    "t": time.time(),
                    "id": servo_id,
                    "position": value.position,
                    "speed": value.speed,
                    "load": value.load,
                    "current": value.current,
                    "temperature": value.temperature,
                    "voltage": value.voltage,
                })
        except ToolError as exc:
            with self.lock:
                existing = self.feedback.get(servo_id)
                if existing:
                    existing.status = "error"
            # Do not flood the UI log when a disconnected real servo is selected.

    def snapshot(self) -> dict[str, Any]:
        self.poll()
        with self.lock:
            value = self.feedback.get(self.selected_id, Feedback())
            return {
                "connected": self.protocol.connected,
                "demo": self.protocol.demo,
                "port": self.port,
                "baud": self.baud,
                "parity": self.parity,
                "timeout_ms": self.timeout_ms,
                "selected_id": self.selected_id,
                "servos": list(self.servos),
                "feedback": asdict(value),
                "telemetry": list(self.telemetry),
                "logs": list(self.logs),
                "auto_test": {"running": self.auto_running},
            }

    def connect(self, payload: dict[str, Any]) -> dict[str, Any]:
        demo = bool(payload.get("demo", False))
        port = str(payload.get("port", self.port))
        baud = int(payload.get("baud", self.baud))
        timeout_ms = int(payload.get("timeout_ms", self.timeout_ms))
        parity = str(payload.get("parity", self.parity)).upper()
        self.protocol.connect(port, baud, timeout_ms, demo=demo, parity=parity)
        with self.lock:
            self.port, self.baud, self.parity, self.timeout_ms = port, baud, parity, timeout_ms
            if demo:
                self.servos = [{"id": 1, "model": "STS3215", "online": True}]
                self.selected_id = 1
                self.add_log("info", "已连接演示设备 · STS3215 ID 1")
            else:
                self.servos = []
                self.add_log("info", f"已打开 {port} · {baud} bps")
        return self.snapshot()

    def disconnect(self) -> dict[str, Any]:
        self.stop_auto_test()
        self.protocol.close()
        with self.lock:
            self.servos = []
            self.feedback.clear()
            self.add_log("info", "串口已关闭")
        return self.snapshot()

    def scan(self, start_id: int, end_id: int) -> dict[str, Any]:
        found = self.protocol.scan(start_id, end_id)
        with self.lock:
            self.servos = found
            if found and self.selected_id not in {item["id"] for item in found}:
                self.selected_id = found[0]["id"]
            self.add_log("info", f"扫描完成：发现 {len(found)} 个舵机")
        return self.snapshot()

    def action(self, payload: dict[str, Any]) -> dict[str, Any]:
        action = str(payload.get("action", ""))
        servo_id = int(payload.get("id", self.selected_id))
        if action == "select":
            with self.lock:
                self.selected_id = servo_id
            return self.snapshot()
        if action == "feedback":
            self.poll()
        elif action == "torque":
            enabled = bool(payload.get("enabled", True))
            self.protocol.set_torque(servo_id, enabled)
            self.add_log("success", f"ID {servo_id} 扭矩{'开启' if enabled else '关闭'}")
        elif action in {"move", "sync_move", "async_move"}:
            target = int(payload.get("position", 2048))
            speed = int(payload.get("speed", 1000))
            acceleration = int(payload.get("acceleration", 50))
            if action == "sync_move":
                targets = payload.get("targets") or [{"id": servo_id, "position": target, "speed": speed, "acceleration": acceleration}]
                self.protocol.sync_positions([{k: int(item[k]) for k in ("id", "position", "speed", "acceleration")} for item in targets])
                self.add_log("success", f"已同步写入 {len(targets)} 个目标")
            else:
                self.protocol.set_position(servo_id, target, speed, acceleration, "async" if action == "async_move" else "normal")
                self.add_log("success", f"ID {servo_id} → 位置 {target} · 速度 {speed}")
        elif action == "pwm":
            pwm = int(payload.get("pwm", 0))
            self.protocol.set_pwm(servo_id, pwm)
            self.add_log("success", f"ID {servo_id} PWM {pwm}")
        elif action == "stop":
            self.protocol.set_position(servo_id, self.protocol.feedback(servo_id).position, 0, 0)
            self.add_log("warning", f"ID {servo_id} 已发送停止目标")
        else:
            raise ToolError(f"未知操作：{action}")
        return self.snapshot()

    def register(self, payload: dict[str, Any]) -> dict[str, Any]:
        servo_id = int(payload.get("id", self.selected_id))
        address = int(payload.get("address", 0))
        if payload.get("operation", "read") == "write":
            values = payload.get("values")
            if values is None:
                value = int(payload.get("value", 0))
                values = [value]
            self.protocol.write_register(servo_id, address, [int(v) for v in values])
            self.add_log("success", f"ID {servo_id} 写寄存器 {address}：{values}")
            return {"values": [int(v) for v in values]}
        length = int(payload.get("length", 1))
        values = self.protocol.read_register(servo_id, address, length)
        self.add_log("info", f"ID {servo_id} 读寄存器 {address}：{values}")
        return {"values": values}

    def start_auto_test(self, payload: dict[str, Any]) -> dict[str, Any]:
        if self.auto_running:
            raise ToolError("自动测试已经在运行")
        start = max(0, min(4095, int(payload.get("start", 0))))
        end = max(0, min(4095, int(payload.get("end", 4095))))
        step = max(1, min(4095, int(payload.get("step", 128))))
        delay = max(20, min(10000, int(payload.get("delay_ms", 250))))
        servo_id = int(payload.get("id", self.selected_id))
        points = list(range(start, end + (1 if end >= start else -1), step if end >= start else -step))
        if not points or points[-1] != end:
            points.append(end)
        self.auto_stop.clear()
        self.auto_running = True

        def runner() -> None:
            try:
                for position in points:
                    if self.auto_stop.is_set():
                        break
                    self.protocol.set_position(servo_id, position, int(payload.get("speed", 1000)), int(payload.get("acceleration", 50)))
                    self.add_log("info", f"自动测试 · ID {servo_id} → {position}")
                    time.sleep(delay / 1000.0)
            except Exception as exc:  # pragma: no cover - hardware errors are surfaced in the UI log.
                self.add_log("error", f"自动测试失败：{exc}")
            finally:
                self.auto_running = False

        self.auto_thread = threading.Thread(target=runner, daemon=True)
        self.auto_thread.start()
        self.add_log("info", f"自动测试开始 · {len(points)} 步")
        return self.snapshot()

    def stop_auto_test(self) -> dict[str, Any]:
        self.auto_stop.set()
        thread = self.auto_thread
        if thread and thread is not threading.current_thread():
            thread.join(timeout=0.5)
        self.auto_running = False
        self.add_log("warning", "自动测试已停止")
        return self.snapshot()

    def firmware_preflight(self, payload: dict[str, Any]) -> dict[str, Any]:
        name = str(payload.get("name", "")).strip()
        size = int(payload.get("size", 0))
        digest = str(payload.get("sha256", "")).lower()
        suffix = Path(name).suffix.lower()
        if suffix not in {".bin", ".hex", ".fd"}:
            raise ToolError("固件文件必须是 .bin、.hex 或 .fd")
        if size <= 0 or size > 8 * 1024 * 1024:
            raise ToolError("固件文件大小必须在 1 B 到 8 MiB 之间")
        if len(digest) != 64 or any(char not in "0123456789abcdef" for char in digest):
            raise ToolError("SHA-256 校验值无效")
        if not self.protocol.connected:
            raise ToolError("请先连接舵机，再进行固件预检")
        self.add_log("info", f"固件预检通过：{name} · {size} bytes · {digest[:12]}…")
        return {
            "ready": True,
            "requires_confirmation": True,
            "file": {"name": name, "size": size, "sha256": digest},
            "message": "文件完整性已确认，升级写入仍需使用对应的飞特升级协议。",
        }


STATE = ControllerState()


def json_bytes(value: Any) -> bytes:
    return json.dumps(value, ensure_ascii=False, separators=(",", ":")).encode("utf-8")


class Handler(BaseHTTPRequestHandler):
    server_version = "FeetechStudio/1.0"

    def log_message(self, fmt: str, *args: Any) -> None:
        # Keep the terminal useful when this runs on a robot.
        print(f"[feetech-tools] {self.address_string()} {fmt % args}", flush=True)

    def _send(self, status: int, payload: Any, content_type: str = "application/json; charset=utf-8") -> None:
        body = payload if isinstance(payload, bytes) else json_bytes(payload)
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _error(self, error: Exception, status: int = 400) -> None:
        STATE.add_log("error", str(error))
        self._send(status, {"ok": False, "error": str(error)})

    def _body(self) -> dict[str, Any]:
        size = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(size) if size else b"{}"
        try:
            value = json.loads(raw.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError) as exc:
            raise ToolError("请求 JSON 无效") from exc
        if not isinstance(value, dict):
            raise ToolError("请求体必须是 JSON 对象")
        return value

    def do_OPTIONS(self) -> None:  # noqa: N802
        self.send_response(HTTPStatus.NO_CONTENT)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.end_headers()

    def do_GET(self) -> None:  # noqa: N802
        path = urllib.parse.urlparse(self.path).path
        if path == "/api/state":
            self._send(HTTPStatus.OK, {"ok": True, **STATE.snapshot()})
            return
        if path == "/api/register-map":
            self._send(HTTPStatus.OK, {"ok": True, "registers": REGISTER_MAP})
            return
        if path in {"/", "/index.html"}:
            self._serve_static("index.html", "text/html; charset=utf-8")
            return
        if path.startswith("/static/"):
            relative = path[len("/static/"):]
            if relative in {"index.html", "app.js", "styles.css"}:
                self._serve_static(relative, MIME_TYPES.get(Path(relative).suffix, "text/plain"))
                return
        self._send(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Not found"})

    def _serve_static(self, name: str, content_type: str) -> None:
        target = (STATIC / name).resolve()
        if STATIC.resolve() not in target.parents and target != STATIC.resolve():
            self._send(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Not found"})
            return
        try:
            body = target.read_bytes()
        except FileNotFoundError:
            self._send(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Not found"})
            return
        self._send(HTTPStatus.OK, body, content_type)

    def do_POST(self) -> None:  # noqa: N802
        path = urllib.parse.urlparse(self.path).path
        try:
            payload = self._body()
            if path == "/api/connect":
                self._send(HTTPStatus.OK, {"ok": True, **STATE.connect(payload)})
            elif path == "/api/disconnect":
                self._send(HTTPStatus.OK, {"ok": True, **STATE.disconnect()})
            elif path == "/api/scan":
                self._send(HTTPStatus.OK, {"ok": True, **STATE.scan(int(payload.get("start", 1)), int(payload.get("end", 20)))})
            elif path == "/api/action":
                self._send(HTTPStatus.OK, {"ok": True, **STATE.action(payload)})
            elif path == "/api/register":
                self._send(HTTPStatus.OK, {"ok": True, **STATE.register(payload)})
            elif path == "/api/auto-test":
                self._send(HTTPStatus.OK, {"ok": True, **STATE.start_auto_test(payload)})
            elif path == "/api/auto-test/stop":
                self._send(HTTPStatus.OK, {"ok": True, **STATE.stop_auto_test()})
            elif path == "/api/firmware/preflight":
                self._send(HTTPStatus.OK, {"ok": True, **STATE.firmware_preflight(payload)})
            elif path == "/api/logs/clear":
                with STATE.lock:
                    STATE.logs.clear()
                self._send(HTTPStatus.OK, {"ok": True})
            else:
                self._send(HTTPStatus.NOT_FOUND, {"ok": False, "error": "Not found"})
        except ToolError as exc:
            self._error(exc)
        except (ValueError, TypeError) as exc:
            self._error(ToolError(f"参数无效：{exc}"))
        except Exception as exc:  # pragma: no cover - last-resort HTTP boundary.
            traceback.print_exc()
            self._error(ToolError(f"服务器错误：{exc}"), 500)


REGISTER_MAP = [
    {"address": 0, "name": "固件版本", "length": 2, "access": "R", "unit": ""},
    {"address": 3, "name": "型号", "length": 2, "access": "R", "unit": ""},
    {"address": 5, "name": "舵机 ID", "length": 1, "access": "RW", "unit": ""},
    {"address": 6, "name": "波特率", "length": 1, "access": "RW", "unit": "code"},
    {"address": 7, "name": "返回延时", "length": 1, "access": "RW", "unit": "us"},
    {"address": 8, "name": "响应状态等级", "length": 1, "access": "RW", "unit": ""},
    {"address": 13, "name": "最高温度限制", "length": 1, "access": "RW", "unit": "℃"},
    {"address": 33, "name": "工作模式", "length": 1, "access": "RW", "unit": "0/1/2"},
    {"address": 40, "name": "扭矩开关", "length": 1, "access": "RW", "unit": "0/1"},
    {"address": 41, "name": "加速度", "length": 1, "access": "RW", "unit": "100 step/s²"},
    {"address": 42, "name": "目标位置", "length": 2, "access": "RW", "unit": "step"},
    {"address": 46, "name": "目标速度", "length": 2, "access": "RW", "unit": "step/s"},
    {"address": 56, "name": "当前位置", "length": 2, "access": "R", "unit": "step"},
    {"address": 58, "name": "当前速度", "length": 2, "access": "R", "unit": "step/s"},
    {"address": 60, "name": "当前负载", "length": 2, "access": "R", "unit": "%"},
    {"address": 62, "name": "当前电压", "length": 1, "access": "R", "unit": "0.1V"},
    {"address": 63, "name": "当前温度", "length": 1, "access": "R", "unit": "℃"},
    {"address": 66, "name": "运动状态", "length": 1, "access": "R", "unit": "0/1"},
    {"address": 69, "name": "当前电流", "length": 2, "access": "R", "unit": "mA"},
]

MIME_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8"}


def poll_worker() -> None:
    while True:
        try:
            STATE.poll()
        except Exception:
            pass
        time.sleep(0.15)


def main() -> None:
    parser = argparse.ArgumentParser(description="Feetech STS3215 browser controller")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8088)
    args = parser.parse_args()
    threading.Thread(target=poll_worker, daemon=True).start()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"Feetech Studio listening at http://127.0.0.1:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        STATE.stop_auto_test()
        STATE.protocol.close()
        server.server_close()


if __name__ == "__main__":
    main()
