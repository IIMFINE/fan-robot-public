#!/usr/bin/env python3
"""主机侧串口油门发送工具，用于台架联调与协议自检。

帧格式见 components/fan_protocol/include/fan_protocol.h。

用法::

    python3 tools/send_throttle.py --port /dev/ttyUSB0 --throttle 0.1 0.1 0.1
    python3 tools/send_throttle.py --port /dev/ttyUSB0 --sweep --rate 50
    python3 tools/send_throttle.py --dry-run --throttle 0.5 0.5 0.5
"""

from __future__ import annotations

import argparse
import math
import signal
import struct
import sys
import time

SOF = b"\xa5\x5a"
MSG_SET_THROTTLE = 0x01
CHANNEL_COUNT = 3
THROTTLE_LEN = 1 + CHANNEL_COUNT * 4


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE，与固件侧 fan_proto_crc16 一致。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode_throttle(throttle: list[float]) -> bytes:
    """把 3 个已校验的归一化油门编码成一帧。"""
    if len(throttle) != CHANNEL_COUNT:
        raise ValueError(f"需要 {CHANNEL_COUNT} 个油门值，收到 {len(throttle)}")
    values = [float(value) for value in throttle]
    if any(not math.isfinite(value) or not 0.0 <= value <= 1.0 for value in values):
        raise ValueError("油门必须是有限值并处于 [0,1]")
    body = struct.pack("<B3f", MSG_SET_THROTTLE, *values)
    payload = bytes([THROTTLE_LEN]) + body
    return SOF + payload + struct.pack("<H", crc16_ccitt_false(payload))


def _sweep_values(elapsed_s: float) -> list[float]:
    """0.2Hz 正弦扫描，三通道相位差 120°，幅值限制在 [0, 0.3]。"""
    base = 2.0 * math.pi * 0.2 * elapsed_s
    return [0.15 + 0.15 * math.sin(base + i * 2.0 * math.pi / 3.0) for i in range(CHANNEL_COUNT)]


class StopRequested(Exception):
    """终端请求停止发送，触发 finally 中的零油门帧。"""


def _request_stop(signum: int, _frame: object) -> None:
    raise StopRequested(f"signal {signum}")


def _write_frame(link: object, frame: bytes) -> None:
    count = link.write(frame)
    if count != len(frame):
        raise RuntimeError(f"串口短写：期望 {len(frame)} 字节，实际 {count} 字节")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="串口设备，如 /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=921600, help="波特率，需与固件一致")
    parser.add_argument(
        "--throttle",
        nargs=CHANNEL_COUNT,
        type=float,
        metavar=("T0", "T1", "T2"),
        help="固定油门值，范围 [0,1]",
    )
    parser.add_argument("--sweep", action="store_true", help="发送正弦扫描指令")
    parser.add_argument("--rate", type=float, default=50.0, help="发送频率 Hz")
    parser.add_argument("--duration", type=float, default=5.0, help="持续秒数")
    parser.add_argument("--dry-run", action="store_true", help="只打印帧的十六进制，不开串口")
    args = parser.parse_args(argv)

    if args.sweep and args.throttle is not None:
        parser.error("--sweep 与 --throttle 不能同时使用")
    if not args.sweep and args.throttle is None:
        parser.error("需要 --throttle 或 --sweep")

    if not math.isfinite(args.rate) or not 20.0 <= args.rate <= 200.0:
        parser.error("--rate 必须是有限值并处于 20..200 Hz")
    if not math.isfinite(args.duration) or args.duration <= 0.0:
        parser.error("--duration 必须是大于 0 的有限值")
    if args.throttle is not None:
        try:
            encode_throttle(args.throttle)
        except ValueError as error:
            parser.error(str(error))

    if args.dry_run:
        values = args.throttle if args.throttle is not None else _sweep_values(0.0)
        print(encode_throttle(values).hex(" "))
        return 0

    if not args.port:
        parser.error("非 dry-run 模式需要 --port")

    try:
        import serial  # 延迟导入，dry-run 无需 pyserial
    except ImportError:
        print("需要 pyserial：pip install pyserial", file=sys.stderr)
        return 1

    period = 1.0 / args.rate
    previous_sigint = signal.signal(signal.SIGINT, _request_stop)
    previous_sigterm = signal.signal(signal.SIGTERM, _request_stop)
    try:
        with serial.Serial(
            args.port,
            args.baud,
            timeout=0.1,
            write_timeout=0.1,
            exclusive=True,
        ) as link:
            start = time.monotonic()
            try:
                while True:
                    elapsed = time.monotonic() - start
                    if elapsed >= args.duration:
                        break
                    values = _sweep_values(elapsed) if args.sweep else args.throttle
                    _write_frame(link, encode_throttle(values))
                    time.sleep(period)
            finally:
                # 正常退出、信号退出和写入异常都尽力发送零油门。
                try:
                    _write_frame(link, encode_throttle([0.0] * CHANNEL_COUNT))
                    link.flush()
                except Exception as error:  # noqa: BLE001 - 清理失败交给 embed watchdog
                    print(f"警告：退出时无法发送零油门：{error}", file=sys.stderr)
    except StopRequested:
        return 0
    finally:
        signal.signal(signal.SIGINT, previous_sigint)
        signal.signal(signal.SIGTERM, previous_sigterm)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
