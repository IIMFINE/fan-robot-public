# Feetech STS3215 browser tool

`feetech_tools` is a small browser based control panel for Feetech STS/SMS
serial servos, with STS3215 as the default model. It mirrors the useful parts
of the Windows Feetech utility shown in the reference: serial setup and scan,
position/speed/acceleration commands, normal/synchronous/asynchronous writes,
torque control, feedback plots, automatic position sweeps, register access,
PWM output, event logs and an upgrade preflight entry point.

The server uses only the Python standard library. It speaks the STS packet
format directly, so no extra serial package is required. The first page opens
in demo mode and can be reviewed without hardware; turn off **演示模式** and
enter a real device such as `/dev/ttyUSB0` to use a servo.

## Start

Read the [project safety instructions](../../README.md#运行前安全说明) before
opening the servo control panel. For local demo use, bind to loopback.

From the repository root:

```zsh
python3 -m venv .venv-feetech
. .venv-feetech/bin/activate
python3 src/feetech_tools/server.py --host 127.0.0.1 --port 8088
```

Open `http://127.0.0.1:8088` on the robot host.

The browser UI is split into four workspaces:

- **调试**: feedback chart, position command, torque, scan sequence and CSV export.
- **编程**: STS3215 control-table register read/write.
- **升级**: firmware file hash/size preflight kept separate from motion controls; the actual vendor bootloader write remains an explicit next step.
- **PWM**: signed open-loop PWM output from `-1000` to `1000`.

The direct serial implementation follows the SMS/STS register map used by the
repository HAL. Position feedback is read from address `56` for 15 bytes;
position/speed use the direction bit at bit 15 and load/PWM use bit 10.

## Validation

Run the isolated standard-library tests with the project venv:

```zsh
. .venv-feetech/bin/activate
python3 -m unittest discover -s src/feetech_tools -p 'test_*.py' -v
```

The tests exercise packet checksums, signed register encoding, demo motion,
register access and HTTP endpoints without opening a real serial device.
