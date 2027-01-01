# fan_robot_hal

C++ hardware abstraction for six named joints and three named fans. HAL subscribes
to `fan_robot/hal/command` and publishes `fan_robot/hal/state` using Zenoh peer
discovery and the IDL schemas installed by `fan_robot_msg`.

The HAL keeps its Zenoh transport, IDL adapter, configuration helpers and
command-stream ordering in `include/fan_robot_hal/communication.hpp` and
`src/communication.cpp`.

Read the [project safety instructions](../../README.md#运行前安全说明) before
starting HAL or calibration. Start with `--mock` and disconnected actuators.

## Hardware backend

Both real and virtual hardware implement the `Hardware` interface in
`include/fan_robot_hal/hardware.hpp`. `HalController` receives this interface;
the HAL and zero-calibration tool use `make_hardware()` to select an implementation
from the top-level configuration field:

```json
"backend": "real"
```

Use `"real"` for the Feetech servo bus and ESP32 fan output, or `"mock"` for virtual
devices with in-memory servo positions and no serial I/O. Both implementations
are included in the same build; change the configuration and restart to switch.
Missing `backend` defaults to `"real"` for existing configurations. Unknown values
are rejected. `--mock` remains a shortcut that overrides the configured backend
for either executable. `--validate-config` prints the selected backend.
The backend itself supplies `HalState.mock` and the top-level calibration-file
mock flag. These describe the global backend; they remain false for a real
backend with individually mocked axes.

Control startup probes reachable real servos and then explicitly disables
torque. It never enables torque or writes a position target as a startup side
effect. App commands carry only `enabled` and named position/fan targets; HAL
owns torque enable/disable decisions based on that permission and local safety
conditions. Disabled commands contain empty target arrays. Stop, fault, and shutdown first
write zero fan output, cancel queued SDK work, and issue bounded per-axis torque
disable requests. `HalState.axis_torque_*` reports confirmation and freshness;
unknown feedback is not reported as confirmed disabled.

Each `[[axes]]` entry also accepts an optional boolean `mock`:

```toml
[[axes]]
name = "fan0.y"
motor_id = 1
mock = true
# Keep this axis's direction, conversion and limit settings as usual.
```

With `backend = "real"`, `mock = true` creates a `MockServo` for that axis while
other axes use `FeetechServo`. Missing or false `mock` retains the real motor.
The global `backend = "mock"` (including `--mock`) always simulates every device,
even if individual axes specify false. Non-boolean axis values are rejected.
Mock axes retain their names, IDs, limits and command interfaces, start at their
configured zero, and immediately report commanded positions. Stationary mock
feedback stays fresh. They never participate in SDK probing, torque changes,
position writes or feedback polling.

If all axes are mocked, HAL skips the servo serial port and does not require
hardware zero calibration. With a real backend the ESP32 fan output still uses
its configured serial port. To simulate fans too, select the global mock backend.

## Device mapping

`config/default.toml` is the shared runtime configuration. It maps each logical
axis name to a motor ID and calibrated angle-to-tick conversion, and each fan
name to its logical axis references, ESP32 output channel and LUT. Fan azimuths,
App Zenoh keys and the App watchdog belong to
`fan_robot_app/config/default.toml`; the App loads that file alongside the HAL
configuration.
A command contains only `axis_names/axis_angles_rad` and
`fan_names/fan_strengths`. Sparse commands and full batches use the same protocol.

Duplicate IDs, names or channels, invalid angle-reference mappings, mismatched angle/tick limits and invalid LUTs
are rejected before startup. `zero_calibration_path` supplies a separate file of
measured encoder zeros, matched against each axis name and motor ID. The example
limits must be replaced with measurements. Hardware mode with real axes refuses
to open ports when their zero calibration is missing or marked as mock.
`"backend": "mock"` can use the example
configuration without a zero file.

The real servo bus has one worker thread that exclusively owns the Feetech SDK
and its serial port. It serializes position writes and feedback reads, refreshing a
per-servo position cache. Each logical `Servo` object exposes its ID, configuration
and feedback snapshot, and submits data-only requests through that worker. The
objects do not contain an SDK handle, serial descriptor, or thread.
The worker chooses a single `WritePosEx` when one position request is ready and may
combine compatible requests with `SyncWritePosEx` inside a bounded merge window.
`Servo::set_position()` and `set_torque()` use `open_loop_submit()` and return a
`bool` indicating whether the request entered the queue. They do not create a
future or wait for SDK execution. `ServoBus::submit_positions()` uses this path
and throws if any target is rejected before enqueue.
Callers that require individual ACKs use `set_position_with_ack()`,
`write_position()` or `ServoBus::write_positions()`; the worker sends these
requests separately. Their completion result distinguishes
accepted/device-error/timeout/transport-error/expired/closed/cancelled. All
operations have an absolute deadline.
Probing, mode checks, torque operations and feedback reads also execute through
the same queue and worker. Each instance owns its thread-safe position cache; the
bus keeps no separate motor-state table. A feedback failure invalidates only that
motor's cache. Closing the bus or failing startup invalidates all motor caches, and
reopening refreshes them before the bus becomes ready. All real motors must pass
probing before any instance is asked to change torque. A second independent
Feetech runtime is rejected while one is open in the process.

The real backend uses the pinned Feetech `SCServo_Linux` SDK for both packet
encoding and serial I/O. Its SDK timeout is set from `servos.io_timeout_ms`.
All six motors must respond, have valid position feedback and already be in
position mode. Runtime startup does not rewrite IDs or EEPROM.

ESP32 packets reuse `fan_robot_esp32/components/fan_protocol`. Fan strengths are
mapped through individual monotonic LUTs. Disarm sends three zeros directly.

## 电机零位标定

`fan_robot_hal_calibrate_zero` 先关闭全部真实电机的力矩，确认全部关闭后，
提示用户逐轴手动转到两个机械端点；整个标定期间所有电机保持卸力，
分别采集稳定反馈。Y 轴 (`angle_reference = "min_angle"`) 把 `min_tick`
映射到 `min_angle_rad`；X 轴 (`angle_reference = "zero"`) 把端点中点映射到
`0 rad`。端点顺序不限；每个端点需要 10 个不同时间戳的新反馈，抖动不超过 3 tick。
支持不跨编码器零点、行程大于 6 且小于 2048 tick 的机构。

主配置指定六轴共用的输出文件：

```toml
zero_calibration_path = "~/axes_zero.toml"
```

`~` 为运行进程的用户主目录（Docker 中使用容器用户的主目录）；相对路径以
HAL 主配置所在目录为基准。全部六轴成功后才原子替换文件，任一轴失败或取消会
保留旧结果。每个轴保存 `min_tick`、`max_tick`、`zero_tick`、`angle_reference` 和
`mock` 来源标记，HAL 按轴名和 ID 加载并验证对应参考 tick。旧版保存了实测
`min_tick` / `max_tick` 的文件会自动按当前角度参考换算，无需重新采集；仅含
`zero_tick` 的文件无法推导 Y 轴新基准，仍按历史中点规则加载。
重新标定忽略旧文件，允许恢复损坏的结果。

标定模式只发送探测、读取及关闭力矩指令，完成后力矩保持关闭，不自动回中心。
Mock 轴使用主配置角度范围派生的两个 tick 端点模拟对应的角度参考，真实/模拟来源逐轴保存；全局 mock
不能覆盖真实标定文件，模拟零位不能授权真实电机启动。

主配置文件不自动改写；加载时，HAL 根据新的参考 tick、参考角度和主配置角度范围派生运行时 tick 限位，
再与实测端点取交集。
保存后角度范围与有效 tick 限位不兼容时返回 `2`，
错误或取消返回 `1`，全部成功返回 `0`。App 的几何零位仍为水平朝内；Y 轴需将
最小机械 tick 对齐到该姿态，X 轴需将机械中点对齐到该姿态。完整操作命令、文件格式和限制见
[HAL 电机中心零位标定](../../docs/4-hal_motor_zero.md)。

## Execution and stop behavior

The control thread owns the ESP32 serial device and submits joint targets to the
servo bus worker, which exclusively owns the Feetech SDK and servo serial port.
The receive callback only validates and merges named targets. A full command is
validated before any target is updated. Each tick queues pending joint writes
before writing fan outputs, without waiting for SDK execution. The servo worker
polls feedback between write tasks using the configured SDK I/O timeout.

A disabled command, invalid command, stream timeout or stale running fan stops
further joint motion writes and zeros every fan. Unmentioned fan commands have
their own watchdog; traffic for other devices cannot keep a stale fan running.
Joint targets pending in the controller are discarded. Requests already queued
for the servo worker may still execute before their deadlines, and commands
already received by a servo may finish. HAL does not replace them with
current-position holds or torque-off writes.

Failures observed by the controller latch FAULT, try to zero fans, and close the
devices. Recovery requires a process restart after addressing the cause. The
ESP32 retains its independent 100 ms watchdog. Queue rejection faults the controller immediately.
Open-loop submission does not report later device errors or ACK timeouts to the
caller. A worker transport failure invalidates the runtime and feedback caches;
the controller observes it through subsequent submissions or feedback checks.
Compatible controller requests may use `SyncWritePosEx`, which has no per-servo
ACK. Diagnostic writes wait for ACKs and report execution errors. An ACK confirms
command reception, not movement or arrival.

## Run in Docker

Build and source as described in [the App README](../fan_robot_app/README.md).

```bash
fan_robot_hal --validate-config
# Set "backend": "mock" in this configuration for virtual hardware.
fan_robot_hal --config /path/to/mock-hal.toml
```

For `"backend": "real"`, complete physical zero/limits/LUT configuration and map
serial devices into the container before running:

```bash
fan_robot_hal --config /path/to/calibrated-hal.toml
```

The default configuration is loaded from the ament share directory. An optional
`zenoh.config_path` supplies a deployment-specific Zenoh JSON5 file; the default
is peer discovery. No explicit peer address is required.

The build always includes the pinned Feetech dependency and both backends;
backend selection does not require recompilation.

## Feedback

`HalState` includes the runtime state and fault, mock indicator, command stream,
accepted/applied sequence, named joint feedback and its validity/age, named fan
targets and write status. `servo_write_batches` counts batches whose targets were
all accepted for enqueue; it does not confirm serial transmission or actuator
execution. Fan write counters count successful local UART writes. ESP32 provides
no actual RPM or execution ACK.
The App watchdog is independent of this telemetry.

Native tests exercise runtime backend selection and controller behavior, and use
pseudo-terminals for the real serial adapter, per-motor SDK writes and ESP32 encoder.
Servo bus tests cover concurrent callers, serialized feedback/write transactions,
independent motor feedback and recovery, startup failures, close/reopen, ACK
errors/timeouts and blocked writes during calibration. Zero-calibration tests cover file loading,
sampling, and the real calibration CLI with a six-servo pseudo-terminal emulator,
including torque readback, cancellation and preservation of previous results.
The Python integration test runs separate App
and mock HAL processes with an actual Zenoh publisher, checks discovery and
messages, and checks both upstream loss and abrupt App termination.
