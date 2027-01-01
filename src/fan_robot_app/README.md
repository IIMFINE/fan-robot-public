# fan_robot_app

C++ application that converts three world-frame jet directions into named joint
angles for `fan_robot_hal`. It has no serial ports or Feetech SDK dependency.

```text
RL -- FanCommand / Zenoh --> App -- HalCommand / Zenoh --> HAL
App -- PerceptionControl / Zenoh --> Perception
Perception -- PerceptionState + TrackedObservation / Zenoh --> App/RL
App -- RobotState / Zenoh --> RL/observers
```

The App starts in `startup` and publishes disabled, zero-fan HAL commands. A
web request to `POST /api/state` with `{"state":"active"}` starts the
activation transaction: detection is enabled, axes are confirmed at calibrated
zero, and the configured low-fan preparation output is maintained. Only after
fresh perception and RL candidate samples are confirmed does the phase become
`tracking` and RL output reach HAL. `{"state":"closed"}` cancels cached
targets, stops fans, disables detection, and unloads torque. `GET /api/state`
returns a no-cache snapshot; the default web endpoint is `0.0.0.0:8080`.

App sends `enabled` with position/fan targets. HAL decides when to enable or
disable servo torque; App only observes the resulting `HalState` feedback.

Messages are defined in `fan_robot_msg` and encoded/decoded with
`fan_robot_idl_interpreter`. The App keeps its Zenoh transport, IDL adapter,
configuration helpers and command-stream ordering in its own
`include/fan_robot_app/communication.hpp` and `src/communication.cpp`.

## Geometry and commands

The world origin is the centre of the fan layout, +X points toward fan 0, and +Z
points up. Viewed from +Z toward the origin, fans 0/1/2 lie at counterclockwise
azimuths 0/120/240 degrees.

Each fan has a lower Y joint and an upper X joint. At calibrated zero both angles
are zero: the outlet points horizontally inward and the upper X axis points up.
The App computes:

```text
direction = Rz(azimuth) Ry(-pi/2 + lower_y) Rx(upper_x) [0, 0, 1]
```

The output addresses `fan0.y`, `fan0.x`, etc. by name, with absolute radians from
that horizontal zero. It also forwards normalized fan strengths by fan name.
Motor IDs, encoder ticks, serial settings and fan calibration belong to HAL.

The App rejects singular, non-unit or unreachable directions. Invalid commands,
`enabled=false`, or 80 ms without a fresh RL command produce a disabled HAL command.
Duplicate/out-of-order samples never refresh the watchdog. Restarted publishers
must use a new `stream_id`; a new stream can take over after the old stream times
out, and retired streams cannot take control again.

## Build and run in Docker

Read the [project safety instructions](../../README.md#运行前安全说明) before starting
the privileged container or the App Web control.

```bash
docker compose up -d --build dev
docker compose exec dev bash
cd /app
colcon build --packages-up-to fan_robot_app fan_robot_hal \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPython_EXECUTABLE=/usr/bin/python3
. install/setup.sh
fan_robot_app --validate-config
fan_robot_app
```

Compose contains only the `dev` service. In another terminal, start the mock HAL
as a second process in the same container:

```bash
docker compose exec dev bash -lc '. /app/install/setup.sh && exec fan_robot_hal --mock'
```

App and mock HAL communicate through Zenoh without opening hardware serial ports.

The App package's `config/default.toml` owns its Zenoh keys, control/watchdog
parameters and fan azimuths. The HAL package's TOML owns hardware mapping,
logical axis references, angle limits and the HAL watchdog. App startup combines
both files. `--config PATH` overrides the HAL configuration and
`--app-config PATH` overrides the App configuration.
`--dry-run` subscribes and prints solved commands without publishing them to HAL.

Zenoh defaults to peer discovery. No peer IP, fixed port or router is required on
a multicast-reachable network. An optional `zenoh.config_path` loads a Zenoh JSON5
deployment configuration when explicit networking is needed.

The previous `ActuatorCommand` topic and direct serial bridge have been replaced.
Existing RL policies keep their original action space; the eval publisher converts
the policy's gimbal parameters with the actual loaded aerodynamic model before
sending `FanCommand`.

## Validation

Inside the Docker shell after sourcing the install environment:

```bash
colcon test --packages-select fan_robot_app fan_robot_hal
colcon test-result --verbose
JAX_PLATFORM_NAME=cpu JAX_PLATFORMS=cpu /opt/venv/bin/python -m pytest -q \
  tests/test_zenoh_publisher.py tests/test_control_pipeline.py \
  tests/test_eval_package.py tests/test_eval_runtime.py
```

Install/update the Python environment with
`/opt/venv/bin/python -m pip install -e 'src/fan_robot_rl[dev]'` when reusing an
older external Python volume. The dependency list includes the pinned ament
package-index Python library.
