# fan_robot_msg

Shared `fan_robot_idl` schemas for communication between fan robot packages.
Payloads are encoded as MessagePack with `fan_robot_idl_interpreter` and use
the Zenoh encoding `application/msgpack`.

The installed schemas are:

- `FanCommand.idl`: RL fan strengths and world-frame jet directions for App.
- `HalCommand.idl`: `enabled`, named joint angles and fan strengths for HAL. Torque policy belongs to HAL.
- `HalState.idl`: HAL state, named feedback, per-axis torque confirmation, target strengths and local write status.
- `PerceptionControl.idl` / `PerceptionState.idl`: lifecycle-controlled detection enable and runtime confirmation.
- `RobotState.idl`: App lifecycle state and `ready`/`tracking` phase.
- `ActuatorCommand.idl`: legacy angle command schema; the new App does not subscribe to it.
- `TrackedObservation.idl`: filtered perception observation.
- `JpegPublicationRequest.idl`: desired JPEG attachment state.
- `JpegPublicationState.idl`: resulting JPEG attachment state.

Consumers locate `share/fan_robot_msg/msg/<Message>.idl` at runtime with
`ament_index_python` or `ament_index_cpp`.

Define every new cross-process message here before adding its Zenoh key. The
lifecycle keys are `fan_robot/hal/command`, `fan_robot/hal/state`,
`fan_robot/perception/control`, `fan_robot/perception/state`,
`fan_robot/app/state`, and `fan_robot/rl/eval/ball_position`.

```bash
colcon build --packages-select fan_robot_idl_interpreter fan_robot_msg
source install/setup.bash
```
