# fan_robot_perception_debug_tools

Before sharing camera frames over the dashboard, read the
[project safety instructions](../../README.md#运行前安全说明).

`fan_robot_perception_debug_tools` is a C++17 Zenoh subscriber and read-only
browser dashboard for the MessagePack observations published by
`fan_robot_perception::ObservationPublisher`. It decodes
`fan_robot_msg/msg/TrackedObservation.idl`, enables the perception JPEG
publication switch, and serves JPEG attachments received with observations to
the browser.

The dashboard shows:

- live XY, XZ, and YZ trajectories in `fan_robot_world`;
- the latest camera frame with recognized X/Y/Z and quaternion overlay;
- measured versus filter-predicted samples and the current velocity vector;
- position, velocity, validity, timing, and reprojection diagnostics;
- position/velocity standard deviations from the flattened 6x6 covariance;
- quaternion, receive/reject counts, and the decoded observation.

The page and all JavaScript are served by the executable itself. It does not
load assets from the internet and it does not use a Python runtime.

## Build

From the repository root:

```bash
colcon build --packages-select fan_robot_perception_debug_tools \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.sh
colcon test --packages-select fan_robot_perception_debug_tools
colcon test-result --verbose
```

In the repository development container, expose the viewer port and run the
same commands with:

```bash
docker compose up -d --build --force-recreate dev
docker compose exec dev bash
cd /app
colcon build --packages-select fan_robot_perception_debug_tools \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.sh
```

## Run

Start the perception publisher, then start the viewer:

```bash
fan_robot_perception
fan_robot_perception_debug_tools
```

Open `http://127.0.0.1:8003` locally or
`http://<robot-ip>:8003` from another machine on the same network.

The default subscription key is `fan_robot/rl/eval/ball_position`, matching
`fan_robot_perception/config/default.toml`. The default JPEG publication switch
key is `fan_robot/perception/debug/camera`. Common overrides are:

```bash
fan_robot_perception_debug_tools \
  --port 8003 \
  --key fan_robot/rl/eval/ball_position \
  --image-service-key fan_robot/perception/debug/camera \
  --zenoh-mode client \
  --zenoh-connect tcp/127.0.0.1:7447
```

Use `--zenoh-config PATH` for a Zenoh JSON5 configuration file,
`--zenoh-listen ENDPOINT` in peer mode, `--history-size N` to change retained
trajectory length, `--image-timeout-ms MS` to change the switch query timeout,
and `--stale-after-ms MS` to change the stale-stream threshold. The viewer
periodically sends a MessagePack `JpegPublicationRequest` with `enabled=true`
while connected and sends `enabled=false` when it shuts down cleanly.

To inspect the browser UI without a camera or Zenoh peer:

```bash
fan_robot_perception_debug_tools --demo
```

The HTTP service listens on all interfaces by default. It has no authentication
or TLS and is intended for a trusted development network only. Pass
`--host 127.0.0.1` to restrict it to local access.
