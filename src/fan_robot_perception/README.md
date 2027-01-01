# fan_robot_perception

Before starting a camera or its network preview, read the
[project safety instructions](../../README.md#运行前安全说明).

Pure C++17 camera perception for locating the configured object. The runtime
keeps two selectable measurement paths:

- `apriltag`: OpenCV detects and refines tag corners, square PnP recovers the
  marker pose, and a calibrated rigid transform converts it to `fan_robot_world`.
- `ball_silhouette`: OpenCV removes lens distortion, segments the configured
  ball color in HSV, fits the ball silhouette, and recovers XYZ from the known
  ball diameter and calibrated camera intrinsics.

Both paths implement the `PerceptionSource` virtual interface, feed the same
constant-velocity Kalman tracker, and publish the same position/velocity
observation contract. `make_perception_source(config)` selects the derived
implementation from `perception.method`.
Observations are encoded as MessagePack from
`fan_robot_msg/msg/TrackedObservation.idl` and published over Zenoh with
`application/msgpack` on `fan_robot/rl/eval/ball_position` by default.

Detection is lifecycle controlled through `PerceptionControl` on
`fan_robot/perception/control`; JPEG debug publication is independent. The
runtime starts with detection disabled, resets the tracker on enable edges,
publishes `valid=false` while disabled, and reports actual detection/camera
state through `PerceptionState` on `fan_robot/perception/state`. A control
timeout disables detection and clears the tracker while allowing camera capture
to continue for debug preview.

No Python runtime is used by this package.

## Dependencies

- CMake 3.22 or newer and a C++17 compiler
- ROS 2 with `ament_cmake` and `ament_index_cpp`
- OpenCV 4.7 or newer development libraries with `aruco`, `calib3d`, `imgcodecs`,
  `imgproc`, `video`, and `videoio`
- `nlohmann_json` 3.10 or newer
- toml++ 3.3 or newer (`libtomlplusplus-dev`)
- `fan_robot_idl_interpreter` and the schemas installed by `fan_robot_msg`
- cpp-httplib 0.18 or newer (the Debian trixie package is supported)
- Zenoh C/C++ 1.8 for the runtime executable

On Debian or Ubuntu, install OpenCV with `libopencv-dev`. CMake can fetch the
pinned JSON and Zenoh dependencies when they are not installed.
OpenCV is not fetched because building the complete library as a nested
dependency is too expensive and makes camera backend selection implicit.

## Build

```bash
colcon build --packages-up-to fan_robot_perception \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select fan_robot_perception
colcon test-result --verbose
```

Core code, calibration tools, and tests can be built without Zenoh:

```bash
cmake -S src/fan_robot_perception -B build/fan_robot_perception_core \
  -DFAN_ROBOT_PERCEPTION_BUILD_RUNTIME=OFF
cmake --build build/fan_robot_perception_core -j
ctest --test-dir build/fan_robot_perception_core --output-on-failure
```

## Select the perception method

The installed default is `ball_silhouette`. Select AprilTag with:

```toml
[perception]
method = "apriltag"
```

Select the marker-free ball path with:

```toml
[perception]
method = "ball_silhouette"
```

The ball path uses the `ball` section in `config/default.toml` as its preset:

```toml
[ball]
diameter_m = 0.04
hsv_lower = [0.0, 0.0, 140.0]
hsv_upper = [179.0, 160.0, 255.0]
morphology_kernel_size = 3
min_radius_px = 3.0
max_radius_px = 300.0
min_circularity = 0.55
```

When `ball_calibration_path` points to an existing calibration file, its
measured diameter and calibrated HSV, radius, and circularity values override
the corresponding preset values. Other settings, including
`morphology_kernel_size`, continue to come from the main configuration.

HSV values are OpenCV ranges (`H=0..179`, `S/V=0..255`). Tune the range from
recorded images of the final ball, background, lighting, and protective cover.
Hue ranges may wrap across red: for example, `hsv_lower[0]=170` and
`hsv_upper[0]=10` selects `170..179` and `0..10`.
The detector selects the largest external contour within the configured radius
range and circularity threshold. A colored dot can help segmentation, but its
position is not used as the ball center; the complete silhouette is used so
ball rotation does not change the measurement.

`ball_silhouette` reports position only. Its observation has
`orientation_valid=false` because a sphere has no observable controlled
orientation in this method.

## AprilTag marker

The AprilTag dictionary, numeric `marker_id`, and physical side length are
configured in `config/default.toml`. `side_length_m` is the measured outer black
square, excluding the surrounding white margin. Measure the printed marker
instead of relying on printer scaling.

The detector uses subpixel corner refinement and a lower candidate-size threshold
for small markers, keeping the per-frame processing cost low enough for a 60 Hz
camera. This improves the far end of the working range, but it cannot recover a
marker whose modules occupy less than roughly one to two pixels. For longer
range, increase the printed marker size or use a narrower-FOV camera/higher
native resolution; digital enlargement does not add detail.

`marker_from_object` maps coordinates in the object frame into the AprilTag
frame. Its translation must therefore describe the physical offset from the
object origin to the marker plane. The default identity is only suitable when
the desired position is the center of the AprilTag itself. In TOML, write this
rigid transform as `[x, y, z, qw, qx, qy, qz]`.

For a ping-pong ball, a flat AprilTag on the curved surface and uncontrolled ball
rotation can make the marker unavailable. Validate detection coverage on the
physical object before using this source for closed-loop control.

## Calibration

Calibrate with the final resolution, focus, protective cover, and mechanical
camera mounting. By default the camera frame is also the world frame, so camera
calibration writes an identity `world_from_camera` transform with
`world_calibrated` set to `true`. The runtime refuses to start until the camera
intrinsics are calibrated and the configured image size matches the
calibration.

Calibration data is stored outside the package at `~/calibration.toml`. Both the
runtime and camera calibration tool obtain this location from
`config/default.toml`; change `calibration_path` there when using another
writable data directory. Passing `--output` to the camera calibration tool
overrides the configured path. Optional world calibration reads and updates the
same file when the application needs a world frame different from the camera
frame.

The marker-free ball path does **not** require a QR code or an AprilTag attached
to the ping-pong ball. It requires three independent calibration inputs:

1. Camera intrinsics and lens distortion from the checkerboard procedure below.
2. The physical ball diameter in `ball.diameter_m` (measure the ball; do not
   infer it from one image).
3. `world_from_camera` when the output frame must differ from the camera frame.

The existing world calibration tool uses a separate, rigid reference AprilTag
board. That board defines the robot/world frame; it is not attached to the ball
and does not participate in silhouette detection. If the camera frame itself is
the world frame, keep the identity transform and no reference AprilTag is
needed. For better accuracy, validate the diameter-to-depth model by holding the
unmarked ball at known distances and comparing pixel diameter with distance.
This is a scale/geometry check, not a QR-based pose calibration.

### Checkerboard capture

`fan_robot_capture_board` records the calibration images with the same camera
configuration the runtime uses, so the calibrated resolution cannot drift from
the deployed one. It opens the camera through `camera` in `config/default.toml`,
which defaults to `/dev/350hz-camera` at 1280x720 and 250 Hz using MJPEG.
`camera.auto_exposure` selects V4L2 aperture-priority exposure; on this camera
automatic exposure can lower the actual frame rate to about 180 Hz in dim
scenes. To hold 250 Hz, set `camera.auto_exposure` to `false` and choose a
short fixed `camera.exposure` (for example `10.0`, in the camera's 100 us
units). `camera.disable_dynamic_framerate` remains `false` because this camera
does not accept that optional UVC control. The tool then detects the board
configured in `config/camera_calibration.toml`, and saves a
frame only when the board is fully visible and the corners moved at least
`--min-shift-px` from the previously saved frame. The process also serves a
read-only monitor on all interfaces at port `8002`; open
`http://<robot-ip>:8002` to see the annotated live preview, rejection reason,
progress, latest saved file, and remaining timeout. The PNG files written to the
output directory always contain the unannotated original frames.

```bash
fan_robot_capture_board --output calibration/camera --count 20
```

Useful overrides:

- `--device /dev/video2` selects another node without editing the config. An
  Intel RealSense D405 exposes several nodes and only the colour node delivers
  frames here; confirm with `v4l2-ctl --list-devices`.
- `--min-shift-px`, `--min-interval-ms` control how different consecutive saved
  poses must be.
- `--timeout-s` bounds the session; it exits non-zero if the requested count is
  not reached.
- `--web-port PORT` changes the monitor port (valid range `1`–`65535`); the
  default is `8002`. The page is read-only: capture parameters remain command
  line options. Container deployments must map the selected port and allow it
  through the robot firewall. After capture succeeds or fails, the final page
  remains available for about three seconds and then the process exits.
- `--no-board-check` saves every frame, which is only useful when debugging the
  camera itself. The web page explicitly reports that board detection is
  disabled.

Move and tilt the board slowly between saves and cover the image corners as
well as the centre. Fix the exposure in `camera.exposure` before capturing so
brightness does not change between frames.

### Camera intrinsics

Calibration needs at least ten sharp checkerboard images spanning the image
area and a range of tilts and distances. Configure the checkerboard in
`config/camera_calibration.toml`: `columns` and `rows` are counts of inner
corners, and `square_size_m` is the measured square edge. The installed default
configuration is used when `--config` is omitted.

```bash
fan_robot_camera_calibration \
  --config src/fan_robot_perception/config/camera_calibration.toml \
  --images calibration/camera
```

The reported camera RMS should normally be below `0.5 px`. Inspect the input
images and board measurements rather than accepting a high-error calibration.

### Optional world extrinsics

Place a large reference AprilTag at a measured pose in `fan_robot_world`,
capture one image, and provide the transform from reference marker coordinates
to world coordinates. Roll, pitch, and yaw use radians and compose as
`Rz * Ry * Rx`. Skip this step when the camera frame is the intended world
frame.
The printable [80 mm world reference AprilTag](../../calibration_asset/world_reference_apriltag_36h11_id0_80mm.svg)
uses dictionary `36h11` and ID `0`. Print it at 100% / actual size and verify the
included 100 mm scale before mounting it flat on a rigid surface. The printable
[10 mm target AprilTag sheet](../../calibration_asset/target_apriltag_36h11_id1_10mm.svg)
contains six ID `1` copies matching the default runtime configuration.

```bash
fan_robot_world_calibration \
  --image calibration/world.png \
  --calibration ~/calibration.toml \
  --output ~/calibration.toml \
  --dictionary 36h11 --marker-id 0 --marker-size-m 0.080 \
  --world-x 0 --world-y 0 --world-z 0 \
  --world-roll 3.141592653589793 --world-pitch 0 --world-yaw 0
```

The example roll is only illustrative for a downward-facing marker. Measure
the installed marker axes and supply the actual transform.

The calibration file stores `world_from_camera` as seven values in the order
`[x, y, z, qw, qx, qy, qz]`: translation in metres followed by a unit
quaternion. When the world frame is defined to be the camera frame, use
`[0, 0, 0, 1, 0, 0, 0]` and set `world_calibrated` to `true`; the runtime still
expects this fixed transform to be present.

### Ball silhouette calibration

After camera and optional world calibration, fix the unmarked ball at measured
XYZ positions throughout the working volume and save one or more frames at each
position. Copy `config/ball_calibration_samples.example.json` and replace its
image paths and `world_position_m` values with the measurements. Relative image
paths are resolved from the sample manifest, not the current directory.

Measure the physical ball diameter with calipers and pass that value explicitly:

```bash
fan_robot_ball_calibration \
  --config src/fan_robot_perception/config/default.toml \
  --samples calibration/ball/samples.json \
  --diameter-m 0.03996 \
  --output-config calibration/ball/ball_calibration.toml \
  --report calibration/ball/report.json \
  --preview-dir calibration/ball/previews
```

The tool uses each known XYZ and the calibrated `world_from_camera` to project a
safe interior region of the ball into the undistorted image. It derives an HSV
range from those foreground pixels, runs the same `BallDetector` and geometry as
the runtime, and writes:

- a minimal ball calibration file containing only the measured diameter and
  calibrated HSV, radius, and circularity limits;
- a JSON report containing detection rate, per-axis RMSE/MAE/max error, 3D RMSE,
  every detected centre/radius/circularity, and every XYZ residual;
- undistorted preview PNGs, with the expected circle in yellow and the detected
  contour circle in green.

Set `ball_calibration_path` in the main configuration to this output file and
select `perception.method=ball_silhouette`. The remaining runtime settings stay
in the main configuration instead of being duplicated in the calibration file.

At least three samples must be listed and at least three must be detected before
a calibration file is written. Each expected silhouette must be fully inside the
calibrated image. Use substantially more samples spanning centre,
edges, near/far distances, lighting, exposure, and the final protective cover.
Pass `--keep-config-hsv` to evaluate hand-tuned HSV bounds without replacing
them. A hue recommendation may have a lower value greater than its upper value;
that represents a valid range wrapping through hue zero.

The report includes `diagnostic_effective_diameter_m` only to expose systematic
scale error. It never replaces the caliper measurement in `ball.diameter_m`.
Review the preview images and error distribution before deploying the generated
config; a low aggregate RMSE must not hide a position-dependent edge bias.

Ball image capture is a separate step. By default it reads the installed
`ball_calibration_preset.toml` through the ament index. It automatically saves a
frame when the configured AprilTag is detected and its pose passes the
reprojection threshold. The default target is `5` frames per pose across `15`
poses; pass `--count N` to override the total frame count.

For example, capture frames automatically from the configured fixture:

```bash
fan_robot_ball_capture \
  --output calibration/ball/images \
  --web-port 8003
```

The web page is read-only and shows the live image, detection state, and
progress. The generated `meta.json` records each filename, Tag corners,
`camera_from_marker`, and reprojection error; offline calibration combines this
with `marker_from_ball` from the preset to compute the ball position.

## Run

By default, the runtime resolves `config/default.toml` from the installed
`fan_robot_perception` package share directory through the ament index. Pass
`--config PATH` only when overriding that installed configuration.

Validate configuration without opening the camera or Zenoh:

```bash
fan_robot_perception --validate-config
```

Print a compact observation status line locally without publishing:

```bash
fan_robot_perception --no-zenoh
```

Publish over Zenoh:

```bash
fan_robot_perception
```

The same Zenoh session exposes a JPEG publication switch as a queryable on
`fan_robot/perception/debug/camera`. The query payload uses
`JpegPublicationRequest.idl`, and the reply uses `JpegPublicationState.idl`;
both are MessagePack with the Zenoh encoding `application/msgpack`.

While enabled, each normal observation publication keeps its MessagePack payload and
adds the current camera frame as a JPEG Zenoh attachment. While disabled, the
runtime neither copies nor encodes camera frames and observation publications
have no attachment. Configure the switch key and JPEG quality with
`zenoh.image_service_key` and `zenoh.image_jpeg_quality` in
`config/default.toml`.

Valid observations include `position`, `velocity`, a flattened 6x6 covariance,
measurement age, and reprojection error. A freshly accepted AprilTag pose also
includes `orientation` as `[qw, qx, qy, qz]` with `orientation_valid=true`.
Brief detection gaps use position filter prediction but set
`orientation_valid=false`; after `filter.max_prediction_ms`, the package
publishes `valid=false`. Fixed-size state arrays remain present in the IDL
message and consumers must use the validity flags before reading them.

The current `fan_robot_rl_eval` subscriber consumes the `position` field and
rejects `valid=false`, but retains its last valid sample indefinitely.
Closed-loop hardware use still requires the consumer to enforce observation
age; the perception producer cannot make an old consumer discard cached state.
