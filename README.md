# fan-robot-rl

JAX-based RL stack for the three-EDF ping-pong ball levitation MVP described in
the [MVP design](docs/mvp-rl.md).

The current implementation is a first engineering baseline:

- batched JAX simulation for a single 3D ball;
- 9D continuous action space: three fan throttles plus two gimbal axes per fan;
- JAX/Optax PPO implementation;
- action post-processing and safety checks;
- rollout logging, evaluation, replay plotting, and policy export;
- Docker Compose GPU image for reproducible JAX training.

The parameterized OpenSCAD base for the physical MVP is in
[`mechanical/`](mechanical/README.md). It places three EDF stations at
`120 deg` spacing and provides a two-axis cradle for each fan. The mechanical
README records the physical mounting radius. The MVP controller can keep the
mechanical axes at their calibrated zero pose while using the documented
continuous three-throttle action.

The aerodynamic model is intentionally marked as a placeholder. L2/L3/L4 calibrated randomization ranges are not hard-coded before bench identification.

## License / 许可

Project-owned source covered by [PolyForm Noncommercial 1.0.0](LICENSE) is
source-available for purposes permitted by that license. It is outside the
OSI-approved open-source license list. The relevant rightsholders retain
ownership. Commercial use outside an existing grant requires separate
authorization from the relevant rightsholders. The [official terms][polyform]
govern use, changes and redistribution. The
[third-party license notes](THIRD_PARTY_NOTICES.md) cover existing package
declarations, third-party terms, and the status of drawings and other assets.

本项目自有且适用 [PolyForm Noncommercial 1.0.0](LICENSE) 的源码采用非商业
源码可用授权，属于 OSI 批准的开源许可清单之外。权利归各相应权利人所有。
现有授权未覆盖的商业用途须向相应权利人另行取得授权。使用、修改及再分发
以[官方许可全文][polyform]为准。既有包许可、第三方条款及图纸等素材的状态
见[第三方许可说明](THIRD_PARTY_NOTICES.md)。

In the public repository, report bugs or request features through
[GitHub Issues][issues] and propose changes through [pull requests][pulls].
For commercial licensing inquiries, contact the relevant rightsholders
through the repository maintainers.
请通过公开仓库的 [GitHub Issues][issues] 反馈问题或建议，通过
[Pull Requests][pulls] 提交修改。商业授权可通过仓库维护者联系相应权利人。

[polyform]: https://polyformproject.org/licenses/noncommercial/1.0.0
[issues]: https://github.com/IIMFINE/fan-robot-public/issues
[pulls]: https://github.com/IIMFINE/fan-robot-public/pulls

## 运行前安全说明

Start with offline evaluation and a mock HAL on an isolated test network. Keep
actuators disconnected during the mock run. Before powering real hardware,
complete calibration, secure the test rig, and verify a physical emergency stop
that cuts actuator power independently of software.

- Compose 的 `dev` 使用 `privileged: true`、`network_mode: host`，
  将宿主的 `/dev` 和项目目录分别挂载到 `/dev` 和 `/app`，并请求全部
  NVIDIA GPU。容器能接触宿主设备和网络。请仅在受信任的 Linux 主机和隔离
  的测试网络中运行，先断开执行器电源及控制串口，避免发现同网段的真实
  App/HAL Zenoh 节点。
- App Web 默认监听 `0.0.0.0:8080`，通过未鉴权的 HTTP 控制启停。
  首次仅在本机操作，可通过 `--app-config` 提供将 `[web].host` 设为
  `127.0.0.1` 的配置。Feetech 调试工具也提供设备控制，感知预览和
  WebAgg 回放可能对网络提供画面或数据。仅让可信操作者访问这些服务，
  禁止向公网转发，且仍须隔离 Zenoh 控制网络。
- 首次评估使用下文的离线参数。首次联调只启动 `fan_robot_hal --mock`，
  先检查 App 与 HAL 的模拟链路。默认 HAL 是 `real`，启动时会访问串口。
  仅将个别轴设为 mock 时，真实后端仍会连接 ESP32。激活 App 会使 App
  控制链进入准备阶段，并可能启用低风力输出；保持实体执行器断电。
- 启用真实设备前，按 [HAL 零位标定](docs/4-hal_motor_zero.md) 实测机械
  端点和零位，核对串口、轴方向、限位、风扇通道和 ESC 标定，确认 App 的
  预备风力适用于实物。使用感知前完成相机和目标标定。固定台架和机构，
  保留 EDF 进出风口防护，清空运动范围，安排现场操作者，并在上电前确认
  可独立切断执行器电源的物理急停有效。Web 关闭、进程退出和软件看门狗
  都不能替代物理急停。

## Code formatting

This project does not use or require any automated code formatting tool. Do not
run or add code formatters as part of the development workflow; preserve the
surrounding code style manually when making changes.

## Clone / 获取源码

Clone the public repository and enter the project directory.
克隆公开仓库并进入项目目录。

```bash
git clone https://github.com/IIMFINE/fan-robot-public.git
cd fan-robot-public
```

## 开发方式

本项目按 `ament` package 组织，开发和验证时使用 `colcon` 构建，并在构建后
加载工作空间环境：

```bash
colcon build --symlink-install --packages-up-to <package_name>
source install/setup.bash
```

新增或修改的资源文件必须在对应 package 的 `CMakeLists.txt` 或
`setup.py`/`setup.cfg` 中声明安装位置。**运行时查找默认配置文件时，必须通过
ament package index 查找 package 的 share 目录**，不能依赖当前工作目录、
`__FILE__`、源码相对路径或写死的 `build/`、`install/` 路径。

C++ 代码使用 `ament_index_cpp`：

```cpp
#include <ament_index_cpp/get_package_share_directory.hpp>

const auto config_path =
    std::filesystem::path(
        ament_index_cpp::get_package_share_directory("fan_robot_perception")) /
    "config" / "default.toml";
```

Python 代码使用 `ament_index_python.packages.get_package_share_directory`。
命令行显式传入的配置路径可以覆盖默认配置，但未显式传入时仍必须通过
上述 ament package 方式定位。这样从源码工作空间、安装空间和部署环境启动
时，都使用同一套资源查找规则。

## Usage inside dev

HAL、App、Perception 的运行配置、标定预设和零点/相机/球标定结果使用 TOML。
RL 的环境、训练、安全和随机化配置同样使用 TOML，`include` 按相对路径递归合并。

首次启动需要 Linux 上的 Docker Engine、Compose v2、支持 GPU 的 NVIDIA
驱动和 NVIDIA Container Toolkit。`dev` 即使使用 CPU 版 JAX 仍申请 GPU。
镜像首次构建会下载 apt、Python、Rust、ESP-IDF 和 Zenoh 依赖。Compose 不会
创建声明为 external 的 Python 卷。首次运行时先创建它（同名卷已存在时会复用）。

```bash
docker volume create fan_robot_python_deps
docker compose up -d --build dev
docker compose exec dev bash
# The following commands run inside dev.
cd /app
colcon build --packages-select fan_robot_idl_interpreter fan_robot_msg
. install/setup.sh
export JAX_PLATFORM_NAME=cpu JAX_PLATFORMS=cpu
fan-robot-train --config src/fan_robot_rl/configs/train/ppo.toml
fan-robot-eval --checkpoint runs/ppo/latest_policy.npz --episodes 2 \
  --no-zenoh --no-ball-position-sub --rollout runs/ppo/eval_rollout.npz
fan-robot-replay --rollout runs/ppo/eval_rollout.npz --output runs/ppo/replay.png
fan-robot-replay --rollout runs/ppo/eval_rollout.npz --output runs/ppo/final_landing.png --final-only --elev 25 --azim -55
```

The first evaluation needs a checkpoint from training. The flags above disable
both fan-command publication and the live ball-position subscription. For
evaluation on the isolated mock chain, Zenoh-enabled eval uses the installed
`fan_robot_msg/msg/FanCommand.idl` through
`fan_robot_idl` and publishes MessagePack on `fan_robot/rl/fan_command`. The current
policy action space and checkpoints are unchanged: eval converts its aerodynamic
gimbal parameters into world-frame jet directions before publication.

```text
Perception -> RL -> fan_robot_app -> fan_robot_hal -> STS3215 / ESP32
```

App solves the lower Y / upper X joint angles from directions. The calibrated
control zero points horizontally inward. HAL maps named axes to motor IDs and
encoder ticks, and named fans to ESP32 channels. The public HAL command contains
names, radians and normalized strengths; hardware IDs stay in HAL configuration.
See [App](src/fan_robot_app/README.md), [HAL](src/fan_robot_hal/README.md) and the
[architecture](docs/2-fan_robot_hal_architecture.md).

Zenoh defaults to peer automatic discovery, with no fixed App address or port.
Use `--zenoh-key` / `--ball-position-key` to select key expressions and
`--zenoh-config` for deployment-specific Zenoh JSON5 settings. `--no-zenoh`
disables fan command publication. The old `--zenoh-connect` option is replaced by
that optional configuration file. Perception observations remain on
`fan_robot/rl/eval/ball_position`.

Compose provides a single `dev` service. Build App and HAL inside `dev` using
the [App build instructions](src/fan_robot_app/README.md#build-and-run-in-docker).
Open two shells with `docker compose exec dev bash`, source
`/app/install/setup.sh` in each, and run `fan_robot_app` and
`fan_robot_hal --mock` separately to validate the chain.
The real HAL requires measured limits and real zeros from `zero_calibration_path`.
The [zero calibration tool](docs/4-hal_motor_zero.md) measures each joint's two
mechanical stops. Y-axis references use the minimum tick as `min_angle_rad`; X-axis
references use the endpoint midpoint as `0 rad`.
Stopping sends zero fan strengths and stops new servo motion writes; already
received servo goals may complete.

The pure C++ perception runtime under `src/fan_robot_perception` selects either
configured AprilTag PnP or marker-free ball-silhouette XYZ estimation through a
virtual `PerceptionSource`, then filters position and velocity and publishes the
result on the ball-position Zenoh key. See
`src/fan_robot_perception/README.md` for build, calibration, and runtime usage.

## 相机内参标定

相机标定分为“采集棋盘图片”和“根据图片计算内参”两步。
在 `dev` 中进入 `/app`，先运行
`colcon build --packages-up-to fan_robot_perception` 并加载 `install/setup.sh`。
`fan_robot_camera_calibration --images DIR` 不会打开相机拍照；它只会扫描
`DIR` 中已有的 `.png`、`.jpg`、`.jpeg` 或 `.bmp` 文件。因此不要把 `/app`
作为图片目录，应该使用专门的目录，例如 `/app/calibration/camera`。

### 1. 准备棋盘

使用 [calibration_asset/checkerboard_9x6_20mm.svg](calibration_asset/checkerboard_9x6_20mm.svg)
打印棋盘，打印比例必须是 100%。默认配置表示棋盘有 `9 x 6` 个内角点，
每个方格边长为 `20 mm`，对应
`src/fan_robot_perception/config/camera_calibration.toml`。如果使用了不同的
棋盘，必须先修改该 TOML 中的 `columns`、`rows` 和 `square_size_m`。

### 2. 采集图片

在相机已经映射到容器的情况下执行：

```bash
cd /app
mkdir -p calibration/camera

fan_robot_capture_board \
  --config /app/src/fan_robot_perception/config/default.toml \
  --board-config /app/src/fan_robot_perception/config/camera_calibration.toml \
  --output /app/calibration/camera \
  --count 20
```

采集时使用最终运行时的分辨率、焦距、保护罩和安装位置。缓慢平移、倾斜和
改变棋盘距离，让棋盘覆盖画面中央及四角；棋盘必须完整出现在画面中。程序
默认每隔一段时间保存一张，并要求相邻保存帧有足够的角点位移。保存前会按
标定程序的严格检测条件复检编码后的 PNG，复检失败的帧不会写入或计数。可以打开
`http://<机器人IP>:8002` 查看检测状态；`dev` 使用 host 网络，无需额外映射端口。

如果默认相机设备不正确，先查看设备：

```bash
v4l2-ctl --list-devices
fan_robot_capture_board \
  --config /app/src/fan_robot_perception/config/default.toml \
  --board-config /app/src/fan_robot_perception/config/camera_calibration.toml \
  --device /dev/video2 \
  --output /app/calibration/camera \
  --count 20
```

### 3. 计算相机内参

确认目录中已经有至少 10 张图片（建议 15 至 20 张），然后执行：

```bash
find /app/calibration/camera -maxdepth 1 -type f \
  \( -iname '*.png' -o -iname '*.jpg' -o -iname '*.jpeg' -o -iname '*.bmp' \) \
  | sort | wc -l

fan_robot_camera_calibration \
  --config /app/src/fan_robot_perception/config/camera_calibration.toml \
  --images /app/calibration/camera \
  --output ~/calibration.toml
```

所有图片必须可读且分辨率完全相同，并且每张图片都能识别完整的 `9 x 6`
内角点。程序会忽略无法读取或无法完整检测棋盘的图片；如果有效图片少于
10 张，就会报告 `at least ten usable calibration images are required`。
标定成功后会打印使用的图片数量、RMS 重投影误差和输出文件路径；RMS 通常
应低于 `0.5 px`。若 RMS 较大，应检查棋盘实际尺寸、打印比例、图片清晰度、
曝光变化以及棋盘姿态覆盖范围。

`~/calibration.toml` 必须是感知运行时配置中的 `calibration_path` 所指向的
同一个文件。使用 Docker 时，请把该文件放在持久化挂载目录中，避免删除容器
后丢失标定结果。默认将相机坐标系直接作为 `fan_robot_world`，因此相机内参
标定会同时写入单位 `world_from_camera` 变换并将 `world_calibrated` 设为
`true`；只有需要独立世界坐标系时才需要继续执行外参标定。

The ball position publisher must send a world-frame JSON sample in this form;
the latest valid sample replaces `EnvState.position` immediately before policy
inference:

```json
{"position": [0.01, -0.02, 0.18]}
```

## Docker

The default Compose build skips the CUDA 12 JAX extra. Set
`INSTALL_CUDA_JAX=true` while building to install it under `/opt/venv`. The host
needs a working NVIDIA driver and NVIDIA Container Toolkit for the GPU-enabled
`dev` container. Training, evaluation, replay, App, HAL and tests all run in `dev`.

```bash
docker compose up -d --build dev
docker compose exec dev bash
# Inside dev, after building the workspace as described above:
cd /app
. install/setup.sh
export JAX_PLATFORM_NAME=cpu JAX_PLATFORMS=cpu
fan-robot-train --config src/fan_robot_rl/configs/train/ppo.toml --run-dir runs/docker_debug
fan-robot-eval --config src/fan_robot_rl/configs/train/ppo.toml \
  --checkpoint runs/docker_debug/latest_policy.npz --episodes 4 \
  --no-zenoh --no-ball-position-sub --rollout runs/docker_debug/eval_rollout.npz
fan-robot-replay --rollout runs/docker_debug/eval_rollout.npz --final-only --web --web-host 127.0.0.1 --web-port 8988
```

The external `fan_robot_python_deps` volume is mounted at `/opt/venv`; an existing
volume takes precedence over packages stored at that path in the image.
When reusing an older volume, update it from a host shell as the container's
root user, which can write the image-created Python environment:

```bash
docker compose exec --user root dev /opt/venv/bin/python -m pip install -e '/app/src/fan_robot_rl[dev]'
```

Use the `[dev,cuda12]` extras and omit the CPU overrides for the CUDA setup.

Outputs are written under `runs/`.

The App/HAL/Perception lifecycle is controlled through the App web page on port
8080. Cross-process lifecycle messages are defined in `fan_robot_msg`, encoded
by `fan_robot_idl`, and transported with Zenoh. Training, evaluation, replay and
tests run in Docker; use the `fan-robot-dev` container and its `/opt/venv`
Python environment.
Open `http://localhost:8988` after starting `fan-robot-replay` in `dev`. The page is Matplotlib's
WebAgg backend for the same mplot3d replay view, so drag in the browser to rotate
the 3D axes. Run the `fan-robot-eval` command again in another `dev` shell and refresh the page to
inspect the latest rollout.
