# MVP RL 需求

> 目标：定义第一版 RL 风扇控球系统的最低可行范围。MVP 先证明三风扇气流可控、策略可训练、硬件可连续调速，不追求最终性能上限。

## 1. MVP 范围

- 使用 3 个带外壳保护的航模 EDF 涵道风扇控制一颗乒乓球在中心附近稳定悬浮。
- 被控物限定为标准乒乓球，直径约 `40 mm`，质量约 `2.7 g`，不覆盖同尺寸但明显更重的球。
- 动力验收按标准乒乓球重量计算，球重约 `0.026 N`。
- RL 策略只输出每个 EDF 涵道风扇的连续油门指令。
- MVP RL 框架不把风扇倾角纳入动作空间；如果硬件存在机械安装角，只作为固定几何参数或人工台架调整项。
- 状态输入来自独立状态估计器，不直接使用原始相机帧。
- 先完成仿真训练、离线评估和台架安全验证，再进入真机闭环。

## 2. 风扇类型要求

- 风扇选型限定为航模 EDF 涵道风扇，即无刷电机 + 多叶片叶轮 + 圆筒形涵道外壳。
- 裸露航模螺旋桨不属于 MVP 目标方案。
- 涵道外壳必须覆盖叶轮转动平面，避免叶片裸露。
- 进风口 / 出风口应具备防护网、隔离罩或等效机械保护，避免手指、线缆或乒乓球直接接触叶片。
- 外壳保护不能代替软件安全策略；仍需油门限幅、急停和上电自检。

## 3. 风扇风速要求

- 风扇的出风速度达到普通航模 EDF 涵道风扇的常见吹风速度即可。
- MVP 选型优先覆盖约 `30-50 m/s` 的出口风速量级；如果使用更大的 64-70 mm EDF，可接受约 `50-80 m/s` 的量级，但必须通过限幅控制使用。
- 动力是否足够以球所在位置的实测风速为准，不以 EDF 出口标称风速为准。
- MVP 要求球所在工作区的可控风速范围至少覆盖约 `8-20 m/s`，用于保证有足够托举乒乓球的气动力余量。
- MVP 不要求工业风机、高压气源或明显超出航模级别的气流速度。
- 选型时优先选择常见航模 ESC + 无刷电机 + EDF 涵道风扇组合，确保供电、散热和安全防护可控。
- 最终风速不靠标称值确认，必须用风速计或等效台架测试记录实际出风速度和油门映射。

## 4. 无级变速要求

- 每个风扇必须支持无级变速，而不是只有固定档位。
- 控制接口应能接收连续油门指令，例如归一化油门 `u_i in [0, 1]`。
- 底层可使用 PWM、DShot 或 ESC 支持的其他连续油门接口，但上层 RL 只看到连续动作空间。
- 需要标定油门到风速 / 推力的映射，并记录死区、饱和区、响应延迟和可重复性。

## 5. MVP 动作约束

第一版可将动作空间收敛为：

```text
a_t = [u1, u2, u3]
```

其中：

- `u_i` 是第 `i` 个风扇的连续油门指令。
- `u_i = 0` 表示最小安全出风或停转，具体由安全策略决定。
- `u_i = 1` 表示 MVP 允许的最大安全油门，不一定等于硬件极限。

MVP 框架不启用风扇倾角动作；三台 EDF 的安装角度由机械结构固定，训练时作为环境参数处理。

## 6. Docker 运行要求

- MVP RL 的仿真训练、离线评估和 rollout 导出必须能在 Docker 中运行。
- Docker 是默认运行入口；宿主机本地 Python 环境只作为开发调试路径，不作为验收依赖。
- Docker Compose 默认使用 NVIDIA GPU 跑 JAX；宿主机必须已安装可用的 NVIDIA 驱动和 NVIDIA Container Toolkit。
- Docker 镜像默认不安装 `jax[cuda12]`；构建时设置 `INSTALL_CUDA_JAX=true` 才会将其安装到 `/opt/venv`。运行时挂载已有的 `fan_robot_python_deps` volume 后，使用 volume 中的 JAX/CUDA 依赖。
- Docker 镜像必须包含训练所需 Python 依赖、`src/fan_robot_rl/` 代码和配置。
- 训练输出必须写入挂载的 `runs/` 目录，避免容器删除后丢失 checkpoint、metrics 和 rollout。
- 当前推荐命令：

```bash
docker compose up -d --build dev
docker compose exec dev bash
# 以下命令在 dev 容器内执行。
cd /app
colcon build --packages-select fan_robot_idl_interpreter fan_robot_msg
. install/setup.sh
fan-robot-train --config src/fan_robot_rl/configs/train/ppo.toml --run-dir runs/docker_debug
fan-robot-eval --config src/fan_robot_rl/configs/train/ppo.toml --checkpoint runs/docker_debug/latest_policy.npz --episodes 4 --rollout runs/docker_debug/eval_rollout.npz
```

- Compose 只保留 `dev` 服务，所有进程均在该容器内运行。
- 训练使用 `src/fan_robot_rl/configs/train/ppo.toml`，输出到 `runs/docker_debug/`。
- 评估读取 `runs/docker_debug/latest_policy.npz`，输出 `runs/docker_debug/eval_rollout.npz`。

## 7. 验收标准

- 三个风扇均可从最小安全油门连续调到最大安全油门。
- 三个风扇均具备完整涵道外壳保护，叶轮不裸露。
- 油门变化过程中无明显跳档、断续、失控加速或 ESC 重启。
- 台架能记录每个风扇的油门-风速曲线。
- 台架能记录球所在位置的风速衰减和三风扇交汇区风速范围，确认覆盖约 `8-20 m/s` 的可控区间。
- 使用标准乒乓球实测验证；不使用泡沫球或同尺寸重球替代最终验收。
- 在中心附近，风扇组合能产生足够托举标准乒乓球的气流。
- RL 仿真环境和真机控制接口都使用连续动作，不引入离散档位假设。
- Docker 中能完成一次 MVP debug 训练和一次离线评估，且 `runs/docker_debug/latest_policy.npz` 与 `runs/docker_debug/eval_rollout.npz` 均生成成功。

## 8. 暂不纳入 MVP

- 超大工作空间 xyz 轨迹跟踪。
- 高速动态动作或快速轨迹表演。
- 精确 CFD 级气流建模。
- 复杂 Coanda 附着模型和强扰动鲁棒训练。
- 真机在线强化学习微调。
