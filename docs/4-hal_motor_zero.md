# HAL 电机中心零位标定

连接真实设备前，先阅读[运行前安全说明](../README.md#运行前安全说明)。

`fan_robot_hal_calibrate_zero` 逐轴采集六个电机的两个机械端点，根据每个轴的
`angle_reference` 选择角度基准，写入 HAL 主配置指定的独立 TOML 文件：

```toml
# src/fan_robot_hal/config/default.toml
zero_calibration_path = "~/axes_zero.toml"
```

## 标定方法

本工具在标定开始时先关闭全部真实电机的力矩，并确认全部关闭后才开始采样。
整个标定期间所有电机保持卸力，由操作者逐轴手动旋转到两端机械限位并分别确认采样。
两端先后顺序不限；工具按编码器读数大小得到最小值和最大值。角度基准由 HAL
主配置中的 `angle_reference` 决定：

```text
min_tick  = min(第一端稳定读数, 第二端稳定读数)
max_tick  = max(第一端稳定读数, 第二端稳定读数)

# angle_reference = "min_angle"（fan*.y）
reference_tick = min_tick             # reference_angle = min_angle_rad; direction=1

# angle_reference = "zero"（fan*.x）
reference_tick = round((min_tick + max_tick) / 2)  # reference_angle = 0 rad
```

`angle_reference = "min_angle"` 使用数值上的最小编码器端点，因此该模式要求
`direction = 1`。例如两端实测为 `1968` 和 `2168`：Y 轴参考 tick 为 `1968`，X 轴的参考 tick
为 `2068`。中点处于半 tick 时向上取整。`direction` 仍决定角度增加时 tick 的
变化方向。

每次确认端点后，只接收时间戳晚于确认时刻的新反馈帧：

- 每个端点需要 10 个不同时间戳的有效位置，检查间隔 20 ms；SDK 按六轴轮询，
  因而真实采样耗时也受 `feedback_rate_hz` 影响。
- 重复缓存不计数；过期、无效、通信失败或等待新帧超时都会终止。
  标定模式锁存任一真实轴的 SDK 读取失败，即使该轴已经采完，后续成功帧也不能恢复本轮标定。
- 十帧的最大与最小读数差必须不超过 3 tick，稳定读数取平均后四舍五入。
- 两端间距必须大于 6 tick，避免未转动时的抖动被当作行程。
- 当前支持编码器 `0..4095` 内不跨零、总行程小于 `2048` tick 的机构。只凭两端
  无法判断半圈以上的路径或 `4095 → 0` 跨零路径，遇到这种读数会拒绝保存，需先
  调整安装，使整个机械行程处于连续的编码器区间。

工具通过各轴的 `Servo` 缓存读反馈；探测、关闭力矩和反馈轮询仍由进程唯一的
Feetech SDK 线程完成。标定模式保持禁止位置写入和开启力矩，不自动驱动电机撞限位，
不改写电机 ID、模式或 EEPROM，也不在完成后自动转到中心。
本流程没有新增跨进程通信协议。

## 操作步骤

停止正在占用舵机总线的 HAL 和风扇输出，支撑好各云台。在已经构建 HAL 的 Docker
开发容器中运行：

```zsh
docker compose exec dev zsh -lc '
  export LD_LIBRARY_PATH=/app/install/fan_robot_idl_interpreter/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
  exec /app/install/fan_robot_hal/bin/fan_robot_hal_calibrate_zero \
    --config /app/src/fan_robot_hal/config/default.toml
'
```

1. 第一次 Enter 确认后，打开舵机串口，检查全部真实电机的通信、位置模式和反馈，
   随后关闭全部真实电机的力矩并读回确认；全部关闭成功后才进入端点采样。
   标定工具不打开 ESP32 风扇串口。
2. 根据提示，将指定名称/ID 的轴手动转到第一端机械限位，保持不动并按 Enter。
   不需要用力挤压限位。工具采完后才提示转到另一端。
3. 将同一轴转到另一端机械限位，保持不动并按 Enter。Y 轴会把较小的 tick
   作为 `min_angle_rad`；X 轴会把两端中点作为 `0 rad`。
4. 对其余轴依次重复。每次只需保持当前正在采样的轴静止。
5. 六轴全部成功后，打印各轴 `min_tick`、`max_tick`、`zero_tick` 和参考方式，通过同目录临时
   文件和重命名一次性替换 `zero_calibration_path` 指定的文件。退出时力矩仍关闭。

任一提示处输入非空文本或结束标准输入即取消。取消、端点不稳定或任一轴读取失败
都不会替换已有标定文件。旧标定文件损坏时也可重新执行工具，因为标定只加载主配置。

`~` 会展开为运行该 HAL 进程的用户主目录。Docker 使用容器用户的主目录；相对路径以 HAL 主配置文件所在目录为基准。
容器主目录不会随工作区绑定到宿主机；如需持久保存，应挂载该目录，或将配置路径改为
工作区内的绝对路径。
标定工具和 HAL 必须使用同一个主配置以及同一个零位文件。

## 文件及加载

下面只展示一个轴条目；实际文件必须包含配置中的全部六轴：

```toml
schema_version = 1
method = "axis_reference"
mock = false

[[axes]]
name = "fan0.y"
motor_id = 1
mock = false
min_tick = 1968
max_tick = 2168
angle_reference = "min_angle"
zero_tick = 1968
```

新的标定文件使用 `method = "axis_reference"`，并在每个轴条目保存
`angle_reference = "min_angle"` 或 `"zero"`。上例中的 `zero_tick` 是参考 tick：
对 Y 轴它等于 `min_tick`，对应 `min_angle_rad`；对 X 轴它等于端点中点，对应
`0 rad`。HAL 按轴名和 ID 匹配，不依赖文件条目顺序，并验证参考 tick 与端点一致。
旧版 `range_midpoint` 文件只要保留了实测 `min_tick` 和 `max_tick`，HAL 就会先校验
原来的中点，再按当前 `angle_reference` 推导参考 tick：Y 轴取 `min_tick`，X 轴取
两端中点。这个换算无需重新采集，也不改写标定文件。旧版仅有 `zero_tick`、没有
实测端点的文件无法推导 Y 轴新基准；此时需要找回原始端点数据或重新物理标定。
真实轴必须来自真实标定；缺少文件或使用模拟零位都不能启动真实轴。

主配置文件及角度限位不自动改写。加载端点标定后，HAL 先根据新的参考 tick、
参考角度、`direction`、`ticks_per_rad` 和主配置角度范围派生 tick 限位，再与实测机械行程取交集，
只会收紧；随后校验整个配置角度范围都落在该交集内：

```text
reference_angle = min_angle_rad  # angle_reference = "min_angle"
reference_angle = 0              # angle_reference = "zero"
angle_tick_a = zero_tick + direction * (min_angle_rad - reference_angle) * ticks_per_rad
angle_tick_b = zero_tick + direction * (max_angle_rad - reference_angle) * ticks_per_rad
derived_min_tick = floor(min(angle_tick_a, angle_tick_b))
derived_max_tick = ceil(max(angle_tick_a, angle_tick_b))
effective_min_tick = max(derived_min_tick, calibration.min_tick)
effective_max_tick = min(derived_max_tick, calibration.max_tick)
```

若实测端点与主配置角度限位不兼容，工具保存实测结果并返回退出码 `2`，HAL 会拒绝启动。
示例 Y 轴采用 `angle_reference = "min_angle"` 和 `0..1.4 rad` 单侧行程，
因此 `min_tick` 就是水平朝内的 `0 rad`。X 轴采用 `angle_reference = "zero"`，
端点中点才是水平朝内的 `0 rad`。装机时应分别对齐这两个基准姿态；端点标定不会
自动推算机械安装偏置。

调整主配置后验证：

```zsh
docker compose exec dev zsh -lc '
  export LD_LIBRARY_PATH=/app/install/fan_robot_idl_interpreter/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
  exec /app/install/fan_robot_hal/bin/fan_robot_hal \
    --config /app/src/fan_robot_hal/config/default.toml --validate-config
'
```

退出码 `0` 表示采样保存且限位兼容，`1` 表示错误或取消，`2` 表示已保存但限位冲突。

## 模拟与混合模式

`backend = "mock"` 或 `--mock` 会将全部轴视为模拟轴。模拟轴以主配置角度范围派生的
两个 tick 端点计算对应的参考 tick，无需人工交互，也不访问串口。
`backend = "real"` 配合某轴 `mock = true` 时，仅跳过该轴的物理采样。
每个轴保存自己的 `mock` 标记；模拟轴改回真实轴后必须重新标定。

全局 mock 文件不能授权真实启动，也不能覆盖已有的真实标定文件。模拟演练应复制
配置并使用独立临时输出路径；真实零位文件必须由真实电机的两端读数生成。
