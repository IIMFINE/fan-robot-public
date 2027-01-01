# fan_robot_hal 架构设计

本文细化 [1-data_flow.md](1-data_flow.md) 中的 App/HAL 边界。
App 逆解、HAL 真实后端与 mock 后端、消息协议及 RL 发布适配已实现，
通过 Docker 中的构建、控制逻辑测试、伪串口测试和 Zenoh 跨进程联调。
装机标零、实际设备标定与真机验收仍待完成。

## 1. 数据流与职责

```mermaid
flowchart LR
    Camera[相机] --> Perception[fan_robot_perception]
    Perception -->|TrackedObservation / Zenoh| RL[fan_robot_rl_eval]
    RL -->|FanCommand / Zenoh| App[fan_robot_app]
    App -->|HalCommand / Zenoh| HAL[fan_robot_hal]
    HAL --> SDK[飞特 SCServo SDK]
    SDK --> Servos[6 个 STS3215 舵机]
    HAL -->|现有 UART 帧| ESP32[fan_robot_esp32]
    ESP32 --> ESC[3 路 ESC / 风扇]
```

| 模块 | 输入与输出 | 负责的工作 |
| --- | --- | --- |
| Perception | 图片 → 世界坐标中的球位置/速度 | 相机标定、检测、跟踪 |
| RL | 球状态 → 3 个风力和 3 个喷流方向 | 策略推理、安全后处理；将仿真角度换成方向向量 |
| App | 喷流方向 → 指定旋转轴的目标角度；风力 → 指定风扇的目标风力 | 机构逆解、角度可达性检查、上游失联保护 |
| HAL | 轴名称/角度、风扇名称/风力 → 设备命令 | 启动前建立硬件映射、角度转 tick、串口独占、SDK 调用、风扇 LUT、设备反馈及本地保护 |
| ESP32 | 3 个 ESC 油门 → PWM | 固定帧解析、CRC、100 ms 固件看门狗 |

拆分后，App 不打开串口，不链接 SCServo SDK。HAL 不依赖相机、JAX 或 RL，不做逆解。
App 通过逻辑名称寻址，例如“将 `fan0.y` 轴转到 0.1 rad”“将 `fan0` 风力设为 0.3”。
电机 ID、编码器 tick、ESP32 通道号均留在 HAL 内部；更换电机或调整总线 ID 时，
只修改 HAL 映射，不修改 App 发出的命令。
本项目跨进程消息先定义在 `fan_robot_msg/msg/`，由 `fan_robot_idl` 编解码成
MessagePack，再通过 Zenoh 发送。HAL 到设备的现有 UART/飞特总线属于设备协议，
继续使用各自协议；不把 Zenoh 或 IDL 下沉到舵机与 ESP32。

本文使用 SDK/现有代码中的型号名 `STS3215`，对应数据流描述中的 `st3215`。

## 2. 风力、坐标系与逆解约定

第一版“风力”为无量纲逻辑油门 `throttle ∈ [0, 1]`，不是牛顿、RPM 或已标定
风速。HAL 用每路 LUT 转成 ESP32 接受的归一化 ESC 命令；当前没有风扇转速反馈，
不能声称已实现转速闭环。停机时直接发送三个零，不经过可能带启动偏置的 LUT。

以下分别定义世界坐标系、安装站点坐标系和风扇自身坐标系；串联旋转顺序参照
`mechanical/fan_robot.scad` 的 `fan_cradle()`。

- 全链路固定使用世界系 `fan_robot_world`：X 指向风扇 0，Z 向上，Y 按右手系确定。
  坐标约定由系统统一保证，命令中不携带坐标系标识。
- 方位角 `ψ` 绕世界 +Z 轴按右手定则计量：**从 +Z 侧朝原点俯视（视线沿 −Z），
  以世界 +X 为 0°，逆时针为正方向**。风扇 0 → 1 → 2 按逆时针依次位于
  0°、120°、240°，世界 +Y 对应 90°。本文的顺逆时针均以此俯视方向为准。
- 安装站点坐标系固定在底座上：+X 沿径向向外、+Y 沿逆时针切向（方位角增大方向）、
  +Z 向上；对应世界系方向分别为 `(cosψ, sinψ, 0)`、`(-sinψ, cosψ, 0)`、`(0, 0, 1)`。
- 风扇自身坐标系随风扇运动，原点取喷口中心，局部 +Z 沿喷口轴，正方向表示气流离开风扇。
- **风扇的初始姿态与控制零位统一为水平朝内：局部 X 轴垂直于世界 XY 平面，局部 +X 取世界 +Z 方向；
  局部 +Z 水平朝向中心，其轴线与世界 Z 轴相交。** 由于局部 X/Z 正交，这个姿态的
  喷流仰角为 0°。若喷口中心为 `(r cosψ, r sinψ, h)`，相交点就是 `(0, 0, h)`。
  此时风扇自身的三个轴在世界系中的方向为：
  `+X = (0, 0, 1)`、`+Y = (-sinψ, cosψ, 0)`、`+Z = (-cosψ, -sinψ, 0)`。
- 每个风扇有两个电机，分别驱动**下方 Y 关节**和**上方 X 关节**。名称对应机械转轴：
  下方 Y 关节的轴线方向固定为站点 +Y；上方 X 关节的转轴随下方机构运动，
  在水平朝内的控制零位下平行于世界 +Z。上方关节转动后，风扇自身 Y 轴会改变，
  下方 Y 关节的机械转轴保持不变。
- 装机时 Y 轴的最小机械 tick 应对应水平朝内的 `min_angle_rad`（当前为 `0 rad`），
  X 轴的机械行程中点对应水平朝内的 `0 rad`。HAL 通过两端机械限位采样分别得到
  这两个参考 tick，见[电机中心零位标定](4-hal_motor_zero.md)。App 的逆解使用同一
  几何基准；若机械参考姿态与水平朝内不重合，必须先对齐机构或补充几何偏置，端点
  标定不会自动估计该偏置。
  现有 CAD 默认上仰 47°的姿态，在本定义下对应下方 Y 关节为 +47°、上方 X 关节为 0°；
  该姿态属于非零工作目标。后续需按此约定对齐 CAD，当前实现未修改机械模型。
- 六个旋转轴的逻辑名称为 `fan0.y`、`fan0.x`、`fan1.y`、`fan1.x`、`fan2.y`、`fan2.x`；
  三个风扇的逻辑名称为 `fan0`、`fan1`、`fan2`。HAL 命令按名称指定目标，数组顺序不代表设备 ID。
- 目标角度单位为 rad，是相对该旋转轴角度参考的绝对目标角度，不是增量角度。
  正方向遵循上述右手系；舵机安装反向由 HAL 的映射参数处理。

令 `ψ` 为站点方位角，`y` 为下方 Y 关节角度，`x` 为上方 X 关节角度，
两者都相对水平朝内的控制零位。`Ry(-π/2)` 建立该零位的风扇坐标系，
再加入两个关节的转角；以下角度统一使用 rad：

```text
d_world = Rz(ψ) Ry(-π/2 + y) Rx(x) [0, 0, 1]ᵀ
v = Rz(-ψ) d_world
x = atan2(-v_y, hypot(v_x, v_z))
y = wrap_to_pi(atan2(v_x, v_z) + π/2)
```

当 `y = x = 0` 时，`d_world = (-cosψ, -sinψ, 0)`，对应水平朝内。

工作区限制在上方 X 关节角度绝对值小于 90°的唯一解分支；排除奇异方向和不可达目标。
App 检查逆解结果是否超出机构的角度范围，超限时整条命令停机，
不静默裁剪方向后继续输出风力。HAL 收到命名轴角度后再次检查本地角度限位，
然后按该轴的角度参考、安装方向和转换系数换算成 tick，并检查设备限位。
现有配置的 X 轴约为 ±0.45 rad，CAD 标注约 ±35°；装机标定后，必须按各自的角度参考
确认限位及对应 tick 范围。App 的上方 X 关节范围必须处在上述分支内，
下方 Y 关节范围必须处在 (-π, π) 内。

RL 现有 `alpha/beta` 是气动模型的球面参数，并非这两个机械轴。
发布端按实际加载的 `AeroConfig` 调用 `fan_dynamic_directions()`，再发布世界方向；
不修改训练动作维度或已有 checkpoint。Perception 外参也必须落在此世界系，
不能把未经对齐的相机坐标仅改名后使用。旧说明中的其他风扇方位编号不适用于本链路。

## 3. 跨进程协议

`fan_robot_msg/msg/` 提供下述两个命令定义，并安装到
`share/fan_robot_msg/msg/`，运行时通过 ament package index 查找。
所有传输使用 `application/msgpack`。

| 方向 | Zenoh key（默认） | IDL |
| --- | --- | --- |
| RL → App | `fan_robot/rl/fan_command` | `FanCommand.idl` |
| App → HAL | `fan_robot/hal/command` | `HalCommand.idl` |
| HAL → 观察端 | `fan_robot/hal/state` | `HalState.idl` |

### FanCommand

| 字段 | 类型 | 语义 |
| --- | --- | --- |
| `stream_id` | string | 每次启动发布器生成的新 UUID；整个发布器生命周期不变 |
| `sequence` | int64 | 流内递增序号，从 0 开始 |
| `source_time_ns` | int64 | 发送端单调时钟；用于追踪，不跨主机比较时钟原点 |
| `enabled` | bool | false 表示风扇归零，并停止向舵机发送新的运动指令 |
| `throttle` | float32[3] | 风扇 0/1/2 的逻辑油门 |
| `direction` | float32[3][3] | 三个世界系单位喷流方向；允许 1e-3 的范数舍入误差 |

`enabled=false` 时不求逆解，允许全零方向；其字段仍须符合 IDL 和有限数值要求。
不同消息类型使用不同 key。旧 `ActuatorCommand.idl` 保留供历史消费者使用，
新 App 不在旧 key 上猜测消息格式。

### HalCommand

该命令描述命名设备的逻辑目标，支持指定单个轴、单个风扇，也支持同一帧批量下发。
当前 IDL 支持基础类型及数组，尚不支持嵌套消息，因此使用按元素配对的名称/目标数组：

| 字段 | 类型 | 语义 |
| --- | --- | --- |
| `stream_id` | string | App 进程的新流标识 |
| `sequence` | int64 | App 每个控制周期递增的下游序号，包含停机周期 |
| `source_time_ns` | int64 | App 单调时钟时间 |
| `enabled` | bool | false 为全局停机：所有风扇归零，停止向舵机发送新的运动指令，不执行本帧运动目标 |
| `axis_names` | string[] | 要控制的旋转轴名称，例如 `["fan0.y", "fan2.x"]` |
| `axis_angles_rad` | float64[] | 与 `axis_names` 逐项配对的绝对目标角度，单位 rad |
| `fan_names` | string[] | 要控制的风扇名称，例如 `["fan1"]` |
| `fan_strengths` | float32[] | 与 `fan_names` 逐项配对的归一化风力，范围 [0, 1] |

`HalCommand.idl`：

```text
string stream_id
int64 sequence
int64 source_time_ns
bool enabled
string[] axis_names
float64[] axis_angles_rad
string[] fan_names
float32[] fan_strengths
```

例如，指定 `fan0.y` 旋转轴到 0.1 rad，同时指定 `fan0` 风力为 0.3。
以下 JSON 仅展示解码后的消息内容，实际传输由 IDL 编码为 MessagePack：

```json
{
  "stream_id": "app-run-001",
  "sequence": 12,
  "source_time_ns": 123456789,
  "enabled": true,
  "axis_names": ["fan0.y"],
  "axis_angles_rad": [0.1],
  "fan_names": ["fan0"],
  "fan_strengths": [0.3]
}
```

接收规则：

- 名称数组与对应目标数组必须等长，名称必须已在 HAL 注册，同一列表内不能重名；
  所有数值有限，角度满足该轴限位，风力在 [0, 1]。任一项不合法则整帧拒绝并进入全局停机。
- 只控制轴时，两个风扇列表均为空；只控制风扇时，两个轴列表均为空。
  `enabled=true` 时至少指定一个目标；全局停机允许四个列表全为空。
- `enabled=true` 时，未指定的轴沿用设备已接收的目标；未指定的风扇仅在自身命令有效期内保持风力。
  持续发送轴命令或其他风扇的命令，不会刷新这个风扇的 watchdog。
- 悬浮控制中 App 每个周期发送六个命名轴和三个命名风扇的完整目标，HAL 验证全帧后统一应用。
  单设备命令用于按名称控制和调试，不改变上层完整批次的能力。
- 关闭指定风扇使用该风扇名称加风力 0；`enabled=false` 始终表示全局停机，具体行为见第 6 节。

HAL 在启动阶段加载并校验名称映射，完成设备探测后才接收运行命令。
轴零位、安装正负方向、角度/tick 转换系数、速度、加速度、串口与电机 ID
均归 HAL 本地配置；App 从自己的 `config/default.toml` 读取风扇方位角，
并使用 HAL 配置中的逻辑轴名称和角度范围进行逆解。
运行命令不能新增或修改映射，也不能修改 EEPROM 或工作模式。映射配置见第 7 节。

App 只保留最新一条有效上游命令，使用接收端 `steady_clock` 判定新鲜度。
同流重复或倒序帧不刷新 watchdog，超时也不重置该流的序号。活跃流尚未超时
时拒绝其他流接管；超时后允许新流接管，旧流在本次 App 生命周期内退休。
HAL 应采用相同流规则，按逻辑名称缓存目标，并独立计算整条链路和每个风扇的接收超时。
新流接管前清除旧流的风扇目标并停机，禁止继承前一发布器未提及的风力。
序号与本地 watchdog 不提供跨主机的绝对端到端过期保证；部署时禁止对命令 key
使用持久化回放/历史补发。

## 4. HAL 内部结构

```text
src/fan_robot_hal/
  package.xml
  CMakeLists.txt
  config/default.toml
  include/fan_robot_hal/
    communication.hpp         # 本模块的通信、IDL 适配与流检查接口
    config.hpp                # 本地类型、设备与保护配置
    device_registry.hpp       # 轴名/风扇名到硬件的只读映射
    controller.hpp            # 启动、控制周期、状态机、watchdog
    hardware.hpp              # 统一 Hardware 抽象及运行时后端工厂
    devices.hpp               # ServoBus / FanOutput 虚接口与后端工厂
    serial.hpp                # 独占且带截止时间的 POSIX 串口
  src/
    main.cpp
    communication.cpp         # Zenoh 收发、IDL 编解码与配置定位
    config.cpp
    device_registry.cpp       # 名称解析、轴角度转换、风扇通道选择
    controller.cpp
    hardware.cpp              # RealHardware / MockHardware，按配置创建
    serial.cpp
    scservo_bus.cpp            # 唯一使用飞特 SDK 的实现
    esp32_fan_output.cpp       # 复用现有 fan_protocol 编码器
    mock_devices.cpp          # 记录命令、注入故障，无真实串口
  test/
    test_controller.cpp
    test_serial.cpp
```

`Hardware` 统一持有舵机和风扇接口，`RealHardware` / `MockHardware` 实现真实和虚拟硬件。
HAL 与标零工具通过 `make_hardware(config)` 按顶层 `backend` 配置创建后端；
控制器只接收 `Hardware`，状态中的 mock 标识由实际后端提供。
两种后端始终编入同一程序，不使用硬件选择编译宏。
`ServoBus` 提供 `open/submit_positions/write_positions/feedback/close`，设备探测在 `open()` 中完成；
`FanOutput` 提供 `open/write/disarm/close`。真实后端和 mock 实现相同接口。
对象必须通过 RAII 释放已打开的串口，包括构造中途 Ping 失败的路径。

App 和 HAL 分别在各自的 `communication.hpp` / `communication.cpp` 中维护
IDL 适配、Zenoh 会话、流序号检查和 ament 配置定位代码，直接编入各自包内的
core 库。两者通过 `fan_robot_msg` 中的 IDL 保持线上协议一致。
跨进程测试位于 `tests/test_control_pipeline.py`。

Zenoh 回调只做协议解析、名称/范围检查和目标缓存更新；整帧验证通过后，
在同一锁内更新所有指定目标，禁止只保留“最后一条消息”而丢失其他命名设备的目标。
HAL 控制线程独占 ESP32 串口；舵机总线线程独占飞特串口和 SDK 对象。
`ServoRegistry` 为每个电机创建一个 `FeetechServo` 实例，持有自己的名称、ID、速度、
加速度和线程安全反馈缓存。实例只生成设备请求；`FeetechSdkThread` 管理队列和线程，
`FeetechSdkAdapter` 在该线程内执行探测、模式检查、扭矩、位置和反馈 SDK 调用。
控制线程通过 `submit_positions` 依次调用对应对象的 `set_position`，再由
`open_loop_submit` 返回是否入队成功。该路径不创建 future，也不等待 SDK 执行。
诊断用 `Servo::write_position` 和 `write_positions` 通过 `set_position_with_ack` 等待逐舵机 ACK。
位置写入与反馈读取均在同一总线线程执行；控制线程读取每个电机的缓存反馈。
全部电机完成探测后才逐个设置扭矩。单电机反馈失败只使该实例缓存失效；
总线关闭或启动失败会使全部实例的缓存失效，重新打开时重新采集反馈。
100 Hz 控制周期优先处理停机和运动输出；反馈采用分时、有限超时读取，
不能让六次无界串口等待阻塞 watchdog。循环超期跳过错过的周期，禁止突发追帧。

## 5. 设备后端

### 飞特舵机

以拆分前 App 使用的 `SCServo_Linux` 固定提交
`2933249d6965ff705e8da30c3777b429524b0413` 为初始适配基线。
本地依赖头文件 `SMS_STS.h` 已核对有以下接口：

| 阶段 | SDK 操作 | 约束 |
| --- | --- | --- |
| 打开 | `begin(baud, device)` | 默认 1 Mbps，由总线线程持有 SDK 及串口，设置 `IOTimeOut` |
| 探测 | SDK 适配器执行 `Ping(id)`、`readByte(id, SMS_STS_MODE)` 并读取反馈 | 全部电机通过检查后才进入扭矩准备阶段 |
| 准备 | SDK 适配器执行 `EnableTorque(id, enabled)` | 控制模式使能；标零模式卸力并读回确认；EEPROM 设置由单独装机流程完成 |
| 下发 | SDK 线程选择 `WritePosEx` 或 `SyncWritePosEx` | 兼容请求可合并；要求逐舵机 ACK 时单写；只更新指定 ID |
| 反馈 | SDK 适配器执行 `FeedBack(id)`，将 `ReadPos(-1)` 写入对应对象的缓存 | 总线线程串行轮询；设备级读取失败使该实例缓存失效 |
| 关闭 | `end()` | 停风扇后释放总线，不默认卸力导致机构下坠 |

SDK 适配器检查 `WritePosEx` 返回值与 SDK `Error`；诊断请求通过 future 获取执行结果。
开环提交只报告入队是否成功，后续设备错误和 ACK 超时不会作为提交返回值传播。
传输失败会使运行时和反馈缓存失效，控制器通过后续提交或反馈检查观察故障。
`SyncWritePosEx` 只有帧发送结果，没有逐舵机 ACK；ACK 本身也不表示物理到位。
SDK 负责组帧和应答解析，HAL 串口适配层提供独占访问及有界读写。
控制周期先将舵机目标入队，再发送风扇指令；不保证舵机串口发送或物理到位先于风扇启动。

角度转换只在 HAL 内执行。先解析 `axis_name` 得到对应配置，再计算：

```text
reference_angle = min_angle_rad  # angle_reference = "min_angle"
reference_angle = 0              # angle_reference = "zero"
tick = round(zero_tick + direction *
             (angle_rad - reference_angle) * ticks_per_rad)
```

检查角度范围及换算后的 tick 范围后，才将配置的 `motor_id` 和 tick 交给 SDK。
未收到目标的轴不调用其位置写入接口，不能被移动到默认零位。

### 风扇 / ESP32

复用 `fan_robot_esp32/components/fan_protocol/`，不要另写串口帧格式。
默认 921600 baud、8N1、三路浮点油门、CRC16；ESP32 自身 100 ms 无合法帧归零。
每路逻辑油门通过单调分段线性 LUT；LUT 必须覆盖 0/1，输出也在 [0, 1]，
零输入必须映射为零。`disarm()` 无条件直接写 `[0, 0, 0]`。
目前 UART 无上行确认，HAL 只能报告发送结果，不能报告实际转速或 ESC 已执行。
HAL 根据 `fan_name` 找到输出通道，将目标风力经该风扇 LUT 转换后放入设备帧。
设备帧仍是现有三通道格式，但该格式不出现在 App → HAL 的公共命令中。

## 6. 生命周期与故障行为

```mermaid
stateDiagram-v2
    [*] --> STARTING
    STARTING --> READY: 先发零油门，全部设备检查通过
    STARTING --> FAULT: 打开或探测失败
    READY --> ACTIVE: 新鲜有效且 enabled 的命令
    ACTIVE --> READY: disabled、命令超时或非法命令
    ACTIVE --> FAULT: 设备故障或执行失败
    READY --> FAULT: 设备故障
    FAULT --> STOPPED: 停机并等待人工处理/进程重启
    READY --> STOPPED: SIGINT/SIGTERM
    ACTIVE --> STOPPED: SIGINT/SIGTERM
    STOPPED --> [*]
```

全局停机时，HAL 将风扇归零，并停止向舵机发送新的运动指令，包括周期性重发的旧目标。
舵机继续按自身控制器执行最后一次已接收的目标，HAL 不追加回零、当前位置保持或卸力指令。
例如当前实际角度为 5°、舵机已接收的目标为 20°，停机后仍可能继续运动到 20°。
`READY` / `STOPPED` 表示 HAL 的命令下发状态，不表示舵机已经静止或到位。

| 条件 | 必须执行的动作 |
| --- | --- |
| 启动 / 尚无 RL 命令 | App 周期发布 disabled；HAL 首先零油门，不把旋转轴移动到默认零位 |
| 正常 | App 和 HAL 默认 100 Hz；HAL 先将本周期轴目标入队，再发三路油门 |
| `enabled=false` | 所有风扇归零，停止发送舵机运动指令，不执行本帧运动目标 |
| RL → App 80 ms 无新命令 | App 下一个 tick 发布 disabled；不得用下游心跳掩盖上游失联 |
| App → HAL 80 ms 无新命令 | HAL 下一个 tick 将风扇归零并停止发送舵机运动指令，独立执行本地 watchdog |
| 某个运行风扇 80 ms 未被有效命令更新 | 进入全局停机；其他轴/风扇的消息不得延长其有效期 |
| App 无法逆解 / 无效消息 | 下一个 App tick 停机；不刷新上一条运动命令的有效期 |
| HAL 格式、逻辑名称、角度/风力范围不符 | 整帧拒绝并进入全局停机，禁止应用通过校验的部分目标 |
| 序号重复/倒序 | 丢弃，不刷新有效时间；自然到期后停机 |
| 控制器观察到入队、反馈或 UART 故障 | 停止提交舵机运动指令，尽力发零油门并锁存 FAULT；开环请求的后续 ACK 错误不直接返回控制器 |
| HAL 崩溃 / 主机掉线 | ESP32 100 ms watchdog 独立归零 |
| 正常退出 | 停止发送舵机运动指令，尽力发零油门，再销毁订阅/会话、关闭串口 |

全局停机清空控制器内待提交的运动目标以及风扇目标和有效时间。恢复后只提交新命令中
明确指定的目标。已进入 SDK 队列的请求仍可能在截止时间前执行，舵机已接收的目标不会撤销；
关闭 SDK 运行时时才取消其余排队请求。

上述 80 ms 为接收超时阈值，100 Hz 轮询最多再增加一个控制周期（10 ms），之后还有传输与
设备执行延迟。不能把它们当成已测得的严格 80 ms 风扇停机上界。启动扭矩、舵机目标执行、
断电后机械行为需真机验证。

HAL 使用 `fan_robot_msg/msg/HalState.idl`，经 `fan_robot_idl` 编码后发布到
`fan_robot/hal/state`。状态包含运行状态、故障文本、mock 标识、命令流标识、
最近接受/应用序号、按轴名称组织的反馈角度/有效位/年龄、按风扇名称组织的目标风力，
以及风扇写入结果和舵机入队批次数。反馈角度由 HAL 将 tick 反算为逻辑关节角度。
接受序号表示命令通过校验，应用序号表示相应目标已提交且风扇本地输出完成；
舵机批次计数只确认整批入队，这些值均不代表舵机串口执行完成或物理到位。
App 的上游 watchdog 独立于该状态通道，发布成功也不作为硬件执行确认。

## 7. 配置、部署与实施顺序

HAL 主配置包含硬件总线、名称映射、轴零位/方向/换算系数/角度限位（tick 限位由 HAL 派生）、
速度/加速度、风力 LUT、反馈频率及读取超时。每个 HAL 风扇项保存 Y/X 逻辑轴
引用；HAL 顶层的 `[zenoh]`/`[control]` 保存 HAL 自己的通信和本地 watchdog。
App 的 Zenoh、控制周期、上游 watchdog 和方位角配置位于
`src/fan_robot_app/config/default.toml`，App 启动时与选定的 HAL 配置合并。
默认配置通过各自的 ament share 定位，`--config` 覆盖 HAL 配置，
`--app-config` 覆盖 App 配置。
顶层 `"backend": "real"` 选择真实硬件，`"backend": "mock"` 选择虚拟硬件；
省略时默认 `real`，其他值拒绝启动。修改后重启即可切换，无需重新编译。
HAL 和标零工具均保留 `--mock`，用来临时覆盖配置。

### 启动前的映射配置

以下是一套示例装机映射，属于 HAL 配置，不属于 `HalCommand`：

| 逻辑轴名称 | 机械关节 | 舵机总线 | 电机 ID |
| --- | --- | --- | --- |
| `fan0.y` | 风扇 0 下方 Y 关节 | `gimbal_bus` | 1 |
| `fan0.x` | 风扇 0 上方 X 关节 | `gimbal_bus` | 2 |
| `fan1.y` | 风扇 1 下方 Y 关节 | `gimbal_bus` | 3 |
| `fan1.x` | 风扇 1 上方 X 关节 | `gimbal_bus` | 4 |
| `fan2.y` | 风扇 2 下方 Y 关节 | `gimbal_bus` | 5 |
| `fan2.x` | 风扇 2 上方 X 关节 | `gimbal_bus` | 6 |

| 逻辑风扇名称 | 输出设备 | 设备通道 |
| --- | --- | --- |
| `fan0` | `esp32` | 0 |
| `fan1` | `esp32` | 1 |
| `fan2` | `esp32` | 2 |

每个逻辑轴在主配置中填写 `direction`、`ticks_per_rad`、`angle_reference`、
`min_angle_rad`、`max_angle_rad`；HAL 根据参考 tick、参考角度和角度范围派生运行时 tick 限位，
每个风扇配置自己的 LUT。
主配置通过 `zero_calibration_path` 指向六轴零位文件；相对路径以主配置目录为基准。
`fan_robot_hal_calibrate_zero --config PATH` 在释放力矩后，提示用户逐轴手动转到两个
机械端点，采集稳定的新反馈并按 `angle_reference` 计算参考 tick。`zero_tick` 只保存在
标定文件中，HAL 按轴名和电机 ID 匹配后加载到内部轴配置；模拟运行在没有标定文件时
使用代码默认值 `2048`。
真实标定文件自动设置内部 `zero_calibrated` 状态，文件缺失或 `mock=true` 时禁止启动
真实后端。mock 后端可直接使用示例。标定不改写主配置文件，加载时先根据新参考 tick、
参考角度和角度范围派生 tick 限位，再与实测端点取交集；参考映射与角度范围不兼容时拒绝运行。
App 与 HAL 的限位需根据同一装机结果更新。
程序操作及文件格式见 [HAL 零位标定说明](../src/fan_robot_hal/README.md#电机零位标定)。
例如 `fan0.y` 映射到 ID 1，`angle_reference="min_angle"`、`zero_tick=2048`、
`direction=1`、`ticks_per_rad=4096/(2π)`，则在 `min_angle_rad=0` 时 0.1 rad 对应约
2113 tick；App 发送的仍是
`fan0.y` 与 0.1 rad。

HAL 进入 READY 前必须完成：

1. 加载全部逻辑轴与风扇映射；验证名称唯一且配置完整。
2. 检查同一总线的电机 ID 不重复、同一输出设备的风扇通道不重复，所有设备引用存在。
3. 检查轴零位、角度范围、tick 范围及转换结果相容，风力 LUT 覆盖 [0, 1] 且零值归零。
4. 打开设备并先发零风力，探测映射中的电机、位置模式和反馈可用性。
5. 映射冻结后进入 READY；任一步失败则拒绝进入运行态。修改映射需要停机后重新启动。

### 部署与实施顺序

默认使用 **Zenoh peer 模式与自动发现**。Perception、RL、App、HAL 各自创建 Zenoh
会话，通过约定的 key 发布和订阅消息；同机或组播可达的同一局域网内，由 Zenoh
自动发现对端并建立连接，无需配置 App 的 IP、固定监听端口或各模块之间的连接地址。

Compose 只保留 `dev` 服务，使用 Linux host 网络。Perception、RL、App、HAL 作为
独立进程在同一个 `dev` 容器中运行；train、eval、replay、test 也通过 `dev` 执行。
已有容器需要重新创建后才会采用新的网络配置。
只有跨网段或组播不可用时，才在部署使用的 Zenoh 配置中设置显式端点或 router，
业务代码继续使用同一组消息 key。参见 [Zenoh 自动发现说明](https://zenoh.io/docs/getting-started/deployment/)。

串口权限属于 HAL 的硬件部署要求：`dev` 已挂载 `/dev`，运行 HAL 的用户需具备
对应串口的读写权限；App 进程只使用网络通信。

1. 已实现 `FanCommand` / `HalCommand` / `HalState`，App 逆解和 RL 发布适配。
2. 已实现 HAL ament package、命名设备映射、真实/mock 后端、状态机及各级 watchdog。
3. 已在 Docker 中验证控制逻辑、伪串口故障与 ESP32 帧，并通过 peer 自动发现联调。
4. 后续完成水平朝内标零、限位/LUT 标定、六轴联调、实际设备失联验证及 CAD 零位对齐。

构建和启动命令见 [App README](../src/fan_robot_app/README.md) 与
[HAL README](../src/fan_robot_hal/README.md)。构建后分别在两个终端执行：

```bash
docker compose exec dev bash -lc '. /app/install/setup.sh && exec fan_robot_app'
docker compose exec dev bash -lc '. /app/install/setup.sh && exec fan_robot_hal --mock'
```

两个进程均运行在 `dev` 内，mock 联调无需打开真实串口。

所有 build/test 联调使用项目 Docker；train/eval/replay/test 必须在 Docker 中。
本轮不刷固件、不打开硬件串口，也没有真机完成声明。

## 8. HAL 验收状态

- [x] Docker 内 colcon 构建，通过 ament index 找到安装后的配置和 IDL。
- [x] Python → IDL → Zenoh → C++ App/HAL mock 互通，验证命名目标与逆解结果。
- [x] 同一容器内独立进程无需配置对端 IP/端口即可自动发现并按 key 通信。
- [ ] 实际跨主机局域网发现及链路验证。
- [x] 配置和控制逻辑校验，命名目标合并、序号/流切换、单风扇 watchdog 通过测试。
- [x] mock 验证舵机写入先于风扇写入，写入失败锁存故障并归零风扇。
- [x] 停机后不再写入舵机目标；RL 断流和直接终止 App 的独立超时测试通过。
- [x] 伪串口验证超时、独占、断开、SDK 探测失败后释放端口以及 ESP32 帧字节。
- [ ] 独立杀掉 App、杀掉 HAL，各自测得实际风扇停机延迟。
- [ ] 六个舵机 ID、零位、正负方向、机械限位、反馈时延与逐电机写入错误语义实测。
- [ ] 两个关节均为 0 rad 时风扇水平朝内，App 逆解与 HAL 标零映射使用同一基准。
- [ ] 校准三路风力 LUT，确认零油门以及通道 0/1/2 与世界方位映射。
