# App 网页状态控制与模块改造方案

本文根据当前 `main`（`c777b45`）的 App、HAL、Perception、RL 和消息实现，设计风扇机器人的启动、激活、关闭三种状态。
本文原为待实施方案。当前工作树已完成第一轮实现：消息协议、App 三态仲裁与网页入口、HAL 启动卸力/扭矩确认、视觉检测控制/状态、RL 状态与观测新鲜度已接入，并在 Docker 中完成 mock/伪串口测试。真实设备上的低风力、机械中心和卸力效果仍需按本文第 8 节执行现场验收；文中“新增/修改”清单保留作为验收口径。

## 1. 状态与需求口径

| 状态 | 进入方式 | 风扇输出 | 六个风扇轴 | 视觉检测 | RL 对硬件的控制权 |
| --- | --- | --- | --- | --- | --- |
| `STARTUP`（启动待机） | 每次 App 启动自动进入 | 全部为 0 | 不发送位置目标，扭矩关闭 | 关闭 | 禁止 |
| `ACTIVE`（激活） | 网页点击“激活”且激活流程完成 | 准备阶段保持低风力；自动接管后由 RL 调整 | 先回中并使能扭矩；自动接管后由 RL 调整目标角度 | 开启 | 准备条件全部满足后自动授予 |
| `CLOSED`（关闭） | 网页点击“关闭” | 全部为 0 | 不回中，不发送保持当前位置的目标，扭矩关闭 | 关闭 | 禁止 |

以下解释作为本方案的设计口径：

- **“位置不变、不要上锁”**：软件不主动移动轴、不回零、不写位置保持目标，并明确关闭扭矩。卸力后，重力、惯性或手动推动仍可能改变实际位置；如需物理位置严格不变，需要机械支撑，不能用软件保持位置来替代“不上锁”。
- **“不上锁”**：指 `EnableTorque(id, 0)`，与飞特 EEPROM 写保护的锁定/解锁无关。
- **“回到中间位置”**：沿用 [电机中心零位标定](4-hal_motor_zero.md)，六轴目标均为 `0 rad`，HAL 再按每轴实测 `zero_tick` 转换。不能直接写死 `2048 tick`，也不能取主配置角度上下限的平均值。例如当前 Y 轴范围为 `[0, 1.4]`，`0.7 rad` 并不是已标定的中心零位。
- **“低风力”**：表示各风扇的归一化逻辑油门，经 HAL 现有 LUT 映射后输出；不是已测风速。具体值需按实际风扇/ESC 标定，在 App 中配置，不能直接沿用 RL 的 `throttle_neutral = 0.3`。
- **“关闭”**：关闭机器人的执行功能，App 和网页继续运行，可以再次激活；不等于退出进程或系统关机。关闭时同步停止检测是本方案的默认行为。
- **“激活”包含准备和自动控球两个内部阶段**：先开启视觉、回中并维持低风力；六轴回中/扭矩确认、球观测及 RL 推理均就绪后，App 自动放行 RL 控球，具体条件见第 4.3 节。接管后风力与轴角度由 RL 动态调整，低风力和中心姿态仅用于接管前的准备阶段。对外仍只有三种状态，无须额外点击“开始控球”。

## 2. 当前实现与差距

| 模块 | 当前实现及源码入口 | 本需求缺口 |
| --- | --- | --- |
| App | [main.cpp](../src/fan_robot_app/src/main.cpp)、[controller.cpp](../src/fan_robot_app/src/controller.cpp)：接收 RL 命令、逆解，100 Hz 发布 `HalCommand`；无网页 | 没有业务状态机；任何有效的 RL 命令均可使下游启用；不能在没有 RL 时独立执行回中和低风力 |
| HAL 启动 | [feetech_sdk_thread.cpp](../src/fan_robot_hal/src/feetech_sdk_thread.cpp) 的 `initialize()`：先探测全部真实舵机，`Control` 模式随后逐个使能扭矩 | 启动即上锁；仅在 App 中发送 disabled 无法阻止 HAL 启动阶段上锁 |
| HAL 停机 | [controller.cpp](../src/fan_robot_hal/src/controller.cpp)：disabled、超时、非法命令会清除待执行目标并停风扇；故障/退出时关闭设备 | 不主动卸力；SDK 队列中的位置请求仍可能执行；舵机可能继续完成已接收的目标 |
| HAL 扭矩与反馈 | [servo.hpp](../src/fan_robot_hal/include/fan_robot_hal/servo.hpp)、[feetech_servo.cpp](../src/fan_robot_hal/src/feetech_servo.cpp)：已有 `set_torque()`，返回值只表示入队；[feetech_sdk_adapter.cpp](../src/fan_robot_hal/src/feetech_sdk_adapter.cpp) 已支持扭矩关闭后的寄存器读回 | 控制器没有可靠的全轴扭矩切换/完成接口；`HalState` 只有位置反馈，不能确认“已卸力” |
| Mock | [mock_servo.cpp](../src/fan_robot_hal/src/mock_servo.cpp)：`set_torque()` 只校验模式/截止时间，位置请求直接修改模拟反馈 | 没有真实的模拟扭矩状态，无法检验“卸力时不移动” |
| Perception | [main.cpp](../src/fan_robot_perception/src/main.cpp)：启动相机后每帧 `measure()` 和跟踪；[publisher.cpp](../src/fan_robot_perception/src/publisher.cpp) 只提供 JPEG 发布开关 | JPEG 开关不是检测开关；缺少默认关闭、启停确认、超时停检测和跟踪器重置 |
| RL 推理 | [eval_policy.py](../src/fan_robot_rl/fan_robot_rl_eval/cli/eval_policy.py)、[eval_sim.py](../src/fan_robot_rl/fan_robot_rl_eval/cli/eval_sim.py)：默认发布策略命令；`enabled` 主要取决于 episode 是否结束 | 不知道网页状态；启动推理进程就可能持续输出运动命令 |
| RL 观测 | [zenoh_subscriber.py](../src/fan_robot_rl/fan_robot_rl_eval/communication/zenoh_subscriber.py)、[runtime.py](../src/fan_robot_rl/fan_robot_rl_eval/runtime.py)：缓存最后一次有效位置并注入状态 | 无效消息被忽略，旧位置不自动过期；检测关闭后仍可能复用旧观测 |
| 消息 | [HalCommand.idl](../src/fan_robot_msg/msg/HalCommand.idl)、[HalState.idl](../src/fan_robot_msg/msg/HalState.idl) | 没有独立扭矩语义、检测控制协议和 App 业务状态协议 |

当前 `HalState.state` 的 `STARTING/READY/ACTIVE/FAULT/STOPPED` 是硬件运行状态，不能直接当作网页的三种业务状态。HAL 的 `READY` 也不能证明舵机已卸力。

## 3. 职责和数据流

App 是三种业务状态及输出仲裁的唯一管理者。网页只向 App 请求状态；HAL 保持设备执行与本地保护职责；视觉和 RL 保持独立进程。

```mermaid
flowchart LR
    Web[App 内置网页] -->|HTTP 状态请求| App[App 状态机与输出仲裁]
    App -->|HalCommand / Zenoh| HAL[HAL]
    HAL -->|HalState / Zenoh| App
    App -->|PerceptionControl / Zenoh| Vision[Perception]
    Vision -->|PerceptionState / Zenoh| App
    App -->|RobotState / Zenoh| RL[RL eval]
    Vision -->|TrackedObservation / Zenoh| RL
    Vision -->|TrackedObservation / Zenoh| App
    RL -->|FanCommand / Zenoh| App
    HAL --> Servo[六轴舵机]
    HAL --> ESP32[ESP32 / 三路风扇]
```

- 浏览器与 App 的 HTTP 接口是用户入口，服务直接嵌入 App 进程，不增加 Python 网页代理进程。
- 模块之间新增通信先在 `fan_robot_msg/msg/` 定义 IDL，再由 `fan_robot_idl` 编解码为 MessagePack，通过 Zenoh 传输。
- 网页不直接写串口、调用舵机 SDK、操作相机或绕过 App 向 HAL 发运动命令。
- App 不通过 `system()` 启停其他模块。部署环境启动常驻进程，功能启停使用消息和确认完成。
- HAL 不订阅第二条业务状态流来与 `HalCommand` 竞争：App 通过单帧 `HalCommand` 发送 `enabled` 和位置/风扇目标。扭矩策略由 HAL 根据输出权限及本地安全状态决定，App 只读取 HAL 执行反馈。

## 4. App 状态机与切换流程

### 4.1 三种稳定状态

```mermaid
stateDiagram-v2
    [*] --> STARTUP
    STARTUP --> ACTIVE: 激活流程完成
    STARTUP --> CLOSED: 关闭流程完成
    ACTIVE --> CLOSED: 关闭流程完成
    CLOSED --> ACTIVE: 新的激活流程完成
```

`STARTUP` 只在 App 启动时进入，网页不提供“重新进入启动”的按钮。重启 App 不恢复上次的 `ACTIVE`。

内部增加 `activating/closing/fault` 等切换阶段，用于描述等待反馈和失败原因；这些阶段不是新增的用户运行模式。
`ACTIVE` 内部分为 `ready`（准备完成、等待控球条件）和 `tracking`（RL 自动控球），切换这两个阶段不改变对外业务状态。
状态快照至少区分 `requested_state`、最近完成的 `state`、`phase` 和 `reason`。正在关闭时立即禁止输出，不能等待 `state` 确认切换完成后才停机。

### 4.2 启动待机

1. App 初始化为 `STARTUP`，清空 RL 目标，不接受 RL 获取硬件控制权。
2. App 周期发布全局停止/卸力命令，明确要求检测关闭；HAL、视觉晚于 App 启动也能收到当前目标。
3. HAL 自身启动也必须默认零风力和卸力，不能依赖 App 的第一帧。启动探测允许读位置，禁止发送默认回中目标。
4. 网页显示实际 HAL/视觉连接状态与反馈年龄。未收到反馈时显示“未知/未连接”，不能据目标命令显示“已卸力”。

### 4.3 激活与自动控球

激活必须支持不启动 RL 进程的场景。推荐顺序如下：

1. 检查 HAL 新鲜状态、设备无故障、标定有效、中心目标可达以及低风力配置有效。
2. 清空前一轮 RL 命令和待执行目标，生成本轮切换标识；发送视觉开启请求。
3. 风扇保持 0，由 HAL 按已验证的顺序装载中心目标、使能扭矩并回中。必须避免先使能扭矩再沿用设备残留的旧位置目标；目标预置及使能顺序需在伪串口和实际设备上验证。
4. App 等待视觉确认“检测循环已开启”和六轴新鲜反馈达到中心容差。回中容差、连续确认样本数及超时在配置中定义。检测到球不是激活完成条件；“检测开启”和“观测有效”分别显示。
5. 条件满足后，输出配置的低风力，进入 `ACTIVE/ready` 并维持中心目标，等待自动控球条件。

回中/使能 ACK 只说明命令被接受，不能当作物理到位；风扇 UART 写入成功也不等于实测出风。页面如展示这些指标，应使用“目标风力”“位置反馈”等准确名称。

激活失败、回中超时或中途收到关闭请求，立即转入停止/卸力流程，并显示原因。不能在设备故障或视觉离线时无提示地显示“激活成功”。

在 `ACTIVE/ready` 中，以下条件同时满足时自动接管：

1. **硬件准备完成**：本轮六轴已经回中，扭矩使能得到确认，当前 HAL 无故障且反馈新鲜。
2. **球观测就绪**：视觉连续获得新鲜、有效的球位置；连续确认样本数、观测最大年龄和接收超时可配置。只有“检测循环开启”或缓存中留有旧位置均不满足此条件。
3. **RL 推理就绪**：策略已加载，已使用本轮有效观测完成推理，并持续输出新鲜、有效且 `enabled=true` 的候选 `FanCommand`；App 的协议、范围和逆解检查全部通过。

准备阶段允许 RL 计算并发布候选命令，App 只校验和缓存最新一帧，不向 HAL 转发。RL 不应等待 `rl_enabled=true` 才生成候选命令，否则会与 App 等待首帧有效命令形成循环等待。
关闭或重新激活时清空旧候选命令；用于接管的动作必须来自本轮准备期间的新观测和新推理，不能直接使用上轮缓存。

条件满足后，由 App 将阶段切换为 `ACTIVE/tracking`、设置 `rl_enabled=true` 并转发经过逆解的 RL 目标；不需要第二次网页操作。
接管前条件尚未满足时，保持 `ACTIVE/ready` 的低风力和中心姿态，并显示“等待球观测”或“等待 RL 就绪”等原因。
本轮“已经回中”是接管前完成的条件；进入 `tracking` 后允许轴离开中心，不能因为 RL 正常改变角度而重新判定为未就绪或再次回中。

| `ACTIVE` 内部阶段 | `rl_enabled` | 输出来源 |
| --- | --- | --- |
| `ready` | false | App 固定中心目标和低风力，等待观测及 RL 就绪 |
| `tracking` | true | RL 动态风力和方向，经 App 检查与逆解后下发 |

完整流程：**点击激活 → 开启视觉、回中、低风力 → 全部条件满足 → RL 自动控球**。
点击关闭时立即撤销 RL 控制权、停风并卸力。接管后观测失效/过期、RL 命令超时或主动 disabled 的处理见第 4.5 节；不能将运行中失效当作首次等待就绪而继续吹风。

### 4.4 关闭和再次激活

关闭优先级高于回中和 RL 命令：

1. App 立即禁止硬件输出接管，丢弃缓存的 RL 目标，周期发布停止/卸力命令。
2. HAL 先发送三路零风力，清除尚未执行的位置/扭矩使能请求，再向所有轴发送扭矩关闭请求。正在执行的串口事务只能在其有界超时后让出线程。
3. 视觉停止检测并清空跟踪状态，立即使当前观测无效；RL 同步清除缓存观测与上一轮动作。
4. 收到各轴扭矩关闭确认以及视觉停止确认后，网页显示关闭完成；无法确认时显示执行失败或状态未知。
5. 再次激活走完整流程，重新等待自动接管条件，不能复用关闭前缓存的动作。处于关闭或故障阶段时，网络恢复、迟到帧或 RL 重启均不触发自动激活。

同一目标状态的重复请求应幂等：已激活时再点激活不重复回中，已关闭时再点关闭不反复排队。
关闭过程中拒绝激活请求，待关闭完成后再接受新的激活；每轮切换携带标识，迟到的确认不能完成另一轮请求。

### 4.5 断联、故障和退出

| 条件 | 行为 |
| --- | --- |
| App 启动、尚无 RL 命令 | 保持待机，不回中、不锁轴；由网页明确激活 |
| `ACTIVE/ready` 时没有有效球观测或 RL 尚未就绪 | 保持中心/低风力准备输出，条件满足后自动接管 |
| `ACTIVE/tracking` 时球观测失效/过期，或 RL 退出、命令超时、主动 disabled、命令非法 | 立即撤销 RL 控制权并发起关闭，停风、取消运动并卸力；恢复数据后等待新的网页激活请求 |
| App → HAL 命令超时或命令非法 | HAL 本地停风、取消待执行运动并尝试卸力；不能仅停止新位置写入 |
| HAL 故障/反馈过期、激活后视觉运行失联 | App 禁止输出并发起关闭，保留故障原因；恢复连接后等待新的激活请求 |
| App → 视觉控制超时 | 视觉默认停检测并清空跟踪状态，不长期保留上次的 enabled |
| App 正常退出 | 先执行关闭；HAL、视觉各自超时保护覆盖停机消息丢失 |
| HAL 正常退出 | 零风力、取消队列、尝试并确认卸力，再关闭串口 |
| HAL 崩溃/被强杀 | ESP32 的 100 ms 看门狗仍可停风；HAL 无法再通过串口卸力，需要另行评估舵机/硬件保护能力 |
| 浏览器刷新或关闭页面 | 不修改业务状态；网页不是控制心跳，App 仍管理当前状态 |

现有 App/HAL 100 Hz 控制和 HAL 80 ms 命令 watchdog 保留。切换确认不得长时间阻塞控制循环，不能为了等舵机 ACK 而停止发送风扇心跳。

## 5. 模块修改清单

### 5.1 `fan_robot_app`

- 在 `AppController` 中新增三态状态机、切换标识、关闭优先级和 RL 输出仲裁。保留逆解逻辑为独立能力。
- `tick()` 按业务状态和内部阶段产生 HAL 命令：启动/关闭输出停止和卸力；激活阶段回中；`ACTIVE/ready` 输出中心与低风力；满足自动接管条件后由 `ACTIVE/tracking` 转发 RL 目标。
- 激活回中直接产生六个命名轴的零角度，使用 HAL 的轴映射；无须伪造一条 RL 命令，也不修改电机 ID 或 `zero_tick`。
- 扩展当前只允许一个订阅者的 `Transport`，订阅 HAL、视觉状态和球观测，同时保留 RL 输入订阅。各回调只更新缓存；状态机在控制周期检查接管条件并处理转换。
- 准备阶段仅校验最新 RL 候选命令；接管时统一切换输出来源和 `rl_enabled`。持续检查 HAL、观测和 RL 新鲜度；回中完成标记只在本轮激活内有效。
- 新增内置 HTTP 服务及静态页面。复用项目已有的 `cpp-httplib` 依赖和独立服务线程；更新 App 的 CMake 安装规则。
- 读网页快照不推进状态机或协议序号。网页线程不进行串口等待，避免轮询或多浏览器访问影响控制频率。

### 5.2 `fan_robot_hal`

- 修改 `FeetechSdkThread::initialize()` 的控制模式默认行为：探测完成后卸力，禁止自动上锁；启动部分失败时也对可通信轴尝试卸力。零位标定模式继续禁止运动和扭矩使能。
- `HalController` 根据 `enabled` 和本地 watchdog/故障状态管理扭矩：停止先零风力，再取消旧运动并卸力；扭矩切换只在状态变化时提交，不能 100 Hz 重复排队六个扭矩请求。
- 扩展 `Servo`、`ServoState`、`ServoBus` 和 SDK 请求完成接口，提供可确认的扭矩操作与反馈。保持每电机一个对象、唯一 SDK 线程；普通开环入队返回值不能当作卸力完成证明。
- 扩展 SDK 队列取消机制：关闭后清除未执行的位置目标及扭矩使能请求；取消标识/代次还要在真正调用 SDK 前检查，避免已取出待合并的旧请求漏过取消。
- 支持逐轴扭矩寄存器读回和错误上报；一轴失败不应阻止对其余可通信轴尝试卸力。反馈过期或通信断开时标记未知，不能将目标 `false` 填作实测 `false`。
- 处理首次上锁和再次上锁时的旧目标问题，确保新目标及速度/加速度配置生效后再发生预期回中运动。
- 修改 `MockServo` 保存扭矩状态，模拟卸力后保持当前反馈、不会因位置写入而产生运动；保留按轴 mock 与全局 mock 两种配置能力。
- `stop_locked()`、故障路径和 `shutdown()` 统一使用停风/取消/卸力流程。区分正常关闭可再激活与设备 `FAULT` 需处理后重启。

### 5.3 `fan_robot_perception`

- 新增独立的检测控制订阅和状态发布，默认关闭；`JpegPublicationRequest` 仍只控制调试图像传输。
- 检测关闭时不调用 `PerceptionSource::measure()`，清空滤波/跟踪状态并立即发布 `valid=false`。不能继续将预测位置在现有 80 ms 预测窗口内报告为有效。
- 保留 `PerceptionSource` 虚接口及配置工厂，AprilTag 和球轮廓两条路径共用同一启停控制，不在检测器内部各自维护业务状态。
- 新增跟踪器重置入口：恢复检测从新观测初始化，保留进程内递增消息序号，避免暂停前的滤波状态污染下一次激活。
- 检测开启确认由运行循环产生，不能由“订阅回调收到了 enabled”直接产生。配置/标定失败或相机错误要能通过视觉状态报告给 App。
- 本期“关闭检测”不要求释放相机；相机可持续采集供调试预览使用。相机/标定工具独占管理保持现状。
- 明确独立调试入口：需要脱离 App 做检测时显式选择调试模式，正常联机运行仍默认等待激活。

### 5.4 `fan_robot_rl`

- 改动集中在 `fan_robot_rl_eval/communication` 和两个 eval CLI，不改变训练环境、奖励、动作维度、气动模型或现有 checkpoint。
- 订阅 App 业务状态，区分本地仿真继续计算与允许向硬件输出。`--no-zenoh` 的离线评估/回放不需要等待 App。
- 策略加载后，在 `ACTIVE/ready` 使用本轮有效观测推理并发布候选 `FanCommand`，作为推理已就绪的依据。准备阶段不以 `rl_enabled` 阻止候选命令生成，实际硬件控制权由 App 接收侧仲裁。
- 只有 `ACTIVE/tracking` 且接管条件满足时，App 才允许 RL 目标进入 HAL；启动、关闭和准备期间的 RL 命令不能覆盖当前输出。RL 同时监听业务状态和阶段，关闭时停止推理输出并清除本轮缓存。
- 修复观测缓存：收到有效的 `valid=false` 消息后清除位置；缓存增加接收端单调时间和超时检查；关闭/重新激活也要清除。不能仅丢弃无效帧而继续用最后一次有效位置。
- 每轮激活重置上一轮滤波动作，以当前低风力/中心准备输出初始化控制，接管时沿用限幅与变化率约束，避免首帧动作突变。接管后观测或 RL 失效按第 4.5 节撤销控制并关闭，不自动回退到继续吹风。

### 5.5 `fan_robot_esp32` 与其他模块

- ESP32 已支持三路零油门及 100 ms 超时归零，本期不需要改变 UART 帧、PWM 实现或下沉 App 业务状态。
- `fan_robot_perception_debug_tools` 保留只读观察和 JPEG 开关；必要时补充“检测未开启”提示。
- `feetech_tools` 是独立串口调试工具，不能复用为 App 的设备执行通道，也不能与 HAL 同时占用同一舵机串口。
- 无需修改机械 STL、训练模型、标定文件格式或重复生成中心零位。

## 6. 消息协议设计

以下为建议字段及 key；实施时先创建 IDL，再编写收发逻辑。字段使用现有解释器支持的基础类型及数组，不引入嵌套消息或私有 JSON 跨进程协议。

| 方向 | 默认 Zenoh key | 消息 | 内容 |
| --- | --- | --- | --- |
| App → HAL | `fan_robot/hal/command` | 保留 `HalCommand` | `enabled` 与命名轴/风扇目标；HAL 自行管理扭矩使能、卸力和确认，不接受独立扭矩目标 |
| HAL → App | `fan_robot/hal/state` | 扩展 `HalState` | 保留硬件状态、位置/命令序号；增加与 `axis_names` 配对的 `bool[] axis_torque_enabled`、`bool[] axis_torque_valid`、`float64[] axis_torque_age_ms`、`bool[] axis_mock` |
| App → Perception | `fan_robot/perception/control` | 新增 `PerceptionControl` | `string stream_id`、`int64 sequence`、`int64 source_time_ns`、`string transition_id`、`bool enabled` |
| Perception → App | `fan_robot/perception/state` | 新增 `PerceptionState` | 自身流标识/序号/时间、已接受的控制流与序号、`transition_id`、实际 `bool detection_enabled`、`bool camera_ready`、`string fault` |
| App → RL/观察端 | `fan_robot/app/state` | 新增 `RobotState` | 流标识/序号/时间、`requested_state`、`state`、`phase`、`transition_id`、`reason`、`bool rl_enabled`（仅在 `ACTIVE/tracking` 时为 true） |
| Perception → App/RL | `fan_robot/rl/eval/ball_position` | 保留 `TrackedObservation` | App 和 RL 分别检查有效性、观测年龄及接收新鲜度；App 用于自动接管和运行中检查 |
| RL → App | `fan_robot/rl/fan_command` | 保留 `FanCommand` | 动作定义不变；准备阶段作为候选命令，控球阶段由 App 检查后转发 |

HAL 命令约束：

- 停止帧为 `enabled=false`，四个目标数组为空。HAL 清空未执行任务、停风并卸力；不能出现空名称数组配三个风力值。
- 激活、准备和控球帧为 `enabled=true`；HAL 完成目标预置与扭矩使能确认后执行输出。回中阶段风力为 0，准备完成后改为低风力，自动接管后改为经过检查的 RL 目标。
- HAL 负责保证卸力期间不执行运动或非零风力输出；`HalState` 中逐轴扭矩字段仅表示只读执行反馈，不授予 App 设备级扭矩控制权。
- 继承现有接收端 watchdog、流 ID、单调递增序号和退休流规则。重复/倒序消息不得刷新 watchdog，不能通过延迟的使能帧恢复运动。
- App 使用 `command_stream_id`、`applied_sequence` 及新鲜逐轴反馈核对执行结果。新一轮激活必须在上一轮关闭完成之后；仅位置已在零位不足以确认使能成功。

IDL 为严格 schema。`HalCommand` 保持原有字段；`HalState` 增加必填字段会影响旧二进制，实施时需同时更新并重建消息、App、HAL 及消费者，不默认兼容旧状态报文。`fan_robot_idl` 当前语法已足够，无须为此扩展解释器。
新状态/检测控制也要按接收时间判断新鲜度；`source_time_ns` 只用于追踪，不能跨主机直接相减判断超时。

## 7. 网页和配置

网页建议使用 App 独立端口 `8080`，与相机采集 `8002`、视觉调试 `8003`、舵机工具 `8088` 和 RL 可视化 `8989` 区分。端口及监听地址可配置。

页面提供“激活”“关闭”两个按钮和自动展示的启动待机状态，同时显示：

- 请求状态、当前完成状态、切换进度和失败原因。
- HAL/视觉是否在线、反馈是否过期；真实/全局 mock 标识，并在混合模式下区分各轴来源。
- 各轴位置反馈、回中是否完成、扭矩确认情况；风扇显示目标风力。
- 检测是否实际开启、当前是否检测到球；`ACTIVE` 内是等待就绪还是自动控球、尚未满足的接管条件及 RL 是否获得输出权限。

关闭按钮在激活等待中仍可用。页面不在点击后乐观显示成功，不自动重试激活，不因刷新/多开页面改变状态。

| HTTP 接口 | 约定 |
| --- | --- |
| `GET /` | 控制页面 |
| `GET /api/state` | 返回线程安全的状态快照及设备反馈，禁止缓存 |
| `POST /api/state` | 仅接受 `active` 或 `closed`；返回请求标识和当前阶段，异步操作使用 `202`；未知状态返回 `400`，关闭未完成时的激活返回 `409` |

HTTP 和 IDL 中的业务状态字符串统一使用小写 `startup/active/closed`，与本文大写状态名逐项对应。

建议增加的配置项：

| 位置 | 配置 | 作用 |
| --- | --- | --- |
| App `[web]` | `host`、`port` | 网页监听地址与端口 |
| App `[lifecycle]` | `active_fan_strengths` | 三路经标定的低风力目标；未配置/不合法时拒绝真实激活 |
| App `[lifecycle]` | `center_tolerance_rad`、`center_confirm_samples`、`activation_timeout_ms` | 基于新鲜位置反馈判定回中、限制切换等待 |
| App `[lifecycle]` | `hal_state_timeout_ms`、`perception_state_timeout_ms` | 判断模块是否仍在线 |
| App `[lifecycle]` | `observation_confirm_samples`、`observation_max_age_ms`、`observation_timeout_ms` | 自动接管前的连续有效球观测确认，以及运行中的观测有效期检查 |
| App `[control]` | 现有 `watchdog_ms` | 判定候选/控球 RL 命令的新鲜度；控球阶段超时撤销接管 |
| App/视觉 `[zenoh]` | 状态和检测控制 key、状态发布频率 | 跨进程协作；发布周期必须明显小于接收端超时 |
| 视觉控制配置 | `control_timeout_ms` | App 失联后停止检测 |

中心目标沿用标定零位，不复制第二份 tick/电机 ID 配置。Mock 可提供示例低风力，但必须标识为测试值，不能把它当作真实设备已验证值。

## 8. 实施顺序与验证

1. 先定义协议、状态语义和测试场景，明确旧版本配套升级方式。
2. 实现 HAL 默认卸力、扭矩确认、队列取消、再使能顺序及 Mock 行为；先用伪串口验证设备命令顺序。
3. 实现 App 三态、中心/低风力输出和 HAL 反馈确认，再接入视觉控制、`ready/tracking` 自动接管及 RL 输出仲裁。
4. 接入网页、部署配置和跨进程联调，最后开展实际设备验收。

训练、评估、回放和测试均按项目要求在 Docker 中执行；终端使用 zsh，Python 测试使用 venv 内的 `python3`。
建议扩展现有 App/HAL/视觉测试及 `tests/test_control_pipeline.py`，覆盖下列行为，不能只断言状态字符串变化：

| 场景 | 验证证据 |
| --- | --- |
| HAL 独立启动，App 尚未运行 | 风扇零输出；真实 SDK 路径无扭矩使能、无位置写入；逐轴卸力读回 |
| App 启动时 RL 已在持续发命令 | 仍为待机；轴目标不下发，风扇为零 |
| 不运行 RL，只点击激活 | 视觉开检测；按六个实测零位回中；到位后低风力；持续保持准备输出 |
| `ACTIVE/ready` 时 RL 已发命令，但球观测尚未就绪 | 未获授权的候选命令不覆盖中心/低风力 |
| 已回中且 HAL 正常、球观测连续有效、RL 候选命令新鲜有效 | 无须第二次点击，自动进入 `ACTIVE/tracking`；`rl_enabled=true`，风力和轴角度由 RL 动态控制 |
| 自动控球时轴正常离开中心 | 保持 `ACTIVE/tracking`，不重复回中，不因角度离开零位撤销正常控制 |
| 接管后球观测失效、RL 超时或主动 disabled | 撤销接管、停风并卸力；数据恢复不自动重新启用 |
| 回中途中点击关闭 | 先停风，取消未执行的旧运动和使能请求，逐轴卸力；不追加回中/位置保持 |
| 一轴拒绝卸力或响应超时 | 其余轴仍尝试卸力；失败轴标为未知/失败；网页不显示全轴卸力完成 |
| 关闭后重新激活 | 不重放旧目标；重新完成使能、回中、视觉确认，并等待本轮有效观测与新候选命令后自动接管 |
| 检测关闭/超时 | 不再调用检测器；观测立即无效；RL 的旧位置缓存被清除 |
| App 被强杀、网络断开、重复/乱序帧 | HAL 与视觉独立超时保护生效；旧帧不刷新 watchdog，不自动重新激活 |
| 全局 mock、混合 mock/真实轴 | 同一生命周期语义，反馈来源正确，mock 轴不访问串口 |
| 网页多开、刷新、重复点击 | 请求幂等；关闭可中断激活；无浏览器端自动激活 |

实际设备另需确认低风力确实出风、中心位置与机械装配一致、卸力时的机械状态以及再使能不跳向旧目标。Mock 与 ACK 不能代替这些实测。

## 9. 需要同步修订的现有文档

实现完成后同步更新，而不是在设计阶段将它们标为已实现：

- [2-fan_robot_hal_architecture.md](2-fan_robot_hal_architecture.md)：协议、启动默认使能和停机不卸力的旧语义。
- [3-hal_motor_architecture.md](3-hal_motor_architecture.md)：扭矩完成反馈、关闭时的队列取消及 SDK 线程执行顺序。
- [App README](../src/fan_robot_app/README.md)：网页入口、三态、低风力配置、自动接管条件及 RL 仲裁。
- [HAL README](../src/fan_robot_hal/README.md)：默认卸力、关闭与故障行为、Mock 扭矩状态。
- [Perception README](../src/fan_robot_perception/README.md)：检测控制与 JPEG 开关的区别、默认等待激活和独立调试入口。
- [消息 README](../src/fan_robot_msg/README.md) 与 [项目 README](../README.md)：新增协议、进程启动与配套构建说明。

## 10. 实施前需定下的参数/行为

1. 三路“低风力”的实测数值；本方案不指定未经标定的真实油门默认值。
2. 回中是否就是现有标定的 `0 rad`。本文按此设计；如指向的是工作区中心/悬浮点，需要另行定义工作姿态，不能改写电机标定零位。
3. 自动接管使用的连续观测确认样本数、观测年龄/接收超时阈值，以及首帧动作的过渡参数，需结合实际检测与推理频率确定。

**已确定的行为**：自动控球在 `ACTIVE` 内、硬件回中/扭矩确认、球观测和 RL 推理均就绪后接管，详见第 4.3 节；该行为不再是待定项。

关闭检测、关闭后可重新激活均按第 1 节的默认口径设计；如需保留关闭时的视觉预览，继续使用现有 JPEG 调试开关即可，预览不代表检测已开启。
