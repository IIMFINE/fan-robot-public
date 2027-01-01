# HAL 电机侧代码架构设计

本文定义 `fan_robot_hal` 从 Zenoh 命令到舵机和风扇电机的代码边界、对象模型、线程模型和故障语义。
它是后续实现和重构的目标设计，优先解决设备抽象与串口线程归属问题。

本文只描述 HAL 内部及其设备侧链路，不重新定义跨进程消息字段。跨进程消息仍由
`fan_robot_msg` 定义、`fan_robot_idl` 解析，并通过 Zenoh 传输。

## 1. 设计目标和硬约束

HAL 接收 `fan_robot/hal/command` 上的 `HalCommand`，将命名轴角度和风扇油门转换成设备目标：

```text
Zenoh HalCommand
  -> IDL 解码与流检查
  -> HAL 命令验证和目标缓存
  -> 逻辑轴映射为 ServoId + tick
  -> 每个 Servo 对象提交自己的位置请求
  -> 进程唯一的 Feetech SDK 线程
  -> SMS_STS SDK
  -> 舵机总线
  -> 独立 ID 的 STS3215 舵机
```

同时，风扇油门走另一条设备链路：

```text
风扇逻辑目标
  -> 风扇名称/通道映射和 LUT
  -> ESP32 风扇协议
  -> ESP32 UART
  -> 3 路 ESC / 风扇电机
```

必须满足以下约束：

1. 每个有独立总线 ID 的舵机都是一个独立的 `Servo` 抽象对象。六个 ID 对应六个对象，
   对象身份在运行期间稳定，不能用一个带 ID 参数的总对象替代六个对象。
2. `Servo` 对象拥有自己的 ID、设备配置和反馈状态。它负责产生属于自己的设备请求，
   但不拥有串口文件描述符，也不直接调用 Feetech SDK。
3. 一个 HAL 进程只能有一个 Feetech SDK 执行线程。这个线程独占一个 `SMS_STS` 实例、
   舵机串口和全部 SDK 调用；其他线程不能调用 SDK。
4. Zenoh 回调、命令控制器、设备映射和 `Servo` 公共接口都不能直接访问串口或 `SMS_STS`。
5. 多轴命令必须先经过各个 `Servo` 对象，再由 SDK 线程调度。SDK 线程根据队列中当前可合并的
   位置请求选择单舵机 `WritePosEx` 或多舵机 `SyncWritePosEx`；选择权只属于 SDK 线程，不能由
   Zenoh 回调或单个 `Servo` 对象直接调用 SDK。
6. 任何设备请求都必须有截止时间。开环提交只返回入队结果；需要确认执行的诊断请求返回
   有界完成结果。禁止用无期限等待掩盖 SDK 线程或串口故障。
7. ESP32 风扇协议和 Feetech 舵机协议是两条独立设备链路，不能让风扇对象直接依赖 `SMS_STS`。

这里的“独立抽象”指独立对象和独立状态，不要求为每个 ID 编写不同的 C++ 类。六个对象可以
使用同一个 `FeetechServo` 具体类，但每个实例必须有唯一的 `ServoId`。

## 2. 总体组件关系

```mermaid
flowchart LR
    Z[Zenoh subscriber\nfan_robot/hal/command]
    C[MessageCodec\nIDL/MessagePack]
    H[HalController\n流、watchdog、状态机]
    R[DeviceRegistry\n名称 -> 轴/风扇配置]
    S[ServoRegistry\nServoId -> 独立 Servo 实例]
    E[FeetechSdkThread\n进程唯一 SDK 线程]
    A[FeetechSdkAdapter\n唯一 SMS_STS 所有者]
    U[Feetech UART\n共享舵机总线]
    M1[Servo id=1]
    M2[Servo id=2]
    M3[Servo id=3]
    M4[Servo id=4]
    M5[Servo id=5]
    M6[Servo id=6]
    F[FanRegistry / FanOutput]
    E32[ESP32 protocol writer]
    FU[ESP32 UART]
    ESC[3 路 ESC / 风扇电机]

    Z --> C --> H
    H --> R
    R --> S
    S --> M1
    S --> M2
    S --> M3
    S --> M4
    S --> M5
    S --> M6
    M1 --> E
    M2 --> E
    M3 --> E
    M4 --> E
    M5 --> E
    M6 --> E
    E --> A --> U
    U --> M1
    U --> M2
    U --> M3
    U --> M4
    U --> M5
    U --> M6
    H --> F --> E32 --> FU --> ESC
```

`ServoRegistry` 和 `FeetechSdkThread` 是两个不同的概念：

- `ServoRegistry` 持有六个有身份的逻辑设备对象，负责按 ID 找到正确的对象。
- `FeetechSdkThread` 不持有六个逻辑设备对象，它只负责执行带有 `ServoId` 的设备请求，
  并保证所有请求在同一 SDK 线程中访问同一个总线。

这样可以同时满足“每个电机独立抽象”和“SDK 只有一个线程”两个要求。

## 3. 从 Zenoh 到设备的执行路径

### 3.1 Zenoh 接收线程

`Transport` 订阅具体 key `fan_robot/hal/command`。回调只做以下工作：

1. 拷贝 payload 并通过 `MessageCodec("HalCommand")` 解码。
2. 记录接收时间。
3. 调用 `HalController::submit`。
4. 在控制器锁内更新命令流状态和逻辑目标缓存。

回调不执行以下操作：

- 不调用 `Servo::set_position`。
- 不调用 `ServoBus` 的串口方法。
- 不调用 `SMS_STS`、`WritePosEx`、`FeedBack` 或任何 SDK 方法。
- 不等待设备 ACK。

回调线程只负责接收和缓存目标。这样 Zenoh 的调度、网络延迟或回调重入不会直接占用设备串口。

### 3.2 HAL 控制循环

HAL 主控制循环按配置频率运行，默认为 100 Hz（周期 10 ms），与 App 的默认指令发布频率一致。
每次 tick 按以下顺序执行：

1. 检查命令流、序号、watchdog、`enabled` 和每个风扇的有效期。
2. 对有效命令调用 `DeviceRegistry`，将逻辑轴名和角度换算成 `ServoId`、tick。
3. 对本周期有新目标的轴，按目标顺序找到对应的 `Servo` 对象。
4. 让每个对象提交自己的位置请求，由 Feetech SDK 线程统一调度。
5. SDK 线程从队列中取出这些请求：只有一个可执行位置请求时使用 `WritePosEx`，有多个满足
   合并条件的请求时使用 `SyncWritePosEx`。
6. 控制器检查本批次请求是否全部入队；入队失败则进入 `FAULT`，不继续写风扇帧。
7. 全部入队后，将风扇逻辑油门经各自 LUT 转成 ESP32 三通道帧并发送，不等待 SDK 执行。
8. 分时读取各个 `Servo` 对象的缓存反馈，生成 `HalState`。

SDK 调度与控制循环异步执行。控制循环读取入队布尔值和 `FeedbackSnapshot`；诊断调用
通过 `set_position_with_ack` 等待 `ServoResult`，两条路径都不能直接操作 SDK。

### 3.3 位置命令序列

以下是一个包含 `fan0.y` 和 `fan1.x` 的命令的目标路径。两个 `Servo` 对象先分别提交请求，
SDK 线程在确认队列中有两个兼容位置请求后，可以将它们合并为一帧同步写：

```mermaid
sequenceDiagram
    participant Z as Zenoh callback
    participant H as HalController
    participant R as DeviceRegistry
    participant S1 as Servo(id=1)
    participant S4 as Servo(id=4)
    participant Q as FeetechSdkThread
    participant SDK as SMS_STS
    participant B as 舵机总线

    Z->>H: submit(HalCommand)
    H->>R: validate + angle_to_tick
    R-->>H: (id=1,tick=a), (id=4,tick=b)
    H->>S1: set_position(a, deadline)
    S1->>Q: enqueue(SetPosition{id=1,tick=a,group=g})
    Q-->>S1: bool 入队结果
    S1-->>H: bool 入队结果
    H->>S4: set_position(b, deadline)
    S4->>Q: enqueue(SetPosition{id=4,tick=b,group=g})
    Q-->>S4: bool 入队结果
    S4-->>H: bool 入队结果
    Q->>Q: 检查队列并合并兼容请求
    Q->>SDK: SyncWritePosEx([1,4],[a,b],...)
    SDK->>B: 多舵机同步写帧
    B-->>SDK: 传输完成
    SDK-->>Q: GroupResult(transport accepted)
```

`Servo(id=1)` 和 `Servo(id=4)` 是两个不同的对象。它们不会共享 ID、反馈缓存或配置；
它们只共享一个注入的 `ServoCommandPort`，即 Feetech SDK 线程的请求入口。合并发生在请求
已经离开对象之后，不改变对象的独立身份。

如果 SDK 线程取出 `id=1` 请求时队列中没有其他满足条件的请求，则同一条路径改为调用
`WritePosEx(1, a, ...)`。因此“单舵机还是多舵机写入”是队列调度结果，不是 `Servo` 类型
或上层命令格式决定的。

## 4. 舵机对象模型

### 4.1 身份和配置

每个轴配置在启动时生成一个不可变的 `ServoConfig`：

| 字段 | 作用 |
| --- | --- |
| `name` | HAL 逻辑名，例如 `fan0.y` |
| `id` | Feetech 总线 ID，1..253，进程内唯一 |
| `zero_tick` | 标定得到的参考 tick；Y 轴 `min_tick` 对应 `min_angle_rad`，X 轴中点对应 `0 rad` |
| `direction` | 角度到 tick 的安装方向 |
| `ticks_per_rad` | 角度换算系数 |
| `angle_reference` | 角度参考方式：`min_angle` 或 `zero` |
| `min/max_angle_rad` | 逻辑角度限制 |
| `min/max_tick` | 根据角度限制、参考 tick 和参考角度派生的运行时 tick 限制 |
| `speed` | 该对象的位置命令速度 |
| `acceleration` | 该对象的位置命令加速度 |

配置解析阶段必须拒绝重复逻辑名、重复 ID、非法范围和无法映射的风扇轴引用。
配置通过后，`ServoRegistry` 为每个 ID 创建一个对象：

```text
ServoRegistry
  ├── Servo(id=1, name=fan0.y)
  ├── Servo(id=2, name=fan0.x)
  ├── Servo(id=3, name=fan1.y)
  ├── Servo(id=4, name=fan1.x)
  ├── Servo(id=5, name=fan2.y)
  └── Servo(id=6, name=fan2.x)
```

对象不能在每次 tick 临时创建，也不能因为 `open()` 或 `close()` 替换。关闭只改变对象的
可用状态并使缓存失效，重新打开时复用相同对象并重新探测。

### 4.2 `Servo` 抽象接口

公共抽象只暴露设备语义，不暴露 SDK 类型：

```cpp
class Servo {
public:
  virtual ~Servo() = default;
  virtual ServoId id() const noexcept = 0;
  virtual ServoConfigView config() const noexcept = 0;
  virtual bool set_position(Tick tick, Deadline deadline, CommandOptions options = {}) = 0;
  virtual bool set_torque(TorqueState state, Deadline deadline) = 0;
  virtual CommandFuture set_position_with_ack(Tick tick, Deadline deadline,
                                               CommandOptions options = {}) = 0;
  virtual FeedbackSnapshot feedback() const noexcept = 0;
};
```

普通位置和扭矩请求通过 `ServoCommandPort::open_loop_submit` 返回 `bool`，只表示是否入队，
不创建 promise/future。诊断位置请求通过 `submit` 返回 `CommandFuture`，表达成功、设备错误、
超时、总线关闭和请求取消。`write_position` 是等待该诊断结果的有界便利接口。

`FeetechServo` 实例内部包含：

```text
FeetechServo
  ├── immutable ServoConfig
  ├── immutable ServoId
  ├── shared ServoCommandPort
  ├── atomic/thread-safe FeedbackSnapshot
  └── lifecycle/error state
```

它不包含：

- `SMS_STS` 对象；
- 串口文件描述符；
- `std::thread`；
- `SyncWritePosEx` 的数组缓存；
- 其他舵机的 ID 或状态。

### 4.3 对象方法的职责

`FeetechServo::set_position` 的职责只有三步：

1. 检查对象处于可接受命令的状态，并确认 tick 已由 HAL 映射层检查。
2. 创建 `SetPosition{id, tick, speed, acceleration, deadline, sequence}` 请求。
3. 通过共享 `ServoCommandPort::open_loop_submit` 提交请求，并返回是否成功入队。

它不能执行 `sdk.WritePosEx(...)`。实际 SDK 调用只能出现在 SDK 线程内部的适配器中。

反馈由同一个对象暴露：SDK 线程读到 `id` 的位置后，将结果写入该对象关联的线程安全状态；
控制线程调用 `feedback()` 只读取快照，不碰总线。

## 5. 进程唯一的 Feetech SDK 线程

### 5.1 所有权

`FeetechSdkRuntime` 是真实硬件后端的唯一舵机运行时。它创建且只创建一个：

```text
FeetechSdkRuntime
  ├── FeetechSdkThread       # 唯一 std::thread
  ├── FeetechSdkAdapter      # 唯一 SMS_STS
  ├── servo UART ownership   # 唯一串口所有权
  ├── request queue
  └── ServoRegistry           # 六个独立 Servo 实例
```

“进程唯一”是硬约束：

- 一个 `fan_robot_hal` 进程不能创建两个 Feetech SDK 线程。
- 一个进程不能为每个舵机创建一个 SDK 线程。
- `SMS_STS` 不能被复制、移动到其他线程或从 SDK 线程借出。
- `Servo` 对象只能持有 `ServoCommandPort` 引用/共享句柄，不能持有 `SMS_STS&`。
- 若同一进程需要多个逻辑使用者，必须共享同一个 `FeetechSdkRuntime`；工厂应拒绝第二个独立运行时。
- `fan_robot_hal` 和 `fan_robot_hal_calibrate_zero` 是两个不同进程，各自拥有一个运行时是允许的。

实现上优先使用依赖注入的单一运行时所有者，而不是隐藏的全局静态对象。这样测试可以注入
fake command port，且不会把进程级状态泄漏到其他测试。

### 5.2 请求队列

请求是数据，不是对 SDK 的函数回调：

```text
ServoRequest {
  ServoId id;
  Operation operation;       # Probe / SetTorque / SetPosition / ReadFeedback
  Tick tick;
  Speed speed;
  Acceleration acceleration;
  Deadline deadline;
  CommandSequence sequence;
  BatchId batch;
  Completion completion;
  FeedbackSink feedback_sink;
}
```

队列至少需要以下规则：

1. 所有入队操作都经过互斥保护和条件变量唤醒。
2. SDK 线程先取最高优先级请求，再在一个有界的合并窗口内查看后续队列。
3. 只有当请求都是位置操作、ID 不重复、速度/加速度兼容、deadline 仍有效，且属于同一个
   `BatchId` 或同一调度窗口时，才允许合并成一个 `SyncWritePosEx` 请求。
4. 合并条件不满足时，SDK 线程只取一个请求，调用单电机 `WritePosEx`，再处理下一个请求。
5. 合并窗口必须有上限，不能为了等待更多电机而阻塞 watchdog；窗口结束时已有一个请求也必须发送。
6. 位置、扭矩和探测请求优先于周期反馈请求，但同一时刻仍只有一个 SDK 调用。
7. 请求超过 deadline 时在调用 SDK 前丢弃；带完成句柄的请求得到 `expired`，开环请求没有
   后续返回值。不能把过期的位置目标发给舵机。
8. 传输错误使运行时不可用并取消队列、使反馈缓存失效；控制器通过后续提交或反馈检查发现
   故障。设备错误和 ACK 超时使当前请求失败，并取消同一非零批次的后续排队请求。
9. 运行时关闭后拒绝新请求并取消队列，带完成句柄的请求得到 `closed`，然后等待线程退出
   并调用 SDK `end()`。

合并是传输层优化，不改变对象层语义：每个 `Servo` 仍然创建自己的 `SetPosition` 请求，
存在的完成句柄仍然关联一个 `ServoId`。SDK 线程可以把多个句柄映射到同一个批量写结果；
开环请求不持有完成句柄。

`SyncWritePosEx` 在当前 Feetech SDK 中没有逐舵机 ACK。使用批量写时，只能确认同步写帧已经
完成发送，不能声称每个舵机分别返回了 ACK。若调用方要求逐舵机 ACK，调度器必须退回多个
`WritePosEx`，不能用批量写伪造更强的成功语义。

SDK 线程不把 `Servo` 公共方法重新入队。线程内部只执行请求和适配器调用，避免“worker 调用
`Servo::set_position`，而 `set_position` 再等待同一个 worker”的自等待死锁。

### 5.3 SDK 适配器边界

`FeetechSdkAdapter` 是唯一允许包含 `scservo/SCServo.h` 的实现组件。其接口可以是：

```cpp
class FeetechSdkAdapter {
public:
  void open(const ServoBusConfig &config);  // 仅 SDK 线程调用
  ServoResult probe(const ServoRequest &request);
  ServoResult set_torque(const ServoRequest &request);
  ServoResult set_position(const ServoRequest &request);
  GroupResult set_positions(const std::vector<ServoRequest> &requests);
  ServoResult read_feedback(const ServoRequest &request);
  void close() noexcept;
};
```

所有方法都只由 `FeetechSdkThread::run()` 调用。适配器负责：

- `SMS_STS::begin`、`Ping`、模式读取和 `EnableTorque`；
- `WritePosEx(id, tick, speed, acceleration)`；
- `SyncWritePosEx(ids, count, positions, speeds, accelerations)`；
- `FeedBack(id)` 和 `ReadPos(-1)`；
- SDK 返回值、`Error`、ACK、超时和串口断开的统一转换。

单电机和多电机写入都由同一个 SDK 线程执行。调度器根据队列条件选择适配器的
`set_position` 或 `set_positions`；`Servo` 对象不需要知道最终采用哪一种传输方式。
如果使用 `SyncWritePosEx`，适配器必须把“帧已发送”与“舵机逐个 ACK”区分开，
并把批量结果映射回每个 `ServoId` 的完成句柄。

## 6. 启动、反馈和关闭

### 6.1 启动顺序

启动由 `FeetechSdkRuntime::open()` 在 SDK 线程内完成：

1. 创建唯一 `SMS_STS` 并设置 `IOTimeOut`。
2. 打开配置的舵机 UART。
3. 按 `ServoRegistry` 中的每个实例发送 `Probe`：Ping、位置模式检查和首次反馈。
4. 只有全部实例探测成功后，才按配置逐个设置扭矩。
5. 标定模式要求扭矩关闭并读回确认；控制模式要求扭矩打开。
6. 将每个实例状态标记为 `Ready`，发布运行时可用信号。

任何实例探测失败都不能留下“前几个电机已启用、后几个未知”的半启动状态。启动失败时：

- 所有实例反馈缓存标记无效；
- 所有等待中的命令失败；
- SDK 线程关闭串口；
- 控制器进入 `FAULT`，不接收新的运动目标。

### 6.2 周期反馈

反馈轮询由 SDK 线程调度，按 ID round-robin 逐个提交 `ReadFeedback`：

```text
id=1 -> id=2 -> id=3 -> id=4 -> id=5 -> id=6 -> id=1 -> ...
```

每次反馈结果写回对应 `Servo` 实例的 `FeedbackSnapshot`：

```text
FeedbackSnapshot {
  position_tick;
  valid;
  sampled_at;
  last_error;
}
```

一个舵机的反馈失败只使该对象的缓存失效，不得覆盖其他对象的反馈。控制器根据缓存有效位
和年龄生成 `HalState`；反馈读取失败是否直接锁存 `FAULT`，由配置的安全策略决定，但不能继续
把失效值当成新反馈。

### 6.3 关闭顺序

收到 SIGINT、SIGTERM、传输异常或控制器进入 `FAULT` 后：

1. 停止接受新的 Zenoh 命令。
2. 清除控制器待发送的目标，不追加隐式回零或当前位置保持。
3. 向 ESP32 发送零油门（若风扇链路仍可用）。
4. 禁止新的舵机位置请求入队。
5. 让 SDK 线程完成当前有界请求，取消其余队列。
6. 使全部 `Servo` 反馈缓存失效。
7. 调用 SDK `end()`，关闭舵机 UART，join 唯一 SDK 线程。

关闭不代表舵机物理到位。已被舵机接受的最后一个位置目标可能继续执行；HAL 不在普通停机
路径中追加回零、保持或卸力命令。

## 7. 风扇电机链路

Feetech 舵机的“独立 ID 对象”规则不直接套用到 ESP32 风扇链路。ESP32 协议是一帧携带三个
通道的协议，三个 ESC 没有独立的 UART 请求/ACK，因此 HAL 使用：

```text
FanRegistry
  ├── Fan(name=fan0, channel=0, LUT)
  ├── Fan(name=fan1, channel=1, LUT)
  └── Fan(name=fan2, channel=2, LUT)
```

`Fan` 对象负责逻辑名称、通道和 LUT；`Esp32FanOutput` 负责将三个通道合并成一帧、计算 CRC
并写入 ESP32 UART。它不能依赖 `FeetechSdkThread` 或 `SMS_STS`。

当前协议没有上行执行确认，HAL 只能报告 UART 帧是否写出，不能报告 ESC 实际转速或电机是否
到位。风扇路径的串口所有权必须保持单一；如果以后把风扇写入改为异步，也只能增加一个独立的
ESP32 writer，不得把 ESP32 UART 操作塞进 Feetech SDK 线程。

## 8. 故障和部分成功语义

一个控制周期包含多个独立的 `Servo::set_position` 请求。控制器先提交本周期请求，再由 SDK
线程决定单写或批量写。单写和批量写都必须遵循以下语义：

- 在调用第一个对象前，先验证整批目标的 ID、tick、deadline 和重复项；
- 每个目标先由对应的 `Servo` 实例生成带有自身 `ServoId` 的请求；
- SDK 线程可将兼容请求合并成一帧，也可逐个调用 `WritePosEx`；
- 单写失败时取消同一非零批次的后续排队请求；带完成句柄的请求返回 `ServoId`、错误码和序号；
- 批量写的传输失败时，批内所有尚未确认的请求都失败；由于 SDK 没有逐舵机 ACK，不能把
  某一个成员单独标记为已执行；
- 已经成功发送的前序单写，或已经完成发送的批量帧，不回滚；
- 入队失败时控制器进入 `FAULT`；开环请求的后续设备错误或 ACK 超时不直接返回控制器，
  传输错误通过运行时和反馈状态传播。入队成功不能作为整批执行成功的依据。

因此，普通多轴写入是“多个独立 Servo 请求经过同一总线调度器”，可能落成单舵机写，也可能
落成一帧多舵机同步写。批量写只提供总线帧级发送，不保证舵机物理同时到位。
`servo_write_batches` 统计整批目标成功入队的次数，不表示传输完成或物理同时到位。

带完成句柄的请求结果至少区分：

| 结果 | 含义 |
| --- | --- |
| `accepted` | 单写收到有效 ACK，或批量写帧已完成发送 |
| `device_error` | 舵机返回错误状态 |
| `timeout` | 在 deadline 内未收到有效响应 |
| `transport_error` | 串口断开、短写或读写失败 |
| `expired` | 请求在进入 SDK 前已过期 |
| `closed` | 运行时已停止接收请求 |
| `cancelled` | 因前序故障或整体停机被取消 |

ACK 只表示设备协议层接收，不表示舵机已经运动到目标位置。物理位置必须通过后续该对象的
反馈快照判断。

## 9. 建议的代码布局

目标布局如下；可以逐步从现有 `scservo_bus.cpp` 拆分，先建立接口，再迁移实现：

```text
src/fan_robot_hal/include/fan_robot_hal/
  communication.hpp          # Zenoh、IDL、流检查
  controller.hpp             # watchdog、命令缓存、控制周期
  device_registry.hpp        # 逻辑名和配置映射
  servo.hpp                  # Servo、ServoId、ServoConfig、反馈快照
  servo_registry.hpp         # 每个 ID 一个 Servo 实例
  servo_command.hpp          # 请求、结果、deadline、完成句柄
  feetech_sdk_thread.hpp     # 进程唯一 SDK 线程和请求端口
  fan_output.hpp              # Fan/FanOutput 抽象
  hardware.hpp                # 真实/模拟后端工厂

src/fan_robot_hal/src/
  communication.cpp
  controller.cpp
  device_registry.cpp
  servo_registry.cpp          # 创建和查找六个 Servo 对象
  feetech_servo.cpp           # FeetechServo：对象状态和请求生成
  feetech_sdk_thread.cpp     # 唯一 worker、队列、生命周期
  feetech_sdk_adapter.cpp    # 唯一包含 SMS_STS.h 的适配器
  esp32_fan_output.cpp        # ESP32 帧和风扇 UART
  hardware.cpp
```

目标依赖方向：

```text
communication -> controller -> device_registry -> servo_registry
                                             -> Servo objects
Servo objects -> ServoCommandPort -> FeetechSdkThread
FeetechSdkThread -> FeetechSdkAdapter -> SMS_STS -> UART
controller -> Fan objects -> Esp32FanOutput -> ESP32 UART
```

以下依赖必须禁止：

- `communication.cpp` 依赖 `SMS_STS`；
- `controller.cpp` 直接包含 `SCServo.h`；
- `Servo` 公共头文件暴露 `SMS_STS` 类型；
- 单个 `Servo` 创建线程或串口；
- `FeetechSdkAdapter` 反向调用 Zenoh 或 `HalController`；
- `FanOutput` 复用 Feetech SDK 线程。

## 10. 从现有实现迁移到目标架构

现有 `scservo_bus.cpp` 将总线、线程、SDK、实例和反馈逻辑放在一个文件中，属于过渡状态。
迁移顺序应为：

1. 先抽出 `ServoId`、`ServoConfig`、`FeedbackSnapshot` 和 `ServoCommand` 类型。
2. 将六个 `ScservoServo` 实例放入独立的 `ServoRegistry`，保证 ID 到对象的一一对应。
3. 抽出 `FeetechSdkThread`，使 `SMS_STS` 和串口只在其 `run()` 内出现。
4. 把 `ScservoServo` 对 SDK 的直接引用改成 `ServoCommandPort`。
5. 将探测、扭矩、位置、反馈都改成带 ID 的队列请求；不再让对象接收 `SMS_STS&`。
6. 将普通多轴写入改成依次提交不同 `Servo` 实例的请求；由 SDK 线程根据队列选择
   `WritePosEx` 或 `SyncWritePosEx`，不要让上层直接选择 SDK 调用。
7. 将 ESP32 风扇链路保持为独立协议和独立串口所有者。
8. 通过 fake SDK port 和伪串口测试验证请求顺序、线程 ID、ACK、超时、关闭和重开。

迁移完成后，`write_positions_on_worker` 这个名字不应再承载设备对象逻辑。若保留类似调度函数，
它只能做“从请求队列取任务并交给 SDK adapter”的工作；电机身份和状态仍由各自 `Servo` 实例持有。

## 11. 验收标准

### 对象和映射

- [ ] 六个配置 ID 创建六个稳定的 `Servo` 实例。
- [ ] 任意两个实例的 ID、配置和反馈缓存互不共享。
- [ ] 重复 ID 在配置阶段拒绝，运行时不能动态创建未知 ID。
- [ ] 逻辑轴名只通过 `DeviceRegistry` 找到对应实例。

### SDK 线程

- [ ] 一个进程只有一个 `FeetechSdkThread` 和一个 `SMS_STS` 实例。
- [ ] 所有 `SMS_STS` 方法调用的线程 ID 相同，且等于 SDK worker 线程。
- [ ] Zenoh 回调和 HAL 控制线程不包含或调用 SDK。
- [ ] SDK 线程退出时取消排队请求，所有完成句柄都有明确结果。
- [ ] 位置、扭矩、探测和反馈请求共享同一串口所有权。
- [ ] 一个队列中只有一个可合并位置请求时使用 `WritePosEx`，有多个兼容请求时可使用
      `SyncWritePosEx`。

### 命令语义

- [ ] 普通多轴命令依次调用各个 `Servo` 实例。
- [ ] 单舵机和多舵机写入都经过同一个 SDK 线程，选择由队列条件决定。
- [ ] 批量写明确区分“帧已发送”和“逐舵机 ACK”，不能伪造逐舵机成功。
- [ ] 任一请求超时或设备错误都能定位到具体 `ServoId`。
- [ ] ACK 不被报告为物理到位，反馈快照单独维护有效性和年龄。
- [ ] 过期请求不会在 SDK 线程中继续发送。

### 测试

- [ ] fake SDK port 能验证六个 ID 的请求顺序和实例隔离。
- [ ] 伪串口能验证 SDK 调用全部发生在唯一 worker 线程。
- [ ] 伪串口能分别验证单请求 `WritePosEx`、兼容请求合并后的 `SyncWritePosEx`，
      以及不兼容请求不被错误合并。
- [ ] 覆盖 Ping、模式错误、扭矩失败、单电机 ACK 超时、串口断开和重开。
- [ ] 覆盖 Zenoh 回调线程与控制线程并发提交时没有直接设备访问。
- [ ] 覆盖 ESP32 三通道帧与 Feetech 请求互不干扰。
