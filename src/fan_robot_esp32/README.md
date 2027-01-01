# fan_robot_esp32

ESP32 固件（`embed`）：接收 `fan_robot_hal` 串口下发的油门指令，转换为 3 路 ESC PWM 输出。

`fan_robot_app` 通过 Zenoh 将 `HalCommand` 交给 `fan_robot_hal`；HAL 按风扇名称、通道
和 LUT 得到三路归一化 ESC 油门，再经 UART1 下发到本固件。本固件转成航模标准 PWM
驱动电调。倾角舵机仍由 HAL 的飞特后端控制，不由 ESP32 控制。

运行拓扑只有三个实体：`app → hal → embed`。本固件中的 `fan_protocol`、`fan_control`、
`fan_debug` 和 `fan_pwm` 是组件/任务，不是独立进程。

烧录固件或使用台架工具前，先阅读[运行前安全说明](../../README.md#运行前安全说明)。

## 架构

```
主机 fan_robot_hal (hal)
   │  UART, 921600 8N1, 定长二进制帧
   ▼
fan_protocol  逐字节状态机解析 + CRC16 校验 + 范围检查
   ▼
fan_control   超时、调试停机与故障门控
   ▼
fan_pwm       throttle[0,1] -> 1000~2000us 脉宽 -> LEDC 占空比
   ▼
3× ESC
```

UART0 只提供 embed 内置的维护控制台，不改变正常的 UART1 控制链路。

| 路径 | 职责 |
| --- | --- |
| `components/fan_protocol/` | 帧协议解析与编码，纯 C，无 IDF 依赖 |
| `components/fan_control/` | 固件内部的输出状态、watchdog、调试停机和故障锁存 |
| `components/fan_debug/` | 固件内部 UART0 文本控制台行解析 |
| `components/fan_pwm/` | LEDC 驱动（`fan_pwm.c`）与纯函数映射（`fan_pwm_map.c`） |
| `main/main.c` | UART 初始化、接收循环、失联保护 |
| `test/` | 宿主侧单元测试，无需硬件 |
| `tools/send_throttle.py` | 一次性协议/台架测试辅助，与固件编码逐字节一致；不属于正式运行链路 |

## 串口协议

单向下行协议（主机 -> ESP32），当前无上行遥测。所有多字节字段一律**小端**。
规范实现见 [fan_protocol.h](components/fan_protocol/include/fan_protocol.h)
与 [fan_protocol.c](components/fan_protocol/fan_protocol.c)。

### 链路层

| 项 | 值 |
| --- | --- |
| 波特率 | 921600 |
| 数据格式 | 8N1，无流控 |
| 字节序 | 小端 |
| 建议指令频率 | 100 Hz（与 HAL 控制周期一致） |

### UART0 调试控制台

UART0 使用 115200 8N1。它属于 embed 固件，不是第四个进程；命令不会绕过固件门控。

```text
help
fan status
fan stats
fan config
fan stop
fan resume
```

`fan stop` 锁存三路零油门；持续收到 UART1 数据也不能解除。停止 HAL 并保持 UART1
静默至少 100 ms、确认零油门成功后，`fan resume` 才会回到等待状态。PWM 错误锁存后
必须重启 embed 处理。`fan status` 的输出记录表示软件写入成功，不代表实际转速。

### 帧结构

```
 0    1    2     3        4 .............. 15      16    17
┌────┬────┬─────┬────────┬───────────────────────┬─────┬─────┐
│ A5 │ 5A │ LEN │ MSG_ID │   payload (12 bytes)  │CRC_L│CRC_H│
└────┴────┴─────┴────────┴───────────────────────┴─────┴─────┘
     SOF        └────── CRC 覆盖范围 ───────────┘
```

| 偏移 | 字段 | 宽度 | 说明 |
| --- | --- | --- | --- |
| 0 | `SOF0` | 1 | 固定 `0xA5` |
| 1 | `SOF1` | 1 | 固定 `0x5A` |
| 2 | `LEN` | 1 | `MSG_ID + payload` 的字节数，**不含** SOF 与 CRC |
| 3 | `MSG_ID` | 1 | 消息类型，见下表 |
| 4.. | `payload` | `LEN-1` | 按 `MSG_ID` 解释 |
| 末 2 | `CRC16` | 2 | 小端；CRC-16/CCITT-FALSE，覆盖 `LEN`、`MSG_ID` 与 `payload` |

`LEN` 合法范围是 `1..33`（`FAN_PROTO_MAX_PAYLOAD` = 32），因此单帧最大 37 字节。
当前只定义了一种消息，实际帧长恒为 18 字节。

### 消息表

| MSG_ID | 名称 | LEN | payload | 方向 |
| --- | --- | --- | --- | --- |
| `0x01` | `SetThrottle` | `0x0D` | `float32 throttle[3]` | 主机 -> ESP32 |

`SetThrottle` 的三个 `float32` 依次对应 PWM 通道 0/1/2（即 `FAN_PWM_GPIO_0..2`），
取值范围 `[0.0, 1.0]`，`0.0` = 零油门脉宽，`1.0` = 满油门脉宽。通道顺序以
HAL 配置中的 `fans[].channel` 为准，不按风扇名称或旧方位角文档推断。

`0x00` 与 `0x02..0xFF` 未分配，收到即整帧丢弃。倾角伺服指令后续将占用新的 MSG_ID，
不改变帧结构。

### CRC-16/CCITT-FALSE

多项式 `0x1021`，初值 `0xFFFF`，不反射输入输出，无末异或。等价实现：

```c
uint16_t crc = 0xFFFF;
for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; ++b)
        crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
}
```

### 解析规则

固件用逐字节状态机解析，不做动态分配。状态流转：
`SOF0 -> SOF1 -> LEN -> BODY -> CRC0 -> CRC1`。

- **帧头容错**：等待 `SOF1` 时若又读到 `0xA5`，停留在原状态，因此 `A5 A5 5A` 可正确识别。
- **拒帧条件**：`LEN` 为 0 或大于 33；`MSG_ID` 未分配；`LEN` 与该消息不匹配；CRC 不符；
  任一油门值为 NaN/Inf 或落在 `[0,1]` 之外。
- **拒帧后果**：解析器立即复位到寻找 `SOF0`，错误计数 `errors` 自增，**上一条有效指令
  继续生效**；如果 embed 已处于调试停机或故障锁存，门控仍保持三路零油门。
- **重同步**：无需主机重发同步字节，下一个完整帧即可恢复。

发送端必须在发送前把油门校验到 `[0,1]`；embed 的协议层拒绝非法值，不做裁剪。
`send_throttle.py` 仅用于测试辅助，不属于正式运行链路。

### 超时与失效安全

固件侧 `FAN_CMD_TIMEOUT_MS`（默认 100ms）内未收到**合法**帧即强制全通道零油门，
并复位解析器。因此主机即使只想维持当前油门，也必须持续重发指令。

### 帧样例

`throttle = [0.0, 0.5, 1.0]`：

```
a5 5a 0d 01 00 00 00 00 00 00 00 3f 00 00 80 3f 95 34
```

`throttle = [0.1, 0.2, 0.3]`：

```
a5 5a 0d 01 cd cc cc 3d cd cc 4c 3e 9a 99 99 3e 15 e0
```

这两组样例已用于校验 C 与 Python 编码器的逐字节一致性。
用 `python3 tools/send_throttle.py --dry-run --throttle 0 0.5 1` 可复现第一组。

## 引脚与参数

在 [main/main.c](main/main.c) 顶部的宏中修改：

| 宏 | 默认值 | 说明 |
| --- | --- | --- |
| `FAN_UART_PORT` / `TX` / `RX` | `UART_NUM_1` / 17 / 16 | 指令串口 |
| `FAN_UART_BAUD` | 921600 | 需与主机一致 |
| `FAN_DEBUG_UART_PORT` / `TX` / `RX` | `UART_NUM_0` / 1 / 3 | embed 维护控制台 |
| `FAN_DEBUG_UART_BAUD` | 115200 | UART0 控制台波特率 |
| `FAN_PWM_GPIO_0..2` | 18 / 19 / 21 | 三路 ESC 信号线 |
| `FAN_PWM_FREQ_HZ` | 400 | PWM 帧率 |
| `FAN_PWM_MIN/MAX_PULSE_US` | 1000 / 2000 | ESC 行程，需按电调实测校准 |
| `FAN_CMD_TIMEOUT_MS` | 100 | 失联保护窗口 |
| `FAN_FRAME_TIMEOUT_MS` | 10 | 半帧接收超时 |

## 安全行为

- 上电后所有通道输出零油门脉宽，不自动 arm。
- 超过 `FAN_CMD_TIMEOUT_MS` 未收到合法帧即强制 disarm，防止主机崩溃时风扇维持转速。
- NaN、负值和越界油门在协议层和 PWM 写入口拒绝，不更新当前目标；持续拒帧最终由 watchdog 归零。

首次上电前请拆下桨叶或断开电池，先用示波器确认三路脉宽再接电调。

## 构建与烧写

需要 ESP-IDF v5.x，构建前先加载环境：

```bash
docker compose up -d --build dev
docker compose exec dev idf.py set-target esp32c3
docker compose exec dev idf.py build
docker compose exec dev idf.py -p /dev/ttyUSB0 flash monitor
```

项目 Dockerfile 默认安装 ESP-IDF `v5.5.4` 以及 `esp32,esp32c3` 两个目标。
如果实际板卡是经典 ESP32，先将 `set-target` 改为 `esp32`；编译工具链已经在同一镜像中。

## 测试

宿主侧单元测试覆盖帧往返、噪声重同步、CRC 错误、越界/NaN 拒绝、未知 MSG_ID、脉宽与
占空比映射，不需要硬件和 ESP-IDF：

```bash
make -C test test
```

## 联调

```bash
python3 tools/send_throttle.py --dry-run --throttle 0.5 0.5 0.5   # 打印帧十六进制
python3 tools/send_throttle.py --port /dev/ttyUSB0 --throttle 0.1 0.1 0.1
python3 tools/send_throttle.py --port /dev/ttyUSB0 --sweep --rate 50 --duration 10
```

`--sweep` 发送 0.2Hz、三相位差 120° 的正弦油门（幅值限制在 0.3 以内）用于台架辨识。
工具只用于 HAL 停止后的临时测试，不属于运行拓扑；参数非法时拒绝执行，退出时尽力写零油门，
不依赖固件超时保护。
