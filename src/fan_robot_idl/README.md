# fan_robot_idl

`fan_robot_idl` 是一套参考 ROS 2 消息定义语法的轻量 IDL。它只描述
MessagePack 消息的字段和类型，不定义 RPC、服务、字段 ID 或传输协议。

IDL 文件用于生成或校验 MessagePack 编解码逻辑，不随消息一起传输。消息类型由
传输通道或调用方上下文确定。

## 语法

每个 `.idl` 文件定义一个消息，文件名就是消息类型名。每个非空行定义一个字段：

```text
类型 字段名
```

使用 `#` 添加单行注释：

```text
# 三维浮点数组
float32[3] values
```

第一版支持以下标量类型：

```text
bool
int8 int16 int32 int64
uint8 uint16 uint32 uint64
float32 float64
string
bytes
```

数组写在类型后面：

```text
float32[3] vector       # 定长数组
float32[3][3] matrix   # 多维定长数组
float32[] samples      # 变长数组
```

第一版不支持字段 ID、默认值、optional、常量、枚举、注解、union 和 service。

## 使用示例

例如，`Sample.idl` 可以定义为：

```text
uint64 sequence
float64 timestamp
float32[3] values
bool valid
```

## MessagePack 映射

消息编码为 MessagePack Map：字段名是字符串 key，字段值按 IDL 类型编码。
字段声明顺序不影响解码。

以上 `Sample` 消息编码前对应普通字典：

```python
{
    "sequence": 12,
    "timestamp": 0.24,
    "values": [0.1, 0.2, 0.3],
    "valid": True,
}
```

类型映射规则：

| IDL | MessagePack |
| --- | --- |
| `bool` | Boolean |
| `int*` / `uint*` | Integer |
| `float32` | Float 32 |
| `float64` | Float 64 |
| `string` | String |
| `bytes` | Binary |
| `T[N]` / `T[]` | Array |
| 消息 | Map |

整数在 MessagePack 中可以使用满足当前数值范围的最短编码；IDL 中的整数宽度决定
目标语言类型。动态消息将输入数值按 C 风格转换成目标类型，包括浮点转整数截断、
窄整数按目标位宽截断，以及零/非零数值转为布尔值。`float32` 和 `float64` 由编码器
按声明类型区分。

## 解码规则

- 所有声明字段都必须存在。
- 数值字段按声明的目标类型进行 C 风格转换，非数值字段必须匹配 IDL 类型。
- 固定数组维度必须符合 IDL；每个变长维度可以使用独立长度。
- 浮点数必须是有限值，不接受 NaN 和 Infinity。
- 未声明字段直接丢弃，重新编码时不会保留。
- 同一个 Map 中出现重复字段名时拒绝消息。
- 字段重命名、类型修改或维度修改属于不兼容变更，应发布新的消息类型或版本化通道。
