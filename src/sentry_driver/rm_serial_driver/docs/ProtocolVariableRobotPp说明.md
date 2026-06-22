# ProtocolVariableRobotPp 说明文档
本文档说明 `rm_serial_driver` 中的变长协议实现：`ProtocolVariableRobotPp`，对应源码：
- `src/protocol/variable_robot_protocol.cpp`
- `include/rm_serial_driver/protocol/variable_robot_protocol.hpp`

---

## 1. 概述
`ProtocolVariableRobotPp` 是一套**变长数据包**串口协议实现，使用 `VariablePacketTool` 完成收发：

- **数据包基础格式**：`[0xff][packet_id][payload...][0x0d]`
- **长度**：根据 payload 实际大小变化（不固定 64 字节）
- **CRC**：当前实现不使用 CRC（依赖帧头/帧尾做帧同步）

该协议通过 `packet_id` 区分不同业务数据（IMU、状态、调试包等），并提供 `parsePacket()` 统一解析入口。

---

## 2. 类对外接口与行为

### 2.1 构造/析构

- 构造函数会创建 `UartTransporter` 与 `VariablePacketTool`，并**启动两个线程**：
  - 发送线程：`sendDataThread()`
  - 接收线程：`receiveDataThread()`
- 串口如果构造时未打开不会报错退出：会在发送/接收线程内持续尝试 `open()`。
- 析构函数会将 `thread_running_` 置为 `false`，并 `join()` 两个线程，保证线程退出。

### 2.2 Protocol 基类接口（重要）

- `void send(const rm_interfaces::msg::GimbalCmd &)`
  - **仅用于兼容 Protocol 接口**，当前实现只打印 WARN，不发送数据。
- `bool receive(rm_interfaces::msg::SerialReceiveData &)`
  - **接收已由独立接收线程完成**，此函数当前直接 `return false`（保留兼容）。
- `getSubscriptions(node)`
  - 当前只订阅 `cmd_vel`（`geometry_msgs/msg/Twist`），将 `linear.x/y` 映射为 `vx/vy`，用于发送线程周期发送。
- `getClients(node)`
  - 当前返回空列表 `{}`。

> 因此：如果上层代码依赖 `Protocol::send/receive` 的同步收发语义，这份协议实现是"不对等"的：**发送依赖线程 + `sendRobotCmd()` 更新缓冲；接收依赖线程 + 回调**。

### 2.3 扩展接口

- `sendRobotCmd(const variable_robot_ros2::SendRobotCmdData &)`
  - 只做一件事：**线程安全地更新** `send_robot_cmd_data_`（发送线程会读这个缓存并发包）。
- `registerReceiveCallback(ReceiveCallback cb)`
  - 接收线程每收到一个完整 `VariablePacket` 会调用 `cb(packet_id, packet)`。
- `setEnableSendDebugPrint(bool)`
  - 开启后发送线程每秒打印一次统计（发送频率、vx/vy 等）。

---

## 3. 线程模型与时序

### 3.1 发送线程（200Hz）

发送线程固定周期运行：

- 周期：`SEND_INTERVAL_MS = 5ms`（约 **200Hz**）
- 行为：
  - 若串口未打开：尝试 `open()`，失败则 sleep 5ms 后继续
  - 复制 `send_robot_cmd_data_`（加锁）
  - 调用 `packSendData()` 组包并 `sendPacket()`
  - 可选：每秒输出一次统计（`enable_send_debug_print_` 为 true 时）

> 关键点：发送线程是"最后值保持"（Last-value hold）模式——上层不需要 200Hz 调用 `sendRobotCmd()`，只要更新一次缓存，线程会重复发送最新值。

### 3.2 接收线程（回调驱动）

接收线程持续循环：

- 若串口未打开：尝试 `open()`，失败则每 5 秒节流 WARN 日志，并 sleep 1 秒继续
- 若 `recvPacket(packet)` 成功：
  - 读取 `packet_id`
  - 若已注册 `receive_callback_`：立即回调（在接收线程上下文中执行）

> 注意：回调在接收线程中执行，回调里不要做长时间阻塞；如果需要复杂处理，建议回调里只做解析与投递（比如发布消息/放队列）。

---

## 4. 发送数据包格式（当前实现）

### 4.1 当前仅发送底盘速度的 vx / vy

`packSendData()` 当前只发送两个 `float`：

```
[0xff][ID_ROBOT_CMD][vx(float32)][vy(float32)][0x0d]
  1B    1B            4B          4B           1B
总长度 = 11B
```

对应实现使用 `__attribute__((packed))` 的临时结构体，确保 payload 紧凑：

- `speed_vector_vx` ← `cmd_data.vx`
- `speed_vector_vy` ← `cmd_data.vy`

### 4.2 cmd_vel 到发送缓存的映射

`getSubscriptions()` 中订阅 `cmd_vel`，映射关系：

- `cmd_data.vx = msg->linear.x`
- `cmd_data.vy = msg->linear.y`

---

## 5. 接收数据解析（parsePacket）

`parsePacket(packet_id, packet, void *data_struct)` 提供统一解析入口，根据 `packet_id` 选择解析函数：

- IMU：`ID_IMU / ID_IMU_CHASSIS / ID_IMU_YAW0` → `unpackImuData()`
- 事件：`ID_EVENT_DATA` → `unpackEventData()`
- 全机器人血量：`ID_ALL_ROBOT_HP` → `unpackAllRobotHpData()`
- 比赛状态：`ID_GAME_STATUS` → `unpackGameStatusData()`
- 机器人运动：`ID_ROBOT_MOTION` → `unpackRobotMotionData()`
- 地面机器人位置：`ID_GROUND_ROBOT_POSITION` → `unpackGroundRobotPositionData()`
- RFID：`ID_RFID_STATUS` → `unpackRfidStatusData()`
- 机器人状态：`ID_ROBOT_STATUS` → `unpackRobotStatusData()`
- 云台关节：`ID_JOINT_STATE` → `unpackJointStateData()`
- Buff：`ID_BUFF` → `unpackBuffData()`

多数 `unpack*` 内部通过 `packet.unloadToStruct(struct)` 直接把 payload 解析到 packed 结构体，然后再赋值到 `variable_robot_ros2::*` 的数据结构里。

### 5.1 时间戳处理

当前 `unpack*` 系列函数里统一设置：

- `xxx.time_stamp = 0;`（表示数据包内不携带时间戳）

上层如果需要时间戳，建议在收到包/发布 ROS 消息时用 `rclcpp::Clock().now()` 或节点 `now()` 进行填充。

---

## 6. 调试与日志

### 6.1 enable_data_print_

构造参数 `enable_data_print` 控制更多 `std::cout` 输出（例如线程启动、串口打开重试、首次接收包等）。

### 6.2 enable_send_debug_print_

通过 `setEnableSendDebugPrint(true)` 开启发送统计，每秒打印：

- 过去一秒发送包数量
- 当前 vx / vy
- 实际发送频率（Hz）

---

## 7. 集成与使用方式（建议）

### 7.1 在 SerialDriverNode 中使用

项目内已支持通过参数选择协议类型（见 `变长协议集成说明.md`）：

```yaml
serial_driver:
  ros__parameters:
    protocol: "variable_robot_pp"
    port_name: "/dev/ttyUSB0"
    enable_data_print: false
```

### 7.2 典型使用流程（上层）

- 创建 `ProtocolVariableRobotPp`
- 注册 `registerReceiveCallback()`：
  - 在回调里用 `parsePacket()` 将 `VariablePacket` 解析到对应结构体
  - 将解析结果发布到 ROS2 话题或转发到业务层
- 发送：
  - 若使用 `cmd_vel`：只需发布 `cmd_vel`，协议会自动订阅并转发（线程周期发送）
  - 或直接调用 `sendRobotCmd()` 更新发送缓存

---

## 8. 注意事项 / 常见坑

1. **不要依赖 `Protocol::receive()`**
   `receive()` 当前总是返回 `false`，接收请用 `registerReceiveCallback()`。

2. **不要依赖 `Protocol::send(GimbalCmd)`**
   `send(GimbalCmd)` 当前不发数据，仅用于兼容接口。

3. **回调在接收线程执行**
   避免在回调里做重计算或阻塞 IO，必要时将包投递到队列由其它线程处理。

4. **当前发送内容只有 vx/vy**
   发送线程实际只发送两个 float（底盘速度），不包含时间戳、不包含 wz、也不包含其它字段。

5. **结构体 packed 与跨平台**
   实现使用 `__attribute__((packed))`（GCC/Clang 风格）。若在 MSVC 环境编译，需要用 `#pragma pack` 或宏适配。

---

## 9. 相关文档

- `变长协议使用说明.md`：变长包通用机制与对比
- `变长协议集成说明.md`：在 `SerialDriverNode` 中如何通过参数启用
