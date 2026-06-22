# rm_serial_driver

FYT视觉24赛季串口通信模块

## fyt::SerialDriverNode

串口驱动节点

### 发布话题

*  `serial/receive` (`rm_interfaces/msg/SerialReceiveData`) - 下位机发送到上位机的数据
*  `tf` (`geometry_msgs/msg/TransformStamped`)              - 云台的tf变换
  
### Subscribed Topics

* `cmd_gimbal` (`rm_interfaces/msg/GimbalCmd`)      - 云台控制信息
* `cmd_chassis` (`rm_interfaces/msg/ChassisCmd`)    - 底盘控制信息

### 参数

* `target_frame` (string, default: "odom")      - 下位机欧拉角的相对坐标系
* `timestamp_offset` (double, default: 0.0)     - tf数据的时间戳补偿
* `port_name` (string, default: "/dev/ttyUART") - 串口设备对应的文件名
* `protocol` (string, default: "variable_robot_pp") - 协议类型（仅支持 variable_robot_pp）
* `enable_data_print` (bool, default: false)    - 是否打印串口读出的原始数据

## fyt::VirtualSerial

仿真串口驱动节点

### 发布话题

*  `serial/receive` (`rm_interfaces/msg/SerialReceiveData`) - 下位机发送到上位机的数据（固定数据）
*  `tf` (`geometry_msgs/msg/TransformStamped`)              - 云台的tf变换（固定数据）
  
### 参数

* `pitch` (double, default: 0.0)        - 固定的pitch角度
* `yaw` (double, default: 0.0)          - 固定的yaw角度
* `vision_mode` (int, default: 0)       - 视觉模式

## 变长协议（VariablePacket）

详细文档请查看 `docs/` 目录：

- `docs/文件说明.md` - 每个文件的用途说明
- `docs/变长协议使用说明.md` - 变长协议的使用指南
- `docs/变长协议集成说明.md` - 变长协议集成到 SerialDriverNode 的说明
- `docs/ProtocolVariableRobotPp说明.md` - variable_robot_pp 协议的详细说明（对应实现：`src/protocol/variable_robot_protocol.cpp`）
- `docs/TF树中大yaw不动问题排查.md` - TF 树中 yaw 角度不动问题的排查文档
- `docs/查看gimbal_joint_state话题数据.md` - 如何查看 gimbal_joint_state 话题数据的说明
