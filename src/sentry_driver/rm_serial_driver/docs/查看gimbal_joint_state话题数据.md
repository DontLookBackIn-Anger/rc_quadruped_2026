# 查看 `/serial/gimbal_joint_state` 话题数据指南

## 话题信息

- **话题名称**: `/serial/gimbal_joint_state`
- **消息类型**: `sensor_msgs::msg::JointState`
- **发布节点**: `serial_driver` 节点
- **数据内容**: 云台关节状态（pitch、yaw0、yaw1 及其累积角度）

## 方法1: 实时查看话题数据（最常用）

### 基本命令
```bash
ros2 topic echo /serial/gimbal_joint_state
```

### 输出示例
```
header:
  stamp:
    sec: 1234567890
    nanosec: 123456789
  frame_id: ''
name:
- 'gimbal_pitch_joint'
- 'gimbal_yaw0_joint'
- 'gimbal_yaw1_joint'
- 'gimbal_pitch_odom_joint'
- 'gimbal_yaw0_odom_joint'
- 'gimbal_yaw1_odom_joint'
position:
- 0.123  # pitch关节角度（弧度）
- 0.456  # yaw0关节角度（弧度）
- 0.789  # yaw1关节角度（弧度）
- 1.234  # pitch累积角度（弧度）
- 2.345  # yaw0累积角度（弧度）
- 3.456  # yaw1累积角度（弧度）
velocity: []
effort: []
```

### 只查看特定字段
```bash
# 只查看关节名称
ros2 topic echo /serial/gimbal_joint_state --field name

# 只查看位置数据
ros2 topic echo /serial/gimbal_joint_state --field position

# 查看特定关节的位置（需要结合其他工具）
ros2 topic echo /serial/gimbal_joint_state | grep -A 6 "position:"
```

---

## 方法2: 查看话题信息

### 查看话题类型
```bash
ros2 topic type /serial/gimbal_joint_state
```
输出: `sensor_msgs/msg/JointState`

### 查看话题详细信息
```bash
ros2 topic info /serial/gimbal_joint_state
```

### 查看消息结构定义
```bash
ros2 interface show sensor_msgs/msg/JointState
```

---

## 方法3: 查看话题发布频率

### 查看发布频率（Hz）
```bash
ros2 topic hz /serial/gimbal_joint_state
```

### 查看带宽使用情况
```bash
ros2 topic bw /serial/gimbal_joint_state
```

---

## 方法4: 使用 rqt 工具可视化

### 启动 rqt
```bash
rqt
```

### 在 rqt 中查看话题
1. 打开菜单: **Plugins** → **Topics** → **Topic Monitor**
2. 选择话题: `/serial/gimbal_joint_state`
3. 可以实时查看所有字段的值

### 使用 rqt_plot 绘制曲线
```bash
# 绘制所有位置数据
rqt_plot /serial/gimbal_joint_state/position[0]:position[1]:position[2]

# 只绘制 pitch 关节角度
rqt_plot /serial/gimbal_joint_state/position[0]

# 绘制 yaw0 和 yaw1
rqt_plot /serial/gimbal_joint_state/position[1]:position[2]
```

---

## 方法5: 使用 Python 脚本查看

创建脚本 `view_gimbal_joint_state.py`:

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

class GimbalJointStateViewer(Node):
    def __init__(self):
        super().__init__('gimbal_joint_state_viewer')
        self.subscription = self.create_subscription(
            JointState,
            '/serial/gimbal_joint_state',
            self.joint_state_callback,
            10)
        self.subscription  # 防止未使用警告

    def joint_state_callback(self, msg):
        self.get_logger().info('=' * 50)
        self.get_logger().info(f'Timestamp: {msg.header.stamp.sec}.{msg.header.stamp.nanosec}')
        
        for i, name in enumerate(msg.name):
            if i < len(msg.position):
                angle_deg = msg.position[i] * 180.0 / 3.14159  # 转换为度
                self.get_logger().info(f'{name:30s}: {msg.position[i]:8.4f} rad ({angle_deg:8.2f}°)')

def main(args=None):
    rclpy.init(args=args)
    viewer = GimbalJointStateViewer()
    rclpy.spin(viewer)
    viewer.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

运行脚本:
```bash
python3 view_gimbal_joint_state.py
```

---

## 方法6: 使用命令行工具格式化输出

### 使用 jq 格式化 JSON 输出（如果安装了 jq）
```bash
ros2 topic echo /serial/gimbal_joint_state --once | jq
```

### 使用 grep 过滤特定关节
```bash
# 查看 pitch 相关信息
ros2 topic echo /serial/gimbal_joint_state | grep -E "(pitch|position\[0\])"

# 查看 yaw0 相关信息
ros2 topic echo /serial/gimbal_joint_state | grep -E "(yaw0|position\[1\])"
```

---

## 方法7: 记录话题数据到文件

### 记录到 bag 文件
```bash
ros2 bag record /serial/gimbal_joint_state
```

### 回放 bag 文件
```bash
ros2 bag play <bag_file_name>
```

### 查看 bag 文件信息
```bash
ros2 bag info <bag_file_name>
```

---

## 数据字段说明

根据代码分析，该话题包含以下6个关节：

| 索引 | 关节名称 | 说明 | 数据来源 |
|------|----------|------|----------|
| 0 | `gimbal_pitch_joint` | Pitch关节角度（瞬时） | 云台顶端IMU的pitch |
| 1 | `gimbal_yaw0_joint` | Yaw0关节角度（瞬时） | yaw0的IMU的yaw |
| 2 | `gimbal_yaw1_joint` | Yaw1关节角度（瞬时） | 云台顶端IMU的yaw |
| 3 | `gimbal_pitch_odom_joint` | Pitch累积角度 | 累积值 |
| 4 | `gimbal_yaw0_odom_joint` | Yaw0累积角度 | 累积值 |
| 5 | `gimbal_yaw1_odom_joint` | Yaw1累积角度 | 累积值 |

**注意**: 
- 角度单位为**弧度（rad）**
- 转换为度: `角度(度) = 角度(弧度) × 180 / π`

---

## 快速检查命令集合

```bash
# 1. 检查话题是否存在
ros2 topic list | grep gimbal_joint_state

# 2. 查看话题信息
ros2 topic info /serial/gimbal_joint_state

# 3. 实时查看数据
ros2 topic echo /serial/gimbal_joint_state

# 4. 查看发布频率
ros2 topic hz /serial/gimbal_joint_state

# 5. 查看消息类型定义
ros2 interface show sensor_msgs/msg/JointState
```

---

## 常见问题

### Q1: 话题没有数据输出？
**检查步骤**:
1. 确认话题存在: `ros2 topic list | grep gimbal_joint_state`
2. 检查发布节点是否运行: `ros2 node list | grep serial`
3. 检查话题是否有发布者: `ros2 topic info /serial/gimbal_joint_state`

### Q2: 如何只查看特定关节的数据？
使用 Python 脚本或 `rqt_plot` 工具，可以单独绘制某个关节的角度曲线。

### Q3: 数据单位是什么？
- **位置（position）**: 弧度（rad）
- **速度（velocity）**: 弧度/秒（rad/s）- 如果发布的话
- **力矩（effort）**: 牛顿米（N·m）- 如果发布的话

### Q4: 如何将弧度转换为度？
```bash
# 使用 Python 计算
python3 -c "import math; print(f'{0.523599} rad = {0.523599 * 180 / math.pi:.2f}°')"
```

---

## 推荐使用场景

- **快速查看**: `ros2 topic echo /serial/gimbal_joint_state`
- **实时监控**: `rqt_plot` 绘制曲线
- **数据分析**: 记录到 bag 文件后分析
- **调试**: Python 脚本自定义输出格式
