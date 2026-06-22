# sentry_nav_through_pose

多点导航功能包，用于采集导航点并执行多点导航。

## 功能说明

本包包含两个主要节点：

1. **pose_collector_node**: 采集导航点节点
   - 通过服务调用保存当前机器人位姿为导航点
   - 导航点自动保存到 YAML 文件中
   - 支持通过 TF 或话题获取当前位姿

2. **nav_through_pose_node**: 执行多点导航节点
   - 从 YAML 文件读取导航点
   - 依次发送导航目标到 Nav2
   - 支持循环导航模式

## 编译

```bash
cd ~/sentry_2026
colcon build --packages-select sentry_nav_through_pose
source install/setup.bash
```

## 使用方法

本包提供了三种启动方式：

### 方式1：分别启动采集节点和导航节点

#### 1.1 采集导航点（手动模式 - 在RViz中点击标点）

```bash

source ~/sentry_2026/install/setup.bash
ros2 launch sentry_nav_through_pose pose_collector_launch.py
```

在RViz中：
1. 点击工具栏中的 "2D Nav Goal" 按钮
2. 在地图上点击并拖拽设置导航目标点
3. 程序会自动保存该目标点为导航点（同时会发送给Nav2进行导航）

#### 1.2 采集导航点（自动模式 - 按距离自动记录）

```bash
ros2 launch sentry_nav_through_pose pose_collector_launch.py collector_mode:=auto collector_distance:=0.8
```

#### 1.3 执行多点导航

```bash
source ~/sentry_2026/install/setup.bash
ros2 launch sentry_nav_through_pose nav_through_pose_only_launch.py
```

### 方式2：同时启动采集节点和导航节点

```bash
ros2 launch sentry_nav_through_pose nav_through_pose_launch.py
```

也可以指定采集模式：

```bash
# 手动模式

ros2 launch sentry_nav_through_pose nav_through_pose_launch.py

# 自动模式（每0.8米记录一次）
ros2 launch sentry_nav_through_pose nav_through_pose_launch.py collector_mode:=auto collector_distance:=0.8
```

### 方式3：使用命令行参数（不推荐）

直接使用 ros2 run 启动节点：

```bash
# 手动模式
ros2 run sentry_nav_through_pose pose_collector_node --ros-args \
  -p mode:="manual"

# 自动模式
ros2 run sentry_nav_through_pose pose_collector_node --ros-args \
  -p mode:="auto" \
  -p auto_record_distance:=0.8

# 导航节点
ros2 run sentry_nav_through_pose nav_through_pose_node --ros-args
```

### 通用服务

无论使用哪种模式，都可以通过服务调用：

保存当前位姿为导航点：
```bash
ros2 service call /save_waypoint std_srvs/srv/Empty
```

清空所有导航点：
```bash
ros2 service call /clear_waypoints std_srvs/srv/Empty
```

导航点会自动保存到包的 `config/waypoints.yaml` 文件中。

## 参数配置

所有参数都整合在一个 YAML 文件中，通过节点名称区分。

### 统一配置文件 (nav_through_pose.yaml)

```yaml
# 采集节点参数
pose_collector:
  ros__parameters:
    waypoints_file: "waypoints.yaml"
    base_frame: "base_link"
    map_frame: "map"
    use_tf: true
    pose_topic: "/robot_pose"
    mode: "manual"           # "manual" 或 "auto"
    auto_record_distance: 0.8

# 导航节点参数
nav_through_pose:
  ros__parameters:
    waypoints_file: "waypoints.yaml"
    action_server_name: "navigate_to_pose"
    loop: false
    goal_tolerance: 0.5
```

### 采集节点参数 (pose_collector)

- `waypoints_file`: 导航点保存文件路径（默认: "waypoints.yaml"，保存在包的 config 目录）
- `base_frame`: 机器人基座坐标系（默认: "base_link"）
- `map_frame`: 地图坐标系（默认: "map"）
- `use_tf`: 是否使用 TF 获取当前位姿（默认: true）
- `pose_topic`: 位姿话题（当 use_tf 为 false 时使用，或自动模式时使用，默认: "/robot_pose"）
- `mode`: 采集模式，可选 "manual" 或 "auto"（默认: "manual"）
  - `manual`: 手动模式，订阅Nav2的 `/goal_pose` 话题，在RViz中点击 "2D Nav Goal" 标点
  - `auto`: 自动模式，根据 `auto_record_distance` 参数自动记录点位
- `auto_record_distance`: 自动记录距离阈值（米），仅在 mode 为 "auto" 时有效（默认: 0.8）

### 导航节点参数 (nav_through_pose)

- `waypoints_file`: 导航点文件路径（默认: "waypoints.yaml"，从包的 config 目录读取）
- `action_server_name`: Nav2 action 服务器名称（默认: "navigate_to_pose"）
- `loop`: 是否循环导航（默认: false）
- `goal_tolerance`: 目标容差，单位米（默认: 0.5）

## 导航点文件格式

导航点文件为 YAML 格式，示例：

```yaml
waypoints:
  - name: "waypoint_0"
    position:
      x: 0.0
      y: 0.0
      z: 0.0
    orientation:
      x: 0.0
      y: 0.0
      z: 0.0
      w: 1.0
  
  - name: "waypoint_1"
    position:
      x: 1.0
      y: 0.0
      z: 0.0
    orientation:
      x: 0.0
      y: 0.0
      z: 0.7071068
      w: 0.7071068
```

## 依赖

- ROS2 (Humble/Iron)
- Nav2
- yaml-cpp (系统库，通过 `sudo apt-get install libyaml-cpp-dev` 安装)

## 注意事项

1. 确保 Nav2 已经启动并运行
2. 确保 TF 树正确配置（如果使用 TF 模式）
3. 导航点文件路径支持相对路径（相对于包的 config 目录）和绝对路径
4. 如果某个导航点失败，节点会自动尝试下一个点

