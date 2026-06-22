# ==================================================================
# 1 应用
# ==================================================================
## 1.1 编译
# 1.1.1 删除编译的缓存目录
```bash
cd ~/sentry_2026
rm -rf build/ install/ log/

1. 清理 FastDDS 共享内存残留（最关键的一步）
日志开头出现了满屏的：
[RTPS_TRANSPORT_SHM Error] Failed init_port fastrtps_port7413: open_and_lock_file failed
原因：ROS 2 默认的中间件 FastDDS 在使用共享内存（SHM）进行节点间通讯。当你上次用 Ctrl+C 强杀终端，或者仿真突然崩溃时，系统的共享内存文件没有被正确释放，被锁死了。这会导致 ROS 2 的话题通信看似正常，但实际上传输被静默拦截了（点云传不过去）。

解决方法：
在启动任何程序前，运行以下命令清理共享内存缓存（如果提示没有权限，可加上 sudo）：

Bash
rm -rf /dev/shm/fastrtps*
rm -rf /dev/shm/ROS2*
```
# 1.1.2 全局编译
```bash
source ~/sentry_2026/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 10

关于rose_map/ros_planner:

要先编译 
colcon build --packages-select rose_map
再全局编译  
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 10


```
## 1.2 仿真导航模式
```bash
bash ~/sentry_2026/scripts/start_sim.sh rmul_2026 False

bash ~/sentry_2026/scripts/start_sim.sh rmul_2025 False

bash ~/sentry_2026/scripts/start_sim.sh rmuc_2025 False

bash ~/sentry_2026/scripts/start_sim.sh rmuc_2026 False


```
## 1.3 仿真建图模式
```bash

bash ~/sentry_2026/scripts/start_sim.sh rmul_2026 True

bash ~/sentry_2026/scripts/start_sim.sh rmuc_2025 True

bash ~/sentry_2026/scripts/start_sim.sh rmuc_2026 True

Gazebo:
  启动仿真环境:
bash ~/sentry_2026/scripts/start_gazebo.sh rmul_2026 True

  控制机器人移动:
source ~/sentry_2026/install/setup.bash
ros2 run rmoss_gz_base test_chassis_cmd --ros-args -r __ns:=/red_standard_robot1/robot_base -p v:=1.0 -p w:=0.8

  机器人云台:
ros2 run rmoss_gz_base test_gimbal_cmd --ros-args -r __ns:=/red_standard_robot1/robot_base

  机器人射击:
ros2 run rmoss_gz_base test_shoot_cmd --ros-args -r __ns:=/red_standard_robot1/robot_base

```
## 1.4 实车导航模式
```bash
bash ~/sentry_2026/scripts/start_real.sh map_406_1_23 False

bash ~/sentry_2026/scripts/start_real.sh rmul_2026 False


```

## 1.5 实车建图模式
```bash
bash ~/sentry_2026/scripts/start_real.sh map_406_1_23 True

bash ~/sentry_2026/scripts/start_real.sh rmul_2026 True
```

## 1.6 保存栅格地图
### 1.6.1 仿真保存栅格地图
```bash
source ~/sentry_2026/install/setup.bash
ros2 run nav2_map_server map_saver_cli \
  -f /home/atlsa/sentry_2026/src/sentry_nav/sentry_nav_bringup/map/simulation/rmul_2026 \
  --ros-args -r __ns:=/red_standard_robot1

source ~/sentry_2026/install/setup.bash
ros2 run nav2_map_server map_saver_cli \
  -f /home/atlsa/sentry_2026/src/sentry_nav/sentry_nav_bringup/map/simulation/rmuc_2026_1 \
  --ros-args -r __ns:=/red_standard_robot1
```


### 1.6.2 实车保存栅格地图

```bash
// 限定命名空间red_standard_robot1会出错怎么办？
source ~/sentry_2026/install/setup.bash
ros2 run nav2_map_server map_saver_cli \
  -f /home/li-nav/sentry_2026/src/sentry_nav/sentry_nav_bringup/map/reality/test_rmul2025 \
  --ros-args -r __ns:=/red_standard_robot1
```


```bash
// 不限定命名空间
source ~/sentry_2026/install/setup.bash
ros2 run nav2_map_server map_saver_cli \
  -f /home/li-nav/sentry_2026/src/sentry_nav/sentry_nav_bringup/map/reality/test \
  --ros-args -r map:=/map
```

## 1.6.3 脚本保存pgm和pcd pcd无法保存，需要手动复制过来并编译
```bash
bash ~/sentry_2026/scripts/save_map_pcd.sh
```


## 1.7 查看tf tree -- already resolve
```bash

//  查看TF
source ~/sentry_2026/install/setup.bash
ros2 run rqt_tf_tree rqt_tf_tree --ros-args -r /tf:=tf -r /tf_static:=tf_static -r  __ns:=/red_standard_robot1


source ~/sentry_2026/install/setup.bash
ros2 run rqt_tf_tree rqt_tf_tree


// 保存为pdf
source ~/sentry_2026/install/setup.bash
ros2 run tf2_tools view_frames
```



## 1.8 查看端口号
```bash
cd /dev
ls
通过插拔来判断端口号
ls /dev/ttyUSB*
ls /dev/ttyACM*
```


## 1.9 通信协议 -- already resolve
```bash

测试串口
source ~/sentry_2026/install/setup.bash
ros2 launch rm_serial_driver serial_driver_launch.py


串口通信：获取数据：
  发送相对角度
  大yaw：
    roll
    pitch
    yaw


裁判系统：
  [!追击：]
  目标的位置：



串口通信：发送数据：
  速度参考系：大yaw
  vx: -vx
  vy: -vy
  wz:  wz


```
## 1.10 远程桌面NoMachine -- already resolve
```bash
插上Hdmi欺骗器,miniPC与PC在同一局域网下

查ip地址
ip addr

查路线
ip route
ping 192.168.1.50
ping 172.20.10.9

优先级
sudo nmcli con modify "Moon GoTo" ipv4.route-metric 10

重启连接
sudo nmcli con down "Moon GoTo"
sudo nmcli con up   "Moon GoTo"
```

## 1.11 保存3D点云
```bash
rosbag2 录制点云
ros2 bag record /livox/lidar

只录点云（推荐）：
ros2 bag record -o mid360_bag /livox/lidar
```

## 1.12 行为树

云台绝对角度控制
云台速度控制

## 1.13 关闭所有终端  -- already resolve
```bash
# 方法1：使用快速关闭脚本（推荐）
bash ~/sentry_2026/scripts/quick_kill.sh

# 方法2：使用完整关闭脚本
bash ~/sentry_2026/scripts/kill_all_ros2.sh

# 方法3：一键命令（复制到终端直接运行）
pkill -9 -f "ros2\|rviz\|gz\|gazebo\|ign\|python.*ros" && ros2 daemon stop
```

## 1.14 mid360重力对齐和SDF模型位置校准 -- already resolve
```bash
1、重力对齐
gravity, gravity_init

命令启动 ros2 launch livox_ros_driver2 msg_MID360_launch.py

新开一个终端使用 ros2 topic echo livox/imu 查看实时 IMU 数据
根据 IMU 线加速度值写入 gravity 和 gravity_init，注意重力方向加负号（一般跟打印的数据相反）


gravity: [-0.003, 0.162, -0.987]
gravity_init: [-0.003, 0.162, -0.987]


# 取多帧数据取平均值 -- 3.9 -- imu原始数据
gravity: [-0.026522, 0.239823, -0.968924]
gravity_init: [-0.026522, 0.239823, -0.968924]


# 稍微向上抬升1度
gravity: [-0.02656, 0.25708, -0.96603]
gravity_init: [-0.02656, 0.25708, -0.96603]


# 再向上抬 2 度（如果 1 度还不够）：
gravity: [-0.02656, 0.27390, -0.96139]
gravity_init: [-0.02656, 0.27390, -0.96139]


extrinsic_R: [1.0, 0.0, 0.0,                      # LiDAR 相对于 IMU 的旋转外参（3x3 矩阵）
              0.0, 1.0, 0.0,                      # IMU 内置，如果坐标系对齐则为单位矩阵
              0.0, 0.0, 1.0 ]                     # 如有标定偏差，需根据实际标定结果调整

2、SDF模型位置校准
/home/li-nav/sentry_2026/src/dependencies/sentry_robot_description/resource/xmacro/ares2026_sentry_robot.sdf.xmacro

<!--livox-->
<xmacro_block name="livox"
        prefix="front_"
        parent="chassis"
        pose="0.20089 0.00 0.13046 -0.1745 0 -1.5708"
        update_rate="20"
        samples="1875"/>
```

## 1.15 tf树逻辑问题 -- already resolve
# 读取话题通信内容：
```bash
ros2 topic list

ros2 topic echo /serial/gimbal_joint_state
ros2 topic echo /serial/gimbal_joint_state --field name
ros2 topic echo /serial/gimbal_joint_state --field position

# TF变换：
ros2 run tf2_ros tf2_echo chassis gimbal_yaw0_odom
ros2 run tf2_ros tf2_echo chassis gimbal_yaw0

ros2 param get /joint_state_publisher source_list

ros2 topic echo /joint_states --field name --field position
# 检查有没有 "gimbal_yaw0_odom_joint" 且值在变化
```



# ==================================================================
# 2 Myself‘s Module
# ==================================================================

## 2.1 FAST-LIO2
```bash
source ~/sentry_2026/install/setup.bash
ros2 launch FAST_LIO mapping.launch.py


source ~/sentry_2026/install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```


## 2.2 odin1--坏了 ？？ 开源一直跑不通
```bash
编译
cd src/odin_ros_driver/script
./build_ros2.sh

source ~/sentry_2026/install/setup.bash
ros2 launch odin_ros_driver odin1_ros2.launch.py

ros2 topic list | grep odin1

ros2 topic echo /odin1/image --once
ros2 topic echo /odin1/cloud_slam --once
ros2 topic echo /odin1/cloud_raw --once




echo '你的规则内容' | sudo tee /etc/udev/rules.d/99-odin-usb.rules

echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2207", ATTR{idProduct}=="0019", MODE="0666", GROUP="plugdev"' | sudo tee /etc/udev/rules.d/99-odin-usb.rules


```

## 2.3 pcd2pgm
```bash
source ~/sentry_2026/install/setup.bash
ros2 launch pcd2pgm pcd2pgm_launch.py

注意点云建立的方向

```

## 2.4 map_edit
```zsh

**快捷键说明：**
- ⬆️ / ⬇️：调整笔刷大小
- **Ctrl + Z**：撤销上一步修改
- **Shift + 左/右键**：画直线（起点-终点自动连接）

. install/setup.bash
ros2 launch map_edit mapeidt.launch.py
```


## 2.5 整车建模（TF Tree）
```bash
[全向轮1  全向轮0]
[舵轮2    舵轮3 ] 
查看机器人模型
source ~/sentry_2026/install/setup.bash
ros2 launch sentry_robot_description robot_description_launch.py
```


## 2.6 无建图导航

### 2.6.1 无地图导航：rose_map、rose_planning
LIO 里程计 + 局部滚动地图 + 局部规划器（最推荐、最成熟）
  这是目前在复杂场景下最稳妥的无建图方案
1. 高频状态估计 (State Estimation)： * 推荐算法：Point-LIO 或 FAST-LIO2。
  处理办法： Mid360 拥有非重复扫描特性并内置了优质的 IMU。使用 Point-LIO 处理 Mid360 的点云和 IMU 数据，可以输出极高频率（如 200Hz+）且极低漂移的实时里程计（Odometry）。这解决了“我在哪”的问题（相对于起始点的相对坐标）。
2. 局部感知与空间表达 (Local Perception)：
  推荐模块： rose_map 或基于 Ring Buffer 的局部体素栅格/代价地图。
  处理办法： 既然是无建图，我们就不维护庞大的全局地图。只需要提取里程计当前位姿周围（比如半径 5 米内）的实时点云，将其转化为局部代价地图（Local Costmap）或 3D 障碍物点云。随机器人移动，这个局部地图像“气泡”一样跟着机器人滚动更新，旧数据自动丢弃。
3. 局部路径规划 (Local Planning)：
  推荐模块： rose_planner、TEB (Timed Elastic Band) 或 DWA。
  处理办法： 将上游下发的目标点（Relative Goal）输入给局部规划器。规划器在局部的“气泡”地图中搜索出一条避开当前障碍物的平滑轨迹，并直接输出速度指令 cmd_vel 给底盘。

[!1.核心算法]
https://github.com/hyheiyue/rose_map

https://github.com/hyheiyue/rose_planner

[!2.点云算法]
https://github.com/SignalImageCV/scancontext
https://github.com/TixiaoShan/LIO-SAM/tree/ros2

https://github.com/gisbi-kim/SC-LIO-SAM?tab=readme-ov-file  只有ros1版本的



```bash
仿真启动：

# 使用完整关闭脚本
bash ~/sentry_2026/scripts/kill_all_ros2.sh

# 使用脚本快速开启
bash ~/sentry_2026/scripts/start_rose_sim.sh

# 使用程序：
1. 开启仿真
source ~/sentry_2026/install/setup.bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py

2. 启动rose
source ~/sentry_2026/install/setup.bash
ros2 launch sentry_nav_bringup ares_rose_sim_launch.py


Now :
  ESDF构建
  Rose Planner 配置



```

**常见问题：**
### 2.6.2 地图建模转点云
精度不够用()

### 2.6.3 自主探索建图
第一把：边建图边导航

### 2.6.4 stl->地图，再p图，然后无点云导航


## 2.7 RMCL2026 RMUC2026 仿真地图 -- already resolve
[!1.29] --
已有rmuc_2026.stl | rmul_2026.stl
rmuc: 28m * 15m
rmul: 12m * 8m
Gazebo_simulator: model、worlds

```bash


建图：
bash ~/sentry_2026/scripts/start_sim.sh rmul_2026 True

bash ~/sentry_2026/scripts/start_sim.sh rmuc_2026_1 True

bash ~/sentry_2026/scripts/start_sim.sh rmuc_2025 True

bash ~/sentry_2026/scripts/start_sim.sh rmul_2025 True

导航：
bash ~/sentry_2026/scripts/start_sim.sh rmul_2026 False

bash ~/sentry_2026/scripts/start_sim.sh rmuc_2026_1 False

bash ~/sentry_2026/scripts/start_sim.sh rmuc_2025 False

bash ~/sentry_2026/scripts/start_sim.sh rmul_2025 False


// 添加这个模块即可实现多点导航 --> 目前已经集成到tf树中，无需额外启动  
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_footprint --child-frame-id base_link \
  --ros-args -r /tf:=tf -r /tf_static:=tf_static -r __ns:=/red_standard_robot1

ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --roll 0 --pitch 0 --yaw 0 \
  --frame-id base_footprint --child-frame-id base_link

Gazebo:

  启动仿真环境:
    bash ~/sentry_2026/scripts/start_gazebo.sh


  控制机器人移动:
    source ~/sentry_2026/install/setup.bash
    ros2 run rmoss_gz_base test_chassis_cmd --ros-args -r __ns:=/red_standard_robot1/robot_base -p v:=2.0 -p w:=2.0


    source ~/sentry_2026/install/setup.bash
    ros2 run rmoss_gz_base test_chassis_cmd --ros-args -r __ns:=/blue_standard_robot1/robot_base -p v:=2.0 -p w:=2.0


  机器人云台:
    source ~/sentry_2026/install/setup.bash
    ros2 run rmoss_gz_base test_gimbal_cmd --ros-args -r __ns:=/red_standard_robot1/robot_base


    source ~/sentry_2026/install/setup.bash
    ros2 run rmoss_gz_base test_gimbal_cmd --ros-args -r __ns:=/blue_standard_robot1/robot_base



  机器人射击:
    source ~/sentry_2026/install/setup.bash
    ros2 run rmoss_gz_base test_shoot_cmd --ros-args -r __ns:=/red_standard_robot1/robot_base
    
    
    source ~/sentry_2026/install/setup.bash
    ros2 run rmoss_gz_base test_shoot_cmd --ros-args -r __ns:=/blue_standard_robot1/robot_base

  操作手端：
    python3 src/sentry_tools/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/player_web/main_no_vision.py

  裁判系统端：
    python3 src/sentry_tools/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/referee_web/main.py

```


## 2.8 决策 & BT tree & Groot2：

  [!Groot2]

  ~/Groot2/bin/groot2
  Port:1667

  [!决策+导航]

bash ~/sentry_2026/src/sentry_tools/rmu_gazebo_simulator/scripts/rmul2026_.sh

bash ~/sentry_2026/src/sentry_tools/rmu_gazebo_simulator/scripts/rmuc2026_.sh

bash ~/sentry_2026/src/sentry_tools/rmu_gazebo_simulator/scripts/rmul2026_rose.sh

bash ~/sentry_2026/src/sentry_tools/rmu_gazebo_simulator/scripts/rmuc2026_rose.sh

  # 1. 启动仿真
  ```bash

  控制红方哨兵：
  source ~/sentry_2026/install/setup.bash
  ros2 launch sentry_behavior sentry_behavior_launch.py namespace:=red_standard_robot1


  控制蓝方哨兵：
  source ~/sentry_2026/install/setup.bash
  ros2 launch sentry_behavior sentry_behavior_launch.py namespace:=blue_standard_robot1


  实车：
  source ~/sentry_2026/install/setup.bash
  ros2 launch sentry_behavior sentry_behavior_launch.py
  ``` 

  # 2. 发布裁判系统数据


  [!RMUL2026（小组循环赛，补给区/控制区/中心增益点）]
    测试红方哨兵（默认，不加参数）：
      source ~/sentry_2026/install/setup.bash
      python3 src/sentry_tools/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/referee_pub/referee_pub_rmul2026.py

    测试蓝方哨兵：
      source ~/sentry_2026/install/setup.bash
      python3 src/sentry_tools/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/referee_pub/referee_pub_rmul2026.py -n blue_standard_robot1

  [!RMUC2026（淘汰赛）]
    测试红方哨兵：
    source ~/sentry_2026/install/setup.bash
    python3 src/sentry_tools/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/referee_pub/referee_pub_rmuc2026.py -n red_standard_robot7

    测试蓝方哨兵：
    source ~/sentry_2026/install/setup.bash
    python3 src/sentry_tools/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/referee_pub/referee_pub_rmuc2026.py -n blue_standard_robot7

  [!发布裁判系统信息-仿真]
    source ~/sentry_2026/install/setup.bash
    python3 src/sentry_tools/rmu_gazebo_simulator/rmu_gazebo_simulator/scripts/referee_pub/referee_pub_example.py

[！NOTE：]

  [!单次发布比赛状态示例（比赛中，剩余120秒）]
    source ~/sentry_2026/install/setup.bash
    ros2 topic pub /red_standard_robot1/game_status sentry_interfaces/msg/GameStatus "{game_progress: 4, stage_remain_time: 120}" -1

发布机器人残血消息的命令
  1. 发布自身状态残血 (RobotStatus 话题)

  这条命令用于更新机器人自身的具体状态（红方哨兵 ID 为 7）：

  source ~/sentry_2026/install/setup.bash
  ros2 topic pub /red_standard_robot1/robot_status sentry_interfaces/msg/RobotStatus "{robot_id: 7, current_hp: 50, maximum_hp: 400}" -10

  把命令结尾的 -1（发布一次）改为 -r 10（以 10Hz 的频率循环发布）。这样可以强制行为树一直接收到残血状态：

  source ~/sentry_2026/install/setup.bash
  ros2 topic pub /red_standard_robot1/robot_status sentry_interfaces/msg/RobotStatus "{robot_id: 7, current_hp: 350, maximum_hp: 400}" -r 10

  source ~/sentry_2026/install/setup.bash
  ros2 topic pub /red_standard_robot1/robot_status sentry_interfaces/msg/RobotStatus "{robot_id: 7, current_hp: 50, maximum_hp: 400}" -r 10
  
  2. 发布全局血量残血 (RobotHp 话题)

  这条命令用于更新场上双方的血量对比（红 7 残血，蓝 7 满血）：
  source ~/sentry_2026/install/setup.bash
  ros2 topic pub /red_standard_robot1/robot_hp sentry_interfaces/msg/RobotHp "{red_7_robot_hp: 50, blue_7_robot_hp: 400}" -1


  [!监听比赛状态]
    ros2 topic echo /red_standard_robot1/game_status


  # 场地交互模块:Rfid

  rmul_2026.xml:
    小组循环赛的赛制：BO2
    淘汰赛赛制：BO3 或 BO5

    补给区：英雄、步兵、哨兵机器人占领己方补给区时，可以以每秒 25%上限血量的速度回血
    高地：
    控制区：若双方机器人同时位于控制区内，占领方遵循先到先得的原则，当一方机器人占领控制区时，对方每秒扣除 1 点胜利点，每当一方机器人战亡，该方扣除 20 点胜利点

    比赛开始：导航到控制区，小陀螺模式，检测血量，当血量低于400/5 = 80 时返回基地，同时开启追击模式，但是前提是不出控制区，保持对控制区的占领

  rmuc_2026.xml:




## 2.9 多点导航：
仿真中 navigate_through_pose -> 导航效果还行

实车中 navigate_through_pose -> 导航效果特别差


[!取代方案1：]
  1、现在已知地图上进行打点，保存点位到yaml文件
  2、读取yaml文件，依次发布导航点 -> 实现多点导航

  ### 2.9.1 采集导航点
  ```bash
  1、（手动模式 - 在RViz中点击标点）
  source ~/sentry_2026/install/setup.bash
  ros2 launch sentry_nav_through_pose pose_collector_launch.py

  2、（自动模式 - 按距离自动记录）
  ros2 launch sentry_nav_through_pose pose_collector_launch.py collector_mode:=auto collector_distance:=0.8
  ```
  ### 2.9.2 执行多点导航
  ```bash
  source ~/sentry_2026/install/setup.bash
  ros2 launch sentry_nav_through_pose nav_through_pose_only_launch.py
  ```


[!取代方案2：]
手动执行多点导航
### 2.9.3 采集导航点
```bash
1、（手动模式 - 在RViz中点击标点）
source ~/sentry_2026/install/setup.bash
ros2 launch sentry_nav_through_pose pose_collector_launch.py

2、（自动模式 - 按距离自动记录）
ros2 launch sentry_nav_through_pose pose_collector_launch.py collector_mode:=auto collector_distance:=0.8
```
### 2.9.4 执行多点导航
```bash
source ~/sentry_2026/install/setup.bash
ros2 launch sentry_nav_through_pose nav_through_pose_only_launch.py
```


## 2.10 自定义控制器
  [!NOTE:2026.3.2目前已经基本实现，还剩余路径跟踪效果调优问题]
  1.车头朝前跑 
  2.边跑边转向以求提高效率
  3.上坡对齐，过起伏路段问题
  ### 对于速度相关：
    1. 解除物理限速（必须修改）
      你现在的最大速度被硬编码卡在了 2.5 m/s。如果电机允许，首先要放开这个上限。
      v_linear_max: 从 2.5 提高到你期望的最高速度，比如 3.5 或 4.0。
      v_linear_min: 对应修改为 -3.5 或 -4.0（如果你允许它以同样速度后退）。
    2. 把“胡萝卜”放得更远（最关键）
      你的控制器会追踪前方的一个“虚拟目标点（Carrot）”。当前配置中，max_lookahead_dist: 1.0 把这个目标点死死限制在了最多 1 米远的地方。目标点太近，PID 控制器算出来的 lin_dist（位置误差）就小，车就跑不快。
      max_lookahead_dist: 从 1.0 提高到 1.5 甚至 2.5。视野放远，小车才有加速的空间。
      (注意：你的 lookahead_dist: 2.0 当前其实是失效的，因为你开启了根据速度动态缩放前瞻，最大值被 max_lookahead_dist 的 1.0 截断了。)
    3. 增强加速爆发力（可选微调）
      如果你觉得提速太慢（推背感不足），可以加大平移 PID 的比例系数。
      translation_kp: 现在的 3.0 其实还可以，但如果你想让小车像弹射一样起步，可以适当提高到 3.5 或 4.0。
    4. 减少不必要的减速（解决“终点前龟速”和“弯道过慢”）
      小车在接近终点或者过弯时会主动降速，如果这些降速范围太大，也会拉低平均速度。
      approach_velocity_scaling_dist: 目前是 1.0，意思是距离目标 1 米远就开始刹车减速。如果想要更激进，可以降到 0.6，让它靠近终点再猛踩刹车。
      reduction_ratio_at_high_curvature: 目前是 0.5（高曲率弯道减速 50%）。如果你的底盘很稳，过弯不怕侧翻，可以把这个值调高到 0.7 或 0.8，让过弯速度更快。



## 2.11 开机脚本程序自启动
  ```bash
    仿真：bash ~/sentry_2026/scripts/auto_start_sim.sh
        or
    实车：bash ~/sentry_2026/scripts/auto_start.sh

方案1：
    1、赋予脚本执行权限
    chmod +x /home/atlsa/sentry_2026/scripts/auto_start_sim.sh
        or
    chmod +x /home/atlsa/sentry_2026/scripts/auto_start.sh
    2、创建并编辑服务文件
    sudo nano /etc/systemd/system/sentry_autostart.service
    添加以下内容：

    [Unit]
    Description=Sentry 2026 Auto Start Service
    After=network.target

    [Service]
    Type=simple
    User=atlsa
    Environment=DISPLAY=:0
    Environment=PYTHONUNBUFFERED=1
    ExecStart=/bin/bash /home/atlsa/sentry_2026/scripts/auto_start_sim.sh
    Restart=on-failure
    RestartSec=5

    [Install]
    WantedBy=multi-user.target

    保存退出方法：

    按 Ctrl + O （字母O，不是零）准备保存。
    按 Enter 回车确认文件名。
    按 Ctrl + X 退出编辑器。

    3、重新加载、启用并启动服务
      1、让系统识别刚才写好的新服务：
        sudo systemctl daemon-reload
      2、设置开机自动启动：
        sudo systemctl enable sentry_autostart.service
      3、现在立刻启动它
        sudo systemctl start sentry_autostart.service
    4、检查状态和日志
      运行以下命令：
        sudo systemctl status sentry_autostart.service
        如果你看到高亮的 Active: active (running)，就说明大功告成了！你可以按键盘上的 Q 键退出状态页面。

        如果遇到任何问题，或者想看 ROS 2 节点的实时终端打印信息，直接看它的专属日志：
        journalctl -u sentry_autostart.service -f

   
   失效办法：
    sudo systemctl stop sentry_autostart.service
    sudo systemctl disable sentry_autostart.service

方案2：
  配置 Ubuntu 桌面开机自启（弹窗版）
    1. 打开终端，创建并编辑自启文件：
      mkdir -p ~/.config/autostart
      nano ~/.config/autostart/sentry_sim.desktop
    2、 将以下内容直接复制粘贴进去：
      [Desktop Entry]
      Type=Application
      # 下面这行的意思是：打开一个新终端，并在里面执行你的总控脚本
      Exec=gnome-terminal -- bash -c "/home/atlsa/sentry_2026/scripts/auto_start_sim.sh; exec bash"
      Hidden=false
      NoDisplay=false
      X-GNOME-Autostart-enabled=true
      Name=Sentry Simulation Autostart
      Comment=Auto start ROS2 simulation and behavior tree
    3、按下 Ctrl + O (字母O)，然后回车确认，再按 Ctrl + X 退出


  关闭方法：
    rm ~/.config/autostart/sentry_sim.desktop

  ```

## 2.12 姿态切换--利用行为树
  哨兵机器人开局默认处于移动姿态。姿态切换具有 5 秒的冷却时间。
# 姿态     默认效果                                                  下降后的效 - 每局中，哨兵机器人若累计处于一个姿态时间超过 3 分钟，该姿态效果下降 
  1、进攻姿态：获得3倍热量冷却增益，底盘功率降为1/2，获得25%易伤             获得 2 倍热量冷却增益，底盘功率降为 1/2，获得 25%易伤
  2、防御姿态：获得50%防御增益，底盘功率降为1/2，热量冷却速率降为1/3         获得 25%防御增益，底盘功率降为 1/2，热量冷却速率降为 1/3
  3、移动姿态：底盘功率上限提高为1.5倍，获得25%易伤，热量冷却速率降为1/3      底盘功率上限提高为 1.2 倍，获得 25%易伤，热量冷却速率降为 1/3

  1、装甲板受到连续打击报警，自身血量低于设定阈值，或遇到强力敌方（如英雄机器人）贴脸
  2、视觉识别到敌方装甲板，距离在有效射程内，且自身热量有上升趋势需要高频射击
  3、未发现敌人，且自身血量健康，未受到攻击 / 或需要快速脱离当前区域


## 2.13 点云倾斜怎么解决？
  建立的图是歪的 -- 机器人自身也是歪的

1. point-lio:
  命令启动 
  ros2 launch livox_ros_driver2 msg_MID360_launch.py

  新开一个终端使用 ros2 topic echo livox/imu 查看实时 IMU 数据
    ros2 topic echo livox/imu --field linear_acceleration

  根据 IMU 线加速度值写入 gravity 和 gravity_init，注意重力方向加负号
  目前：
  1. 原始平均值（单位：g）：
  x: $\approx 0.0192$
  y: $\approx -0.2384$
  z: $\approx 0.9692$(注：三个平方和开根号约等于 $0.998g$，非常符合当地重力加速度，说明数据很健康。)


  2. 最终填入配置文件的值：根据图片文档中的重要提示：“注意重力方向加负号”，因为静止时测得的是支持力（方向向上），而真实的重力方向是向下的。所以你需要将求得的平均值全部取反。
  建议你在 gravity 和 gravity_init 中填入以下参数：
  x: -0.0192
  y: 0.2384
  z: -0.9692

  gravity: [-0.0192, 0.2384, -0.9692]
  gravity_init: [-0.0192, 0.2384, -0.9692]

2. 机器人模型：
  根据重力获取自身的roll pitch yaw角度
  pose="0.20089 0.00 0.13046 0.2412 0.0192 -1.5708"

## 2.14 起伏路段跨越
  对齐后   发布导航目标点1,旋转180度
          发布导航目标点2,旋转180度
          发布导航目标点3
source ~/sentry_2026/install/setup.bash
ros2 launch sentry_nav_through_pose sequence_navigator.launch.py

source ~/sentry_2026/install/setup.bash
ros2 launch sentry_nav_through_pose qifu.launch.py  

source ~/sentry_2026/install/setup.bash
ros2 launch sentry_nav_through_pose spin_.launch.py  
  
  
  
  


  

  




