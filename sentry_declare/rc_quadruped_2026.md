# Gazebo
```bash
source install/setup.bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py

bash ~/rc_quadruped_2026/scripts/start_gazebo.sh
```


# launch
```bash

bash ~/rc_quadruped_2026/scripts/start_sim.sh rmul_2025 False

// 启动Gazebo仿真+机器人+桥接
source install/setup.bash
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py

// 启动Gazebo仿真
source install/setup.bash
ros2 launch rmu_gazebo_simulator gazebo.launch.py

// 启动建图/导航程序
[建图]
source install/setup.bash
ros2 launch sentry_nav_bringup rc26_sim_launch.py \
    world:=rmul_2025_test \
    slam:=True

bash ~/rc_quadruped_2026/scripts/start_sim.sh rmul_2026 True
bash ~/rc_quadruped_2026/scripts/start_sim.sh rmul_2025_test True

[导航]
source install/setup.bash
ros2 launch sentry_nav_bringup rc26_sim_launch.py \
    world:=rmul_2025_test \
    slam:=False
bash ~/rc_quadruped_2026/scripts/start_sim.sh rmul_2026 False
bash ~/rc_quadruped_2026/scripts/start_sim.sh rmul_2025_test False



// 遥控小车移动#
source install/setup.bash
ros2 run rmoss_gz_base test_chassis_cmd --ros-args -r __ns:=/red_standard_robot1/robot_base -p v:=1.0 -p w:=0.8

// 保存地图
source install/setup.bash
ros2 run nav2_map_server map_saver_cli \
  -f /home/atlsa/rc_quadruped_2026/src/sentry_nav/sentry_nav_bringup/map/simulation/rmul_2025_test \
  --ros-args -r __ns:=/red_standard_robot1

// 修改机器人-去掉无用的东西--仅仅保留MID360、车体框架、轮子
source ~/rc_quadruped_2026/install/setup.bash
ros2 launch sentry_robot_description robot_description_launch.py

// 多点导航
[采集]
source ~/rc_quadruped_2026/install/setup.bash
ros2 launch sentry_nav_through_pose pose_collector_launch.py
[执行]
source ~/rc_quadruped_2026/install/setup.bash
ros2 launch sentry_nav_through_pose nav_through_pose_only_launch.py

```

# 调试
```bash
//  编译：
source install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --parallel-workers 10

//  查看TF --带命名空间
source install/setup.bash
ros2 run rqt_tf_tree rqt_tf_tree --ros-args -r /tf:=tf -r /tf_static:=tf_static -r  __ns:=/red_standard_robot1

//  查看TF
source install/setup.bash
ros2 run rqt_tf_tree rqt_tf_tree

// 保存为pdf
source install/setup.bash
ros2 run tf2_tools view_frames

// 打印速度数据
ros2 topic list


话题重映射 (Remappings)

("cmd_vel", "cmd_vel_controller")
含义：告诉平滑器：“不要去听 cmd_vel 了，去听 cmd_vel_controller 这个话题吧。”
背景：在你的系统里，TEB 局部规划器算出来的原始速度指令，发布在了 cmd_vel_controller 上。平滑器通过这行代码，接住了 TEB 发出的数据。

("cmd_vel_smoothed", "cmd_vel_nav2_result")
含义：告诉平滑器：“你处理完之后的速度，不要发到 cmd_vel_smoothed 了，改发到 cmd_vel_nav2_result 这个话题上。”
背景：你机器狗的底层运动学解算代码（或者是底盘驱动节点），正在监听 cmd_vel_nav2_result 这个话题来控制电机转动。

source install/setup.bash
ros2 topic echo /red_standard_robot1/cmd_vel_controller

source install/setup.bash
ros2 topic echo /red_standard_robot1/cmd_vel_nav2_result

source install/setup.bash
ros2 topic echo /cmd_vel

# 局部规划器
```bash
TEB_
```




# 重力对齐参数如何计算
```bash
重点在于对齐imu数据
gravity, gravity_init

source install/setup.bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py

source install/setup.bash
ros2 topic echo livox/imu

根据 IMU 线加速度值写入 gravity 和 gravity_init，注意重力方向加负号（一般跟打印的数据相反）
```
# 串口通信
```bash
编译：
colcon build --packages-select serial_deiver --symlink-install
source install/setup.bash

发送：
    vx
    wz

接收：
    抓取是否完成

```
# 决策
```bash
ros2 pkg create --build-type ament_cmake decision

要求：
首先小车会在起始区域，然后我会自己选择发布哪个抓取点位，即我需要你再定义一个抓取点位选择的参数，定义参数选项是1-1,1-2,1-3,2-1,2-2,2-3，对应的就是发布的第一个导航点位，然后到达点位以后进行识别，识别左右两侧的物块是什么以后
# 定义常量
uint8 GREEN_BOX = 1      # 绿色-食品
uint8 GREY_BOX  = 2      # 灰色-工具
uint8 BLUE_BOX  = 3      # 蓝色-仪器
uint8 RED_BOX   = 4      # 红色-药品
根据识别情况来进行决策

决策逻辑：
初始化定义
[点位]
起始坐标：从左往右，从后往前
抓取点位1_1： 第一排物资箱子1、2的中间
抓取点位1_2： 第一排物资箱子2、3的中间
抓取点位1_3： 第一排物资箱子3、4的中间

抓取点位2_1： 第二排物资箱子1、2的中间
抓取点位2_2： 第二排物资箱子2、3的中间
抓取点位2_3： 第二排物资箱子3、4的中间

物资箱子定义：共8个，两排，每排4个，间隔相等
定义如所示
请你给我对应的决策逻辑，而且还需要你给我进行计数，物资箱是否已经被搬运，归还区是否已经有物块了，放置的物块数目是多少



放置点位1：
放置点位2：
放置点位3：

记录


[通信]

1、 导航->电控：
    float32 vx;                  #  线速度 linear.x (4字节) 
    float32 wz;                  #  角速度 angular.z (4字节)
    uint8_t left_air_pump;       #  左气泵动作标志位 (1字节)  1：执行吸取动作 2：左臂放 3：右臂放 4：左右臂同时放
    uint8_t right_air_pump;      #  右气泵动作标志位 (1字节)  1：执行吸取动作 2：左臂放 3：右臂放 4：左右臂同时放 
    uint8_t left_arm;            #  左边臂动作标志位 (1字节)  1：执行吸取动作 2：左臂放 3：右臂放 4：左右臂同时放 
    uint8_t right_arm;           #  右边臂动作标志位 (1字节)  1：执行吸取动作 2：左臂放 3：右臂放 4：左右臂同时放  


2、 导航->视觉：
uint8 left_start             # 左相机开始识别标志位
uint8 right_start            # 右相机开始识别标志位

3、 视觉->导航
uint8 left_object            # 左吸盘吸取物体
uint8 right_object           # 右吸盘吸取物体


```