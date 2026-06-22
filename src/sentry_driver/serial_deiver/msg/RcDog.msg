# RC Dog 通信数据

# 定义常量 0=蓝,1=绿,2=红,3=灰
uint8 BLUE_BOX  = 0         # 蓝色-仪器
uint8 GREEN_BOX = 1         # 绿色-食品
uint8 RED_BOX   = 2         # 红色-药品
uint8 GREY_BOX  = 3         # 灰色-工具

# 定义参数

#1、 导航->电控：
float32 vx                   # 线速度 linear.x (4字节)
float32 wz                   # 角速度 angular.z (4字节)
uint8 left_air_pump          # 左气泵动作标志位 (1字节)  0：气泵松 1：气泵吸
uint8 right_air_pump         # 右气泵动作标志位 (1字节)  0：气泵松 1：气泵吸
uint8 left_arm               # 左边臂动作标志位 (1字节)  0：左臂抬起 1：左臂放下
uint8 right_arm              # 右边臂动作标志位 (1字节)  0：右臂抬起 1：右臂放下

#2、 导航->视觉：
uint8 left_start             # 左相机开始识别标志位
uint8 right_start            # 右相机开始识别标志位

#3、 视觉->导航
uint8 left_object            # 左吸盘吸取物体
uint8 right_object           # 右吸盘吸取物体
