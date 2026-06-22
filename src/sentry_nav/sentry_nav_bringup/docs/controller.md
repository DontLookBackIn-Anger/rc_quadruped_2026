# 1 -- Omni_Controller
```bash
controller_server:
  ros__parameters:
    use_sim_time: True
    odom_topic: odometry                               # 里程计话题名称
    controller_frequency: 20.0                         # 控制器运行频率（Hz）
    min_x_velocity_threshold: 0.001                    # X方向最小速度阈值，低于此值视为静止
    min_y_velocity_threshold: 0.05                     # Y方向最小速度阈值，低于此值视为静止
    min_theta_velocity_threshold: 0.001                # 角速度最小阈值，低于此值视为静止
    failure_tolerance: 0.3                             # 失败容忍度，控制器失败率超过此值将触发恢复行为

    # 进度检查器插件列表
    progress_checker_plugins: ["progress_checker"]
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.1                    # 必需移动半径（米），机器人在此时间内必须移动此距离
      movement_time_allowance: 10.0                    # 移动时间允许值（秒），超过此时间未移动足够距离视为卡住
      
    # 目标检查器插件列表
    goal_checker_plugins: ["general_goal_checker"]
    general_goal_checker:
      stateful: True                                   # 是否启用状态保持，保持目标检查状态
      plugin: "nav2_controller::SimpleGoalChecker"     # 目标检查器插件类型
      xy_goal_tolerance: 0.20                          # XY方向目标容差（米），到达此范围内视为到达目标
      yaw_goal_tolerance: 0.10                         # 航向角目标容差（弧度），约360度，基本不限制航向

    # 控制器插件列表
    controller_plugins: ["FollowPath"]

    # 全向PID控制器配置
    FollowPath:
      plugin: "sentry_omni_pid_pursuit_controller::OmniPidPursuitController"
      translation_kp: 3.0                              # 平移PID控制器的比例系数
      translation_ki: 0.1                              # 平移PID控制器的积分系数
      translation_kd: 0.3                              # 平移PID控制器的微分系数
      
      rotation_kp: 3.8                                 # 提高：让边走边转的力度更大，转得更迅速
      rotation_ki: 0.1                                 # 旋转PID控制器的积分系数
      rotation_kd: 2.2                                 # 提高：增加阻尼，防止车头转到位时左右摇晃

      enable_rotation: false                           # 是否启用旋转控制
      enable_path_alignment: false                     # 临时禁用路径对齐功能来验证问题
      path_alignment_base_frame: "base_footprint"      # 路径对齐使用的基座坐标系，车头方向为base_footprint或chassis
      path_alignment_tolerance: 0.1                    # 路径对齐角度容差 (rad)，角度差小于此值认为已对齐
      path_alignment_smoothing_factor: 0.2             # 角度平滑因子 (0-1)，越大越平滑但响应越慢，建议0.6-0.8
      path_alignment_deadzone: 0.08                    # 角度死区 (rad)，小于此值时不进行角度调整，避免摆动，建议0.03-0.08
      use_rotate_to_heading: false                     # 是否在开始前旋转到目标航向
      use_rotate_to_heading_treshold: 0.3              # 旋转到航向的阈值（弧度）

      transform_tolerance: 0.1                         # 变换容差（秒），TF变换的最大等待时间
      min_max_sum_error: 1.0                           # PID误差累积的最小最大值限制

      # 速度相关：
      use_velocity_scaled_lookahead_dist: true         # 是否根据速度缩放前瞻距离
      lookahead_time: 1.0                              # 前瞻时间（秒），用于速度缩放前瞻距离
      lookahead_dist: 1.5                              # 前瞻距离（米），控制器向前看的距离
      min_lookahead_dist: 0.5                          # 最小前瞻距离（米）
      max_lookahead_dist: 1.0                          # 最大前瞻距离（米）
      min_approach_linear_velocity: 0.5                # 接近目标时的最小线速度（m/s）
      approach_velocity_scaling_dist: 1.5              # 接近速度缩放距离（米），在此距离内开始减速
      use_interpolation: true                          # 是否使用路径插值

      v_linear_min: -3.0                               # 最小线速度（m/s），负值表示可后退
      v_linear_max: 3.0                                # 最大线速度（m/s）
      v_angular_min: -3.0                              # 最小角速度（rad/s），负值表示可反向旋转
      v_angular_max: 3.0                               # 最大角速度（rad/s）
      curvature_min: 0.4                               # 低曲率阈值，低于此值不减速
      curvature_max: 0.7                               # 高曲率阈值，高于此值大幅减速
      reduction_ratio_at_high_curvature: 0.5           # 高曲率时的速度降低比例，0.5表示减速50%
      curvature_forward_dist: 0.7                      # 前向距离（米），用于曲率计算
      curvature_backward_dist: 0.3                     # 后向距离（米），用于曲率计算
      max_velocity_scaling_factor_rate: 0.9            # 速度缩放因子的最大变化率，限制速度变化的平滑度

```
# 2 -- Dog_Controller
```bash
controller_server:
  ros__parameters:
    use_sim_time: True
    odom_topic: odometry                               # 里程计话题名称
    controller_frequency: 20.0                         # 控制器运行频率（Hz）
    min_x_velocity_threshold: 0.001                    # X方向最小速度阈值，低于此值视为静止
    min_y_velocity_threshold: 0.05                     # Y方向最小速度阈值，低于此值视为静止
    min_theta_velocity_threshold: 0.001                # 角速度最小阈值，低于此值视为静止
    failure_tolerance: 0.3                             # 失败容忍度，控制器失败率超过此值将触发恢复行为

    # 进度检查器插件列表
    progress_checker_plugins: ["progress_checker"]
    progress_checker:
      plugin: "nav2_controller::SimpleProgressChecker"
      required_movement_radius: 0.1                    # 必需移动半径（米），机器人在此时间内必须移动此距离
      movement_time_allowance: 10.0                    # 移动时间允许值（秒），超过此时间未移动足够距离视为卡住
      
    # 目标检查器插件列表
    goal_checker_plugins: ["general_goal_checker"]
    general_goal_checker:
      stateful: True                                   # 是否启用状态保持，保持目标检查状态
      plugin: "nav2_controller::SimpleGoalChecker"     # 目标检查器插件类型
      xy_goal_tolerance: 0.20                          # XY方向目标容差（米），到达此范围内视为到达目标
      yaw_goal_tolerance: 0.10                         # 航向角目标容差（弧度），约360度，基本不限制航向

    # 控制器插件列表
    controller_plugins: ["FollowPath"]

    # RC四足狗差速PID控制器配置 (胡萝卜纯追踪)
    FollowPath:
      plugin: "rc_pid_pursuit_controller::RCPidPursuitController"

      # ================== 移动PID (前进速度) ==================
      translation_kp: 2.0                              # P: 距离误差→速度增益，越大越激进追赶胡萝卜
      translation_ki: 0.05                             # I: 消除稳态误差，狗子建议小值防积分饱和
      translation_kd: 0.5                              # D: 阻尼项，抑制速度突变，越大加减速越平滑

      # ================== 转向PID (航向对准) ==================
      rotation_kp: 2.5                                 # P: 航向误差→角速度增益，越大转弯越猛
      rotation_ki: 0.05                                # I: 消除稳态偏航，建议小值
      rotation_kd: 1.8                                 # D: 阻尼防狗头摆动，越大越"粘滞"越稳

      enable_rotation: true                            # 必须开启，差速狗靠转向对准胡萝卜

      # ================== 原地转向 ==================
      use_rotate_to_heading: false                     # false=边走边转更自然，true=先对准再走(慢)
      use_rotate_to_heading_treshold: 0.3              # 原地转向触发阈值 (rad)，仅上项为true时生效

      transform_tolerance: 0.1                         # TF变换超时 (s)
      min_max_sum_error: 1.0                           # PID积分限幅

      # ================== 胡萝卜前瞻距离 ==================
      use_velocity_scaled_lookahead_dist: true          # 速度越快看得越远，路径跟踪更平滑
      lookahead_time: 1.2                              # 前瞻时间 (s)，越大弯道提前转向越多
      lookahead_dist: 0.6                              # 静态前瞻距离 (m)，速度缩放关闭时使用
      min_lookahead_dist: 0.3                          # 最小前瞻 (m)，低速近跟
      max_lookahead_dist: 1.0                          # 最大前瞻 (m)，高速远望

      # ================== 接近终点减速 ==================
      min_approach_linear_velocity: 0.08               # 终点蠕行速度 (m/s)，保证能跨过终点容差
      approach_velocity_scaling_dist: 0.8              # 距终点此距离内开始线性减速 (m)

      use_interpolation: true                          # 胡萝卜插值：平滑圆弧交点计算

      # ================== 底盘运动学极限 (差速狗) ==================
      v_linear_min: -0.35                              # 最大后退速度 (m/s)
      v_linear_max: 0.5                                # 最大前进速度 (m/s)
      v_angular_min: -1.9                              # 最大右转速度 (rad/s)
      v_angular_max: 1.9                               # 最大左转速度 (rad/s)

      # ================== 曲率限速 (弯道自动减速) ==================
      curvature_min: 0.3                               # 低曲率阈值 (1/m)，低于此值全速
      curvature_max: 0.6                               # 高曲率阈值 (1/m)，高于此值最大减速
      reduction_ratio_at_high_curvature: 0.4           # 高曲率时速度降至原速的40%
      curvature_forward_dist: 0.6                      # 曲率计算前探距离 (m)
      curvature_backward_dist: 0.2                     # 曲率计算后顾距离 (m)
      max_velocity_scaling_factor_rate: 0.9            # 速度缩放最大变化率，限制加减速突变
```
# 3 -- TEB_Controller
```bash
controller_server:
  ros__parameters:
    # ---------------- 基础设置 (Base) ----------------
    odom_topic: /odom                # 订阅的里程计话题，规划器依靠它获取机器狗当前的速度和位置
    use_sim_time: True               # 是否使用仿真时间 (在真实物理机器狗上运行必须设为 False)
    controller_frequency: 10.0       # 控制器主循环频率(Hz)。设为10表示每秒下发10次速度指令，四足狗需要较高频率来维持步态连贯
    
    controller_plugin_types: ["teb_local_planner::TebLocalPlannerROS"] # 声明加载的局部规划器插件类型(TEB)
    controller_plugins: ["FollowPath"]

    FollowPath:
      plugin: teb_local_planner::TebLocalPlannerROS

      # ---------------- 轨迹配置 (Trajectory) ----------------
      teb_autosize: 1.0                         # 允许 TEB 算法根据需要自动增加或删除轨迹上的位姿点(节点)
      dt_ref: 0.3                               # 规划轨迹上，相邻两个位姿点之间的期望时间间隔(秒)。0.3是精度与算力的良好折中
      dt_hysteresis: 0.1                        # 允许的时间间隔波动范围(dt_ref ± 0.1)。防止算法在增删节点时反复震荡
      max_samples: 500                          # 单条轨迹上最多允许存在的节点数，防止复杂环境下内存或算力爆炸
      global_plan_overwrite_orientation: True   # 强制局部规划器根据全局路径的切线方向，自动计算狗的身体朝向
      allow_init_with_backwards_motion: False   # 坚决不允许机器狗起步时倒车，因为后方盲区大且退步态不如前进稳定
      max_global_plan_lookahead_dist: 2.5       # 局部规划器向前考虑全局路径的距离(米)。设短一点(2.5m)让狗更专注眼前的避障
      global_plan_viapoint_sep: 0.5             # 从全局路径上每隔0.5米提取一个“必经点”(via-point)，局部轨迹会尽量穿过这些点
      global_plan_prune_distance: 1.0           # 机器狗走过后，自动裁剪掉后方1.0米以外的全局路径点，节省计算量
      exact_arc_length: False                   # 关闭精确弧长计算，采用欧式距离近似计算两点距离，能稍微提升优化速度
      feasibility_check_no_poses: 4             # 每次下发速度前，向未来预测4个位姿进行严格碰撞检测。数字越大，越不容易出现“狗头撞墙”
      publish_feedback: False                   # 关闭调试信息发布(包含完整轨迹的多边形等)，平时关掉可节省带宽，调试rviz时可开
          
      # ---------------- 机器人运动学限制 (Robot) ----------------
      max_vel_x: 0.7                            # 机器狗最大前进线速度(m/s)。0.7适合大部分机器狗的正常快走步态
      max_vel_x_backwards: 0.1                  # 最大倒车线速度(m/s)。限制到极低，仅作为万不得已卡死时的微调兜底
      max_vel_y: 0.0                            # 【关键】明确禁止横向平移速度(因为底层只接受vx和wz)
      max_vel_theta: 1.5                        # 机器狗最大转向角速度(rad/s)。四足狗原地转向能力强，可适当设大
      acc_lim_x: 1.5                            # 机器狗最大线加速度(m/s^2)。不要设太大，防止狗起步瞬间打滑或步态失衡
      acc_lim_theta: 3.0                        # 机器狗最大角加速度(rad/s^2)。狗躯干扭转响应快，可以相对线加速度设大些
      min_turning_radius: 0.1                   # 最小转弯半径

      # 机器人形状模型 (用于精确碰撞检测)
      footprint_model:                 # 开启多边形碰撞模型
        type: "polygon"                # 类型设为多边形(比圆形更贴合长条形的狗体，利于穿过狭窄门框)
        # 狗体的轮廓坐标。这里假设狗从中心算起，头长30cm，尾长25cm，左右各宽15cm。根据实物修改！
        #              左前角         右前角           右后角           左后角  
        vertices: [[0.30, 0.15], [0.30, -0.15], [-0.25, -0.15], [-0.25, 0.15]] 
        

      # ---------------- 目标容忍度 (GoalTolerance) ----------------
      free_goal_vel: False                      # 到达终点时速度是否可以不为0。设为False要求狗在终点必须完全停稳
          
      # ---------------- 障碍物配置 (Obstacles) ----------------
      min_obstacle_dist: 0.15                   # 狗的物理边界与障碍物之间必须保持的绝对最小安全距离(米)
      inflation_dist: 0.4                       # 障碍物惩罚膨胀区(米)。距障碍物0.15~0.4米内虽然绝对安全，但算法会施加代价惩罚促使狗远离
      include_costmap_obstacles: True           # 开启读取局部代价地图(Local Costmap)上的障碍物数据
      costmap_obstacles_behind_robot_dist: 0.5  # 规划时仅考虑狗后方0.5米内的障碍物(既然不怎么倒车，后方障碍物不用看太远)
      obstacle_poses_affected: 20               # 空间中一个障碍物会影响其附近多少个轨迹点。设大一点(20)能让狗更早开始绕弯，走位更丝滑

      costmap_converter_plugin: "costmap_converter::CostmapToPolygonsDBSMCCH" # 使用插件将栅格代价地图聚类成多边形，极大降低TEB优化耗时
      costmap_converter_spin_thread: True       # 为代价地图转换器开启独立计算线程，防止阻塞主控频率
      costmap_converter_rate: 5                 # 转换器的刷新频率(Hz)

      # ---------------- 优化器权重与参数 (Optimization) ----------------
      # TEB 本质是一个基于图优化的算法，权重(weight)越大，优化器越优先满足该条件
      no_inner_iterations: 5           # TEB 内层图优化的迭代次数(负责优化位姿、速度)
      no_outer_iterations: 4           # TEB 外层图优化的迭代次数(负责更新障碍物关联、更新多边形)
      optimization_activate: True      # 开启图优化(必须开启，否则算法不工作)
      optimization_verbose: False      # 关闭终端打印优化过程的详细日志
      penalty_epsilon: 0.1             # 软约束惩罚的缓冲范围，给速度、加速度等硬性限制留 10% 的数学余量防止无解
      obstacle_cost_exponent: 4.0      # 障碍物排斥力的非线性指数。设为4表示越靠近障碍物，惩罚呈指数级剧烈增长
      
      weight_max_vel_x: 2.0                   # 满足最大线速度约束的权重
      weight_max_vel_theta: 1.0               # 满足最大角速度约束的权重
      weight_acc_lim_x: 1.0                   # 满足最大线加速度约束的权重
      weight_acc_lim_theta: 1.0               # 满足最大角加速度约束的权重
      weight_kinematics_nh: 1000.0            # 【核心】非完整运动学约束权重。设为极高(1000)，死死卡住只能输出vx和wz的特性，禁止侧滑位移
      weight_kinematics_forward_drive: 100.0  # 【核心】强迫症级别倾向于前进。设高(100)让狗极度厌恶倒退，逼迫它先原地掉头再往前走
      weight_kinematics_turning_radius: 0.0   # 最小转弯半径惩罚权重。因为是可原地旋转的底盘，设为0，不加惩罚
      weight_optimaltime: 1.0                 # 追求到达终点时间最短的权重
      weight_shortest_path: 0.0               # 追求总路径最短的权重(通常时间最短和路径最短冲突，保留最优时间即可)
      weight_obstacle: 100.0                  # 避障权重。设大保证绝不撞墙
      weight_inflation: 0.2                   # 远离障碍物(进入0.4m膨胀区内)的轻微惩罚权重
      weight_dynamic_obstacle: 10.0           # 动态障碍物避障权重(系统若接入了动态跟踪可生效)
      weight_dynamic_obstacle_inflation: 0.2  # 动态障碍物膨胀区的惩罚权重
      weight_viapoint: 10.0                   # 贴合全局路径必经点的权重。设10让狗大致跟着全局路线走，但遇到障碍有足够的自由度偏离去绕路
      weight_adapt_factor: 2.0                # 算法内部在迭代时动态调整某些障碍物权重的放大因子

      # ---------------- 同伦类/多拓扑规划 (Homotopy Class Planner) ----------------
      # 这部分允许规划器同时探索多条“走法不同”的路径 (比如同时算出从柱子左边绕和右边绕的路径，并选最优)
      enable_homotopy_class_planning: True # 开启多拓扑路径并行探索
      enable_multithreading: True      # 开启多线程加速探索计算
      max_number_classes: 3            # 内存中最多同时保留3条不同走法的候选路径(四足狗算力有限，设3足矣，不用默认的4或5)
      selection_cost_hysteresis: 1.0   # 路径切换的代价滞后量。防止狗在“左绕代价100”和“右绕代价99”之间反复横跳(精神分裂)
      selection_prefer_initial_plan: 0.9 # 给当前正在走的路径打个0.9折的优惠，鼓励“将错就错”走到底，避免频繁变道
      selection_obst_cost_scale: 100.0 # 评估多条路径好坏时，将障碍物代价放大100倍考量(安全第一)
      selection_alternative_time_cost: False # 评估候选路径时，不把时间成本作为决定性因素
      roadmap_graph_no_samples: 15     # 为了寻找不同路线，在局部空间内撒15个随机采样点
      roadmap_graph_area_width: 5.0    # 随机采样区域的宽度(5米宽)
      roadmap_graph_area_length_scale: 1.0 # 随机采样区域的长度比例因子
      h_signature_prescaler: 0.5       # 判断两条路径是否属于同一拓扑(同一走法)的内部复数缩放参数
      h_signature_threshold: 0.1       # 区别两个拓扑路线的阈值
      obstacle_heading_threshold: 0.45 # 评估拓扑时，障碍物朝向的判定阈值
      switching_blocking_period: 0.0   # 切换不同路线后的强制冷却时间(0表示不冷却)
      viapoints_all_candidates: True   # 要求所有的候选路线都必须尽量穿过全局规划的必经点
      delete_detours_backwards: True   # 自动清理掉那些“为了绕路而往后退”的蠢路线
      max_ratio_detours_duration_best_duration: 3.0 # 如果某条绕远路的预计耗时是最佳路径的3倍以上，直接作废该路线
      visualize_hc_graph: False        # 关闭 rviz 中的拓扑搜索图可视化(节省系统开销)
      visualize_with_time_as_z_axis_scale: 0.0 # 3D可视化参数，这里关闭

      # ---------------- 恢复与防卡死机制 (Recovery) ----------------
      shrink_horizon_backup: True      # 当狗陷入死胡同发现所有路径都撞墙时，允许临时缩短“目光”视野，尝试只看眼前找条出路
      shrink_horizon_min_duration: 10.0 # 视野缩短的极限时间(至少要往未来看10秒的范围，不能完全变瞎)
      oscillation_recovery: True       # 开启震荡恢复。如果检测到狗在原地不停哆嗦、反复横跳，会触发清除机制
      oscillation_v_eps: 0.1           # 线速度震荡的判断阈值
      oscillation_omega_eps: 0.1       # 角速度震荡的判断阈值
      oscillation_recovery_min_duration: 10.0 # 触发震荡恢复后，恢复动作至少强制持续10秒
      oscillation_filter_duration: 10.0 # 算法会统计过去10秒内的速度指令变化，以此来判定是否发生了震荡
```