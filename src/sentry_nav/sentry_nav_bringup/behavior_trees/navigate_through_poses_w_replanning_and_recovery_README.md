# navigate_through_poses_w_replanning_and_recovery.xml 行为树说明文档
## 文件概述
**文件名**: `navigate_through_poses_w_replanning_and_recovery.xml`
**格式版本**: BTCPP_format="3"
**主要功能**: 导航机器人依次通过多个目标位置，支持路径重规划和恢复行为

## 适用场景
- 需要依次访问多个目标点的任务
- 巡逻任务
- 多点采集任务
- 需要动态重规划的多点导航
- 需要自动恢复机制的多点导航

## 行为树结构

### 整体架构

```
MainTree (RecoveryNode)
├── NavigateWithReplanning (PipelineSequence)
│   ├── RateController (路径规划频率控制)
│   │   └── ComputePathThroughPoses (RecoveryNode)
│   │       ├── ReactiveSequence (反应式序列)
│   │       │   ├── RemovePassedGoals (移除已通过的目标)
│   │       │   └── ComputePathThroughPoses (路径计算)
│   │       └── ClearEntireCostmap (清除全局代价地图)
│   └── FollowPath (RecoveryNode)
│       ├── FollowPath (路径跟踪)
│       └── ClearEntireCostmap (清除局部代价地图)
└── RecoveryFallback (ReactiveFallback)
    ├── GoalUpdated (目标更新检查)
    └── RecoveryActions (RoundRobin)
        ├── ClearingActions (Sequence)
        │   ├── ClearEntireCostmap (清除局部代价地图)
        │   └── ClearEntireCostmap (清除全局代价地图)
        └── BackUp (后退行为)
```

## 节点详细说明

### 1. 根节点：NavigateRecovery (RecoveryNode)

**类型**: RecoveryNode
**参数**:
- `number_of_retries="10"`: 最多重试10次

**功能**:
- 这是整个行为树的根节点，负责管理整个多点导航流程
- 如果主导航流程失败，会触发恢复行为
- 最多尝试10次后放弃

**执行逻辑**:
- 首先执行主导航流程（NavigateWithReplanning）
- 如果主流程失败，执行恢复行为（RecoveryFallback）
- 重复此过程最多10次

**与单点导航的区别**:
- 需要处理多个目标点
- 需要动态移除已通过的目标点
- 路径规划需要考虑所有剩余目标点

---

### 2. 主导航流程：NavigateWithReplanning (PipelineSequence)

**类型**: PipelineSequence
**功能**:
- PipelineSequence 允许子节点并行执行
- 路径规划和路径跟踪可以同时进行
- 支持实时重规划

**执行特点**:
- 子节点按顺序执行，但允许并行处理
- 如果任何子节点失败，整个序列失败
- 支持在跟踪当前路径时重新规划剩余路径

---

### 3. 路径规划频率控制：RateController

**类型**: RateController
**参数**:
- `hz="3.0"`: 控制执行频率为3Hz（每秒3次）

**功能**:
- 限制路径规划的执行频率
- 避免过于频繁的路径计算，节省计算资源
- 每0.33秒执行一次路径规划

**为什么需要**:
- 多点路径规划比单点规划更复杂
- 需要计算通过所有剩余目标点的最优路径
- 3Hz的频率在响应性和性能之间取得平衡

**多点导航的特殊性**:
- 每次规划都需要考虑所有剩余目标点
- 需要动态更新目标点列表
- 计算复杂度随目标点数量增加

---

### 4. 路径计算节点：ComputePathThroughPoses (RecoveryNode)

**类型**: RecoveryNode  
**参数**:
- `number_of_retries="1"`: 失败后重试1次

**功能**: 
- 计算通过所有剩余目标点的路径
- 如果路径计算失败，会清除代价地图后重试一次

**多点导航的特殊处理**:
- 需要处理目标点列表的动态更新
- 需要移除已通过的目标点
- 需要计算通过所有剩余目标点的路径

#### 4.1 ReactiveSequence (反应式序列)

**类型**: ReactiveSequence  
**功能**:
- 反应式序列会持续检查条件
- 如果条件失败，会重新执行前面的节点
- 适合需要动态更新的场景

**执行逻辑**:
- 每次执行都会重新检查所有子节点
- 如果后续节点失败，会重新执行前面的节点
- 确保目标点列表始终是最新的

**为什么使用ReactiveSequence**:
- 目标点列表需要动态更新
- 需要实时移除已通过的目标点
- 确保路径规划使用最新的目标点列表

#### 4.2 RemovePassedGoals (移除已通过的目标)

**类型**: Action Node  
**输入参数**:
- `input_goals="{goals}"`: 输入的目标点列表
- `output_goals="{goals}"`: 输出的目标点列表（更新后的）
- `radius="0.7"`: 判断目标点已通过的半径（米）

**功能**:
- 检查机器人是否已经通过某个目标点
- 如果机器人距离目标点小于0.7米，认为已通过
- 从目标点列表中移除已通过的目标点
- 更新目标点列表

**执行时机**:
- 每次路径规划前都会执行
- 确保路径规划只考虑剩余的目标点

**参数说明**:
- `radius="0.7"`: 
  - 默认0.7米适合大多数场景
  - 大型机器人可增加到1.0-1.5米
  - 小型机器人可减少到0.3-0.5米
  - 值太小可能导致目标点无法被移除
  - 值太大可能导致跳过某些目标点

**工作流程**:
1. 获取当前机器人位置
2. 遍历所有目标点
3. 计算机器人到每个目标点的距离
4. 如果距离小于radius，标记为已通过
5. 从列表中移除已通过的目标点
6. 输出更新后的目标点列表

#### 4.3 ComputePathThroughPoses (路径计算)

**类型**: Action Node  
**输入参数**:
- `goals="{goals}"`: 目标点列表（已移除已通过的目标点）
- `path="{path}"`: 输出路径（存储到path变量）
- `planner_id="GridBased"`: 使用的规划器ID

**功能**:
- 调用全局路径规划器计算通过所有剩余目标点的路径
- 使用 `GridBased` 规划器（需要在nav2_params.yaml中配置）
- 将计算得到的路径存储到 `{path}` 变量中

**多点路径规划特点**:
- 需要计算通过所有目标点的最优路径
- 规划器会考虑目标点的顺序
- 路径会依次经过所有剩余目标点

**重要提示**:
- `planner_id` 必须与 `nav2_params.yaml` 中 `planner_server.planner_plugins` 配置的名称一致
- 如果配置中使用 `AStar`，这里应改为 `planner_id="AStar"`
- 如果配置中使用 `GridBased`，这里保持 `planner_id="GridBased"`

**规划器要求**:
- 规划器必须支持多点路径规划
- 大多数Nav2规划器都支持此功能
- 如果规划器不支持，会返回失败

#### 4.4 ClearEntireCostmap (Context)

**类型**: Action Node  
**参数**:
- `service_name="global_costmap/clear_entirely_global_costmap"`: 清除全局代价地图的服务名称

**功能**:
- 当路径计算失败时，清除全局代价地图
- 清除可能存在的错误障碍物信息
- 为重新规划路径做准备

**执行时机**: 仅在路径计算失败时执行

---

### 5. 路径跟踪节点：FollowPath (RecoveryNode)

**类型**: RecoveryNode  
**参数**:
- `number_of_retries="10"`: 失败后最多重试10次

**功能**:
- 控制机器人沿着计算得到的路径移动
- 如果跟踪失败，会清除局部代价地图后重试

**多点导航的特殊性**:
- 路径会依次经过多个目标点
- 当到达一个目标点时，路径规划会重新计算剩余路径
- 支持动态重规划

#### 5.1 FollowPath 动作节点

**类型**: Action Node  
**输入参数**:
- `path="{path}"`: 要跟踪的路径（从路径规划节点获取）
- `controller_id="FollowPath"`: 使用的控制器ID

**功能**:
- 调用局部路径跟踪控制器
- 实时调整机器人速度、角速度以跟踪路径
- 处理动态障碍物避障

**执行特点**:
- 持续执行直到到达所有目标点或失败
- 与路径规划并行执行，支持动态重规划
- 当接近目标点时，路径规划会重新计算剩余路径

**多点路径跟踪**:
- 路径包含多个目标点
- 控制器会依次跟踪路径上的所有点
- 当接近某个目标点时，会触发重新规划

#### 5.2 ClearEntireCostmap (Context)

**类型**: Action Node  
**参数**:
- `service_name="local_costmap/clear_entirely_local_costmap"`: 清除局部代价地图的服务名称

**功能**:
- 当路径跟踪失败时，清除局部代价地图
- 清除可能存在的临时障碍物信息
- 为重新跟踪路径做准备

**执行时机**: 仅在路径跟踪失败时执行

---

### 6. 恢复行为：RecoveryFallback (ReactiveFallback)

**类型**: ReactiveFallback  
**功能**:
- 当主导航流程失败时执行恢复行为
- ReactiveFallback 会持续检查条件，直到某个子节点成功

**执行逻辑**:
- 按顺序检查每个子节点
- 如果某个子节点返回成功，整个节点成功
- 如果所有子节点都失败，整个节点失败

**多点导航的恢复**:
- 恢复后继续执行剩余目标点
- 不会丢失已通过的目标点信息
- 会从当前位置重新规划到剩余目标点的路径

---

### 7. 目标更新检查：GoalUpdated

**类型**: Condition Node  
**功能**:
- 检查导航目标是否已更新
- 如果目标已更新，返回成功，触发重新规划

**使用场景**:
- 用户在导航过程中发送了新的目标点列表
- 需要取消当前导航并开始新的导航
- 动态添加或删除目标点

**多点导航的特殊性**:
- 检查的是整个目标点列表是否更新
- 如果列表更新，会重新规划所有目标点的路径

---

### 8. 恢复动作：RecoveryActions (RoundRobin)

**类型**: RoundRobin  
**功能**:
- 循环尝试不同的恢复动作
- 每次失败后尝试下一个恢复动作
- 如果所有恢复动作都失败，返回失败

**恢复动作列表**:
1. ClearingActions（清除代价地图）
2. BackUp（后退）

**执行顺序**:
- 第一次失败：尝试清除代价地图
- 第二次失败：尝试后退
- 第三次失败：再次尝试清除代价地图
- 以此类推，循环执行

---

### 9. 清除动作：ClearingActions (Sequence)

**类型**: Sequence  
**功能**:
- 按顺序清除局部和全局代价地图
- 清除可能存在的错误障碍物信息

#### 9.1 ClearEntireCostmap (Local)

**类型**: Action Node  
**参数**:
- `service_name="local_costmap/clear_entirely_local_costmap"`: 清除局部代价地图

**功能**: 清除局部代价地图中的所有障碍物信息

#### 9.2 ClearEntireCostmap (Global)

**类型**: Action Node  
**参数**:
- `service_name="global_costmap/clear_entirely_global_costmap"`: 清除全局代价地图

**功能**: 清除全局代价地图中的所有障碍物信息

**执行顺序**: 先清除局部，再清除全局

**多点导航的特殊性**:
- 清除后从当前位置重新规划
- 不会丢失已通过的目标点信息
- 会重新计算到剩余目标点的路径

---

### 10. 后退行为：BackUp

**类型**: Action Node  
**参数**:
- `backup_dist="1.0"`: 后退距离1.0米
- `backup_speed="1.0"`: 后退速度1.0 m/s

**功能**:
- 控制机器人向后移动指定距离
- 用于摆脱卡住的情况
- 后退后重新尝试导航

**使用场景**:
- 机器人被卡在狭窄空间
- 局部最小值问题
- 需要重新定位

**多点导航的特殊性**:
- 后退后从新位置重新规划
- 继续执行剩余目标点
- 不会丢失已通过的目标点信息

---

## 执行流程

### 正常执行流程

1. **初始化阶段**
   - 接收目标点列表 `{goals}`
   - 初始化路径变量 `{path}`

2. **路径规划阶段**
   - RateController 以3Hz频率触发路径规划
   - RemovePassedGoals 移除已通过的目标点
   - ComputePathThroughPoses 计算通过所有剩余目标点的路径
   - 路径存储到 `{path}` 变量

3. **路径跟踪阶段**
   - FollowPath 开始跟踪路径
   - 与路径规划并行执行
   - 实时避障和速度调整

4. **动态重规划**
   - 当接近某个目标点时（距离 < 0.7米）
   - RemovePassedGoals 移除该目标点
   - 重新计算到剩余目标点的路径
   - 更新路径继续跟踪

5. **完成所有目标点**
   - 成功访问所有目标点
   - 行为树返回成功

### 失败恢复流程

1. **路径规划失败**
   - ComputePathThroughPoses 失败
   - 清除全局代价地图
   - 重试路径规划（最多1次）
   - 如果仍然失败，触发恢复行为

2. **路径跟踪失败**
   - FollowPath 失败
   - 清除局部代价地图
   - 重试路径跟踪（最多10次）
   - 如果仍然失败，触发恢复行为

3. **恢复行为执行**
   - 检查目标是否更新
   - 如果未更新，执行恢复动作：
     - 清除代价地图
     - 或执行后退
   - 重新开始导航流程

4. **最终失败**
   - 所有重试和恢复行为都失败
   - 行为树返回失败
   - 导航任务终止

### 目标点更新流程

1. **接收新目标点列表**
   - GoalUpdated 检测到目标更新
   - 返回成功，触发重新规划

2. **重新规划路径**
   - 使用新的目标点列表
   - 重新计算通过所有新目标点的路径
   - 开始跟踪新路径

---

## 关键参数说明

### planner_id 参数

**当前值**: `"GridBased"`  
**说明**: 指定使用的全局路径规划器

**重要提示**:
- 此值必须与 `nav2_params.yaml` 中 `planner_server.planner_plugins` 配置的名称完全一致
- 如果配置文件中使用 `["AStar"]`，这里应改为 `planner_id="AStar"`
- 如果配置文件中使用 `["GridBased"]`，这里保持 `planner_id="GridBased"`

**常见规划器名称**:
- `GridBased` - Theta* 规划器
- `AStar` - A* 规划器（SmacPlanner2D）
- `Smac2D` - Smac Planner 2D
- `NavFn` - NavFn 规划器

**规划器要求**:
- 必须支持多点路径规划
- 大多数Nav2规划器都支持此功能

### controller_id 参数

**当前值**: `"FollowPath"`  
**说明**: 指定使用的局部路径跟踪控制器

**提示**: 此值必须与 `nav2_params.yaml` 中 `controller_server.controller_plugins` 配置的名称一致

### radius 参数

**当前值**: `"0.7"`  
**单位**: 米  
**说明**: 判断目标点已通过的半径阈值

**调整建议**:
- **大型机器人**（宽度 > 0.5米）: 1.0 - 1.5米
- **中型机器人**（宽度 0.3-0.5米）: 0.7 - 1.0米
- **小型机器人**（宽度 < 0.3米）: 0.3 - 0.5米

**注意事项**:
- 值太小：目标点可能无法被正确移除，导致重复访问
- 值太大：可能跳过某些目标点，导致路径不完整

---

## 配置要求

### 1. planner_server 配置

在 `nav2_params.yaml` 中必须配置对应的规划器：

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]  # 或 ["AStar"] 等
    GridBased:  # 或 AStar
      plugin: "nav2_theta_star_planner/ThetaStarPlanner"
      # ... 其他参数
```

**要求**: 规划器必须支持多点路径规划

### 2. controller_server 配置

在 `nav2_params.yaml` 中必须配置对应的控制器：

```yaml
controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "nav2_regulated_pure_pursuit_controller/RegulatedPurePursuitController"
      # ... 其他参数
```

### 3. costmap 配置

需要配置全局和局部代价地图：

```yaml
global_costmap:
  ros__parameters:
    # ... 配置

local_costmap:
  ros__parameters:
    # ... 配置
```

### 4. bt_navigator 配置

在 `nav2_params.yaml` 中需要配置行为树文件路径：

```yaml
bt_navigator:
  ros__parameters:
    default_nav_through_poses_bt_xml: $(find-pkg-share sentry_nav_bringup)/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml
```

---

## 使用建议

### 1. 规划器选择

- **GridBased (Theta*)**: 适合大多数场景，路径质量好，支持多点规划
- **AStar (SmacPlanner2D)**: 适合全向移动机器人，计算速度快
- **SmacHybrid**: 适合差速/阿克曼转向机器人

**注意**: 确保选择的规划器支持多点路径规划

### 2. 频率调整

- **RateController hz**: 
  - 默认3Hz适合大多数场景
  - 目标点较多时可降低到2Hz以节省资源
  - 动态环境可提高到5Hz

### 3. 目标点半径调整

- **RemovePassedGoals radius**: 
  - 根据机器人尺寸调整
  - 大型机器人：1.0-1.5米
  - 中型机器人：0.7-1.0米
  - 小型机器人：0.3-0.5米

### 4. 重试次数

- **ComputePathThroughPoses retries**: 
  - 默认1次通常足够
  - 复杂环境可增加到2-3次

- **FollowPath retries**: 
  - 默认10次适合大多数场景
  - 简单环境可减少到5次
  - 复杂环境可增加到20次

### 5. 目标点数量

- **建议数量**: 3-10个目标点
- **过多目标点**: 
  - 路径规划时间增加
  - 可能影响实时性
  - 建议分批执行

- **目标点顺序**:
  - 规划器会自动优化顺序
  - 也可以手动指定顺序
  - 考虑机器人运动学约束

---

## 常见问题

### Q1: planner_id 不匹配错误

**错误信息**: `planner GridBased is not a valid planner. Planner names are: AStar`

**原因**: 行为树中的 `planner_id` 与配置文件中的规划器名称不一致

**解决方法**: 
1. 检查 `nav2_params.yaml` 中的 `planner_plugins` 配置
2. 将行为树中的 `planner_id` 改为与配置一致的值

### Q2: 目标点无法被移除

**现象**: 机器人到达目标点附近，但目标点没有被移除

**可能原因**:
- `radius` 参数设置太小
- 机器人位置估计不准确
- 目标点坐标精度问题

**解决方法**:
- 增加 `radius` 参数值
- 检查机器人定位精度
- 检查目标点坐标

### Q3: 跳过某些目标点

**现象**: 机器人没有访问某些目标点

**可能原因**:
- `radius` 参数设置太大
- 路径规划器优化了路径顺序
- 目标点不可达

**解决方法**:
- 减小 `radius` 参数值
- 检查目标点是否可达
- 检查路径规划器配置

### Q4: 路径规划频繁失败

**可能原因**:
- 某些目标点不可达（被障碍物包围）
- 代价地图信息错误
- 规划器参数配置不当
- 目标点数量过多

**解决方法**:
- 检查所有目标点是否在可导航区域
- 清除代价地图后重试
- 调整规划器参数
- 减少目标点数量或分批执行

### Q5: 路径跟踪失败

**可能原因**:
- 动态障碍物阻挡
- 控制器参数不当
- 机器人运动学限制
- 路径规划质量差

**解决方法**:
- 检查局部代价地图
- 调整控制器参数
- 检查机器人速度限制
- 检查路径规划质量

---

## 与单点导航的区别

### 主要区别

1. **目标点处理**
   - 单点导航：只有一个目标点
   - 多点导航：有多个目标点，需要动态管理

2. **路径规划**
   - 单点导航：计算到单个目标点的路径
   - 多点导航：计算通过所有目标点的路径

3. **动态更新**
   - 单点导航：目标点固定
   - 多点导航：需要移除已通过的目标点

4. **完成条件**
   - 单点导航：到达目标点即完成
   - 多点导航：访问所有目标点才完成

### 使用场景选择

**使用单点导航** (`navigate_to_pose_w_replanning_and_recovery.xml`):
- 只需要到达一个目标点
- 任务简单直接
- 不需要访问多个位置

**使用多点导航** (`navigate_through_poses_w_replanning_and_recovery.xml`):
- 需要依次访问多个目标点
- 巡逻任务
- 多点采集任务
- 需要按顺序执行的任务

---

## 扩展和定制

### 添加新的恢复行为

可以在 `RecoveryActions` 的 `RoundRobin` 中添加新的恢复行为：

```xml
<RoundRobin name="RecoveryActions">
  <Sequence name="ClearingActions">
    <!-- 现有清除动作 -->
  </Sequence>
  <BackUp backup_dist="1.0" backup_speed="1.0"/>
  <!-- 添加新的恢复行为 -->
  <Spin spin_dist="3.14"/>  <!-- 旋转180度 -->
  <Wait wait_duration="2.0"/>  <!-- 等待2秒 -->
</RoundRobin>
```

### 调整重规划频率

修改 `RateController` 的 `hz` 参数：

```xml
<RateController hz="5.0">  <!-- 提高到5Hz -->
```

### 修改目标点半径

修改 `RemovePassedGoals` 的 `radius` 参数：

```xml
<RemovePassedGoals input_goals="{goals}"
                   output_goals="{goals}"
                   radius="1.0"/>  <!-- 增加到1.0米 -->
```

### 修改重试次数

修改 `RecoveryNode` 的 `number_of_retries` 参数：

```xml
<RecoveryNode name="ComputePathThroughPoses" number_of_retries="3">
```

---

## 版本信息

- **创建日期**: 2026-01-15
- **格式版本**: BTCPP_format="3"
- **适用Nav2版本**: Iron 及更新版本

---

## 参考资源

- [Nav2 Behavior Trees 官方文档](https://navigation.ros.org/behavior_trees/index.html)
- [BT.CPP 文档](https://www.behaviortree.dev/)
- [Nav2 规划器配置指南](https://navigation.ros.org/configuration/packages/planner/plugin-based-planners.html)
- [Nav2 多点导航文档](https://navigation.ros.org/behavior_trees/plugins/actions/ComputePathThroughPoses.html)
