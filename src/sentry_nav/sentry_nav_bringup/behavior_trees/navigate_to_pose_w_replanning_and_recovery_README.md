# navigate_to_pose_w_replanning_and_recovery.xml 行为树说明文档

## 文件概述

**文件名**: `navigate_to_pose_w_replanning_and_recovery.xml`  
**格式版本**: BTCPP_format="3"  
**主要功能**: 导航机器人到单个目标位置，支持路径重规划和恢复行为

## 适用场景

- 导航到单个目标点
- 需要动态重规划路径的场景
- 需要自动恢复机制的场景
- 动态环境中的导航任务

## 行为树结构

### 整体架构

```
MainTree (RecoveryNode)
├── NavigateWithReplanning (PipelineSequence)
│   ├── RateController (路径规划频率控制)
│   │   └── ComputePathToPose (RecoveryNode)
│   │       ├── ComputePathToPose (路径计算)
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
- 这是整个行为树的根节点，负责管理整个导航流程
- 如果主导航流程失败，会触发恢复行为
- 最多尝试10次后放弃

**执行逻辑**:
- 首先执行主导航流程（NavigateWithReplanning）
- 如果主流程失败，执行恢复行为（RecoveryFallback）
- 重复此过程最多10次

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
- 路径规划是计算密集型操作
- 过于频繁的规划会导致系统负载过高
- 3Hz的频率在响应性和性能之间取得平衡

---

### 4. 路径计算节点：ComputePathToPose (RecoveryNode)

**类型**: RecoveryNode  
**参数**:
- `number_of_retries="1"`: 失败后重试1次

**功能**: 
- 计算从当前位置到目标点的路径
- 如果路径计算失败，会清除代价地图后重试一次

#### 4.1 ComputePathToPose 动作节点

**类型**: Action Node  
**输入参数**:
- `goal="{goal}"`: 目标位置（从输入获取）
- `path="{path}"`: 输出路径（存储到path变量）
- `planner_id="GridBased"`: 使用的规划器ID

**功能**:
- 调用全局路径规划器计算路径
- 使用 `GridBased` 规划器（需要在nav2_params.yaml中配置）
- 将计算得到的路径存储到 `{path}` 变量中

**重要提示**:
- `planner_id` 必须与 `nav2_params.yaml` 中 `planner_server.planner_plugins` 配置的名称一致
- 如果配置中使用 `AStar`，这里应改为 `planner_id="AStar"`

#### 4.2 ClearEntireCostmap (Context)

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
- 持续执行直到到达目标或失败
- 与路径规划并行执行，支持动态重规划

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

---

### 7. 目标更新检查：GoalUpdated

**类型**: Condition Node  
**功能**:
- 检查导航目标是否已更新
- 如果目标已更新，返回成功，触发重新规划

**使用场景**:
- 用户在导航过程中发送了新的目标
- 需要取消当前导航并开始新的导航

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

---

## 执行流程

### 正常执行流程

1. **路径规划阶段**
   - RateController 以3Hz频率触发路径规划
   - ComputePathToPose 计算路径
   - 路径存储到 `{path}` 变量

2. **路径跟踪阶段**
   - FollowPath 开始跟踪路径
   - 与路径规划并行执行
   - 实时避障和速度调整

3. **到达目标**
   - 成功到达目标位置
   - 行为树返回成功

### 失败恢复流程

1. **路径规划失败**
   - ComputePathToPose 失败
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

### controller_id 参数

**当前值**: `"FollowPath"`  
**说明**: 指定使用的局部路径跟踪控制器

**提示**: 此值必须与 `nav2_params.yaml` 中 `controller_server.controller_plugins` 配置的名称一致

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

---

## 使用建议

### 1. 规划器选择

- **GridBased (Theta*)**: 适合大多数场景，路径质量好
- **AStar (SmacPlanner2D)**: 适合全向移动机器人，计算速度快
- **SmacHybrid**: 适合差速/阿克曼转向机器人

### 2. 频率调整

- **RateController hz**: 
  - 默认3Hz适合大多数场景
  - 动态环境可提高到5Hz
  - 静态环境可降低到1Hz以节省资源

### 3. 重试次数

- **ComputePathToPose retries**: 
  - 默认1次通常足够
  - 复杂环境可增加到2-3次

- **FollowPath retries**: 
  - 默认10次适合大多数场景
  - 简单环境可减少到5次
  - 复杂环境可增加到20次

### 4. 恢复行为

- **BackUp距离**: 
  - 默认1.0米适合大多数机器人
  - 大型机器人可增加到1.5-2.0米
  - 小型机器人可减少到0.5米

---

## 常见问题

### Q1: planner_id 不匹配错误

**错误信息**: `planner GridBased is not a valid planner. Planner names are: AStar`

**原因**: 行为树中的 `planner_id` 与配置文件中的规划器名称不一致

**解决方法**: 
1. 检查 `nav2_params.yaml` 中的 `planner_plugins` 配置
2. 将行为树中的 `planner_id` 改为与配置一致的值

### Q2: 路径规划频繁失败

**可能原因**:
- 目标点不可达（被障碍物包围）
- 代价地图信息错误
- 规划器参数配置不当

**解决方法**:
- 检查目标点是否在可导航区域
- 清除代价地图后重试
- 调整规划器参数（如 `allow_unknown`）

### Q3: 路径跟踪失败

**可能原因**:
- 动态障碍物阻挡
- 控制器参数不当
- 机器人运动学限制

**解决方法**:
- 检查局部代价地图
- 调整控制器参数
- 检查机器人速度限制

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

### 修改重试次数

修改 `RecoveryNode` 的 `number_of_retries` 参数：

```xml
<RecoveryNode name="ComputePathToPose" number_of_retries="3">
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
