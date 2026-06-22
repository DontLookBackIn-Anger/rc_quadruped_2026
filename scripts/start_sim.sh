#!/bin/bash
# 仿真世界名称（world参数）
# 导航模式：需要指定world参数，例如 "rmuc_2025"
# 建图模式：可以留空或指定world参数
WORLD_CONFIG="rmuc_2025"

# SLAM模式开关
# True  : 建图模式（SLAM开启）
# False : 导航模式（SLAM关闭，使用已有地图）
SLAM_CONFIG="False"

# ==================================================================
# 脚本配置区域（一般不需要修改）
# ==================================================================

# 设置错误处理：任何命令失败时退出
set -e

# 颜色定义（用于终端输出美化）
RED='\033[0;31m'      # 红色：错误信息
GREEN='\033[0;32m'    # 绿色：成功信息
YELLOW='\033[1;33m'   # 黄色：警告信息
NC='\033[0m'          # 无颜色：重置颜色

# 存储所有启动的进程PID（用于优雅关闭）
PIDS=()

# ==================================================================
# 清理函数：关闭所有相关进程
# ==================================================================
# 功能：当收到Ctrl+C信号时，优雅关闭所有ROS2和仿真相关进程
# 流程：1. 先发送SIGTERM信号（优雅关闭）
#       2. 等待1秒让进程自行关闭
#       3. 强制关闭剩余进程（SIGKILL）
#       4. 停止ROS2守护进程
#       5. 清理临时文件
cleanup() {
    echo -e "\n${YELLOW}正在关闭所有进程...${NC}"
    
    # 第一步：发送SIGTERM信号（优雅关闭）
    # 遍历所有记录的PID，尝试优雅关闭
    for pid in "${PIDS[@]}"; do
        # 检查进程是否仍在运行
        if kill -0 "$pid" 2>/dev/null; then
            # 发送SIGTERM信号，允许进程自行清理资源
            kill -TERM "$pid" 2>/dev/null || true
        fi
    done
    
    # 等待一下让进程优雅关闭（给进程时间保存数据、关闭连接等）
    sleep 1
    
    # 第二步：强制关闭所有ROS2相关进程（如果优雅关闭失败）
    echo -e "${YELLOW}强制关闭剩余进程...${NC}"
    
    # 关闭launch文件相关进程
    pkill -9 -f "ares_sentry_start_sim_launch" 2>/dev/null || true
    pkill -9 -f "bringup_sim" 2>/dev/null || true
    pkill -9 -f "ros2 launch" 2>/dev/null || true
    
    # 关闭Nav2相关容器和组件
    pkill -9 -f "component_container" 2>/dev/null || true
    pkill -9 -f "nav2_container" 2>/dev/null || true
    
    # 关闭定位和建图相关进程
    pkill -9 -f "terrainAnalysis" 2>/dev/null || true
    pkill -9 -f "terrain_analysis" 2>/dev/null || true
    pkill -9 -f "point_lio" 2>/dev/null || true
    pkill -9 -f "loam_interface" 2>/dev/null || true
    pkill -9 -f "sensor_scan_generation" 2>/dev/null || true
    pkill -9 -f "fake_vel_transform" 2>/dev/null || true
    pkill -9 -f "small_gicp_relocalization" 2>/dev/null || true
    
    # 关闭Nav2导航相关组件
    pkill -9 -f "controller_server" 2>/dev/null || true
    pkill -9 -f "planner_server" 2>/dev/null || true
    pkill -9 -f "smoother_server" 2>/dev/null || true
    pkill -9 -f "behavior_server" 2>/dev/null || true
    pkill -9 -f "bt_navigator" 2>/dev/null || true
    pkill -9 -f "waypoint_follower" 2>/dev/null || true
    pkill -9 -f "velocity_smoother" 2>/dev/null || true
    pkill -9 -f "lifecycle_manager" 2>/dev/null || true
    
    # 关闭可视化工具
    pkill -9 -f "rviz2" 2>/dev/null || true
    pkill -9 -f "rviz" 2>/dev/null || true
    
    # 关闭仿真器（Gazebo/Ignition）
    pkill -9 -f "gz" 2>/dev/null || true
    pkill -9 -f "gazebo" 2>/dev/null || true
    pkill -9 -f "ign" 2>/dev/null || true
    pkill -9 -f "ign_sim_pointcloud_tool" 2>/dev/null || true
    
    # 停止ROS2守护进程（ros2 daemon）
    ros2 daemon stop 2>/dev/null || true
    
    # 清理临时文件（launch参数缓存等）
    rm -rf /tmp/launch_params_* 2>/dev/null || true
    
    echo -e "${GREEN}所有进程已关闭！${NC}"
    exit 0
}

# ==================================================================
# 信号捕获：注册清理函数
# ==================================================================
# 当收到以下信号时，自动调用cleanup函数：
# - SIGINT  : Ctrl+C 中断信号
# - SIGTERM : 终止信号
# - EXIT    : 脚本退出时
trap cleanup SIGINT SIGTERM EXIT

# ==================================================================
# 环境检查
# ==================================================================

# 检查ROS2环境是否已设置
# ROS_DISTRO 是ROS2环境变量，如果未设置说明ROS2环境未source
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${RED}错误: ROS2环境未设置！${NC}"
    echo "请先运行: source /opt/ros/humble/setup.bash"
    exit 1
fi

# ==================================================================
# 工作目录设置
# ==================================================================

# 获取脚本所在目录的绝对路径
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# 获取项目根目录（scripts的父目录）
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
# 切换到项目根目录
cd "$PROJECT_DIR" || exit 1

# ==================================================================
# ROS2工作空间设置
# ==================================================================

# Source ROS2工作空间，使所有ROS2包可用
echo -e "${GREEN}正在设置ROS2环境...${NC}"
source ~/rc_quadruped_2026/install/setup.bash

# ==================================================================
# 参数处理
# ==================================================================
# 说明：支持两种方式设置参数
#   1. 命令行参数（优先级高）：bash start_sim.sh <world> <slam>
#   2. 脚本内配置（优先级低）：使用上方 WORLD_CONFIG 和 SLAM_CONFIG
# 
# 如果命令行提供了参数，使用命令行参数；否则使用脚本内配置的参数

# 参数1: world (仿真世界名称)
# ${1:-$WORLD_CONFIG} 表示如果第一个命令行参数存在则使用它，否则使用WORLD_CONFIG
WORLD=${1:-$WORLD_CONFIG}

# 参数2: slam (True/False，默认False为导航模式)
# ${2:-$SLAM_CONFIG} 表示如果第二个命令行参数存在则使用它，否则使用SLAM_CONFIG
SLAM=${2:-$SLAM_CONFIG}

# ==================================================================
# 显示启动信息
# ==================================================================

echo -e "${GREEN}启动ROS2仿真...${NC}"
echo -e "参数: world=${WORLD}, slam=${SLAM}"
echo -e "${YELLOW}按 Ctrl+C 可以关闭所有进程${NC}"
echo ""

# ==================================================================
# 启动ROS2 Launch进程
# ==================================================================

# 启动ROS2仿真launch文件
# ares_sentry_start_sim_launch.py 是仿真启动的launch文件
# world:=${WORLD} 指定仿真世界
# slam:=${SLAM}   指定是否开启SLAM建图

# 启动 RMU Gazebo 仿真器（需要先启动仿真环境）
echo -e "${GREEN}启动RMU Gazebo仿真器...${NC}"
ros2 launch rmu_gazebo_simulator bringup_sim.launch.py &
GAZEB0_PID=$!
PIDS+=($GAZEB0_PID)
echo "Gazebo 仿真器 PID: $GAZEB0_PID"

# 等待 Gazebo 仿真器启动完成
echo -e "${YELLOW}等待 Gazebo 仿真器启动...${NC}"
sleep 5

# 启动 Sentry 导航系统
echo -e "${GREEN}启动Sentry导航系统...${NC}"
ros2 launch sentry_nav_bringup rc26_sim_launch.py \
    world:=${WORLD} \
    slam:=${SLAM} &
# 获取后台进程的PID（进程ID）
LAUNCH_PID=$!
# 将PID添加到PIDS数组中，以便后续可以追踪和关闭
PIDS+=($LAUNCH_PID)

# 等待launch进程结束
# wait 命令会阻塞脚本，直到指定的进程结束
# 这样可以保持脚本运行，直到用户按Ctrl+C或进程异常退出
wait $LAUNCH_PID
