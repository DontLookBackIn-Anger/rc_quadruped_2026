#!/bin/bash

# 开机自启动程序-仿真

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

# 日志函数
log() {
    echo -e "[$(date '+%Y-%m-%d %H:%M:%S')] $1"
}

log_error() {
    echo -e "${RED}[$(date '+%Y-%m-%d %H:%M:%S')] ERROR: $1${NC}"
}

log_success() {
    echo -e "${GREEN}[$(date '+%Y-%m-%d %H:%M:%S')] SUCCESS: $1${NC}"
}

log_warn() {
    echo -e "${YELLOW}[$(date '+%Y-%m-%d %H:%M:%S')] WARN: $1${NC}"
}

# 1. 加载 ROS 2 和工作空间环境
log "正在加载 ROS 2 环境..."
source /opt/ros/humble/setup.bash
source ~/sentry_2026/install/setup.bash

# 验证 ROS 环境
if [ -z "$ROS_DISTRO" ]; then
    log_error "ROS2 环境未正确加载！"
    exit 1
fi
log_success "ROS2 环境加载完成 (distro: $ROS_DISTRO)"

# 检查 sentry_behavior 包是否可用
if ! ros2 pkg list | grep -q sentry_behavior; then
    log_error "sentry_behavior 包未找到！请确认工作空间已正确构建。"
    exit 1
fi

# 2. 后台启动 start_real.sh (传入参数：1、地图文件 2、True / False : 建图 / 导航)
log "正在启动底盘/仿真环境 (后台)..."
bash ~/sentry_2026/scripts/start_real.sh map_406_1_23 False &
START_REAL_PID=$!
log "start_real.sh 已启动 (PID: $START_REAL_PID)"

# 3. 等待底层节点就绪（时间可以根据实际情况调整）
log "等待 15 秒以确保基础节点完全启动..."
sleep 15

# 检查 start_real.sh 是否还在运行
if ! kill -0 $START_REAL_PID 2>/dev/null; then
    log_error "start_real.sh 进程已退出，可能启动失败！"
    log "尝试手动查看日志定位问题..."
else
    log_success "底盘/仿真环境启动正常"
fi

# 4. 启动行为树节点
log "正在启动行为树..."
log_warn "行为树将占据前台运行，按 Ctrl+C 可停止所有进程"

# 执行行为树启动，带错误处理
if ros2 launch sentry_behavior sentry_behavior_launch.py; then
    log_success "行为树已退出"
else
    log_error "行为树启动失败，退出码: $?"
fi

# 当行为树退出时，也关闭 start_real.sh
log "正在关闭底盘进程..."
kill $START_REAL_PID 2>/dev/null || true
log_success "所有进程已关闭"