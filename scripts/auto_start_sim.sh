#!/bin/bash

# 开机自启动程序-仿真

# ==================================================================
# 清理函数：捕获退出信号，清理后台残留进程
# ==================================================================
cleanup() {
    echo -e "\n[总控脚本] 收到关闭信号，正在清理所有进程..."
    
    # 1. 如果后台的仿真脚本还在运行，向它发送 SIGTERM，触发它内部的 cleanup 函数
    if [ -n "$SIM_PID" ] && kill -0 $SIM_PID 2>/dev/null; then
        echo "[总控脚本] 通知 start_sim.sh 优雅关闭 (PID: $SIM_PID)..."
        kill -TERM $SIM_PID 2>/dev/null || true
    fi

    # 2. 清理当前脚本启动的行为树节点
    echo "[总控脚本] 关闭行为树节点..."
    pkill -INT -f "sentry_behavior_launch.py" 2>/dev/null || true

    # 给子脚本和节点留一点时间保存数据和清理端口
    sleep 2
    echo "[总控脚本] 所有程序已退出干净！"
    exit 0
}

# 注册信号捕获：当收到 Ctrl+C (SIGINT) 或 systemd 停止命令 (SIGTERM) 时，执行 cleanup 函数
trap cleanup SIGINT SIGTERM EXIT

# ==================================================================
# 启动流程
# ==================================================================

# 1. 加载 ROS 2 和工作空间环境 (使用绝对路径，防止 systemd 找不到当前用户目录)
source /opt/ros/humble/setup.bash
source /home/atlsa/sentry_2026/install/setup.bash

echo "[总控脚本] 正在启动底盘/仿真环境..."
# 2. 后台启动 start_sim.sh，并用 $! 记录下它在后台运行的进程 ID (PID)
bash /home/atlsa/sentry_2026/scripts/start_sim.sh rmuc_2026_1 False &
SIM_PID=$!

# 3. 等待底层节点就绪（时间可以根据实际情况调整）
echo "[总控脚本] 等待 10 秒以确保基础节点完全启动..."
sleep 10

echo "[总控脚本] 正在启动行为树..."
# 4. 启动行为树节点（它将占据前台持续运行）
ros2 launch sentry_behavior sentry_behavior_launch.py