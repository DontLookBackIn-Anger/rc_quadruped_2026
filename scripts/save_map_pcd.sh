#!/bin/bash
# ==================================================================
# 快速保存地图和点云脚本
# ==================================================================
# 功能说明：
#   1. 保存pgm栅格地图到指定目录
#   2. 保存pcd点云文件到指定目录
#   3. pgm和pcd使用相同的文件名
# ==================================================================


# 要保存的文件名（不含扩展名）例如：my_map 会生成 my_map.pgm 和 my_map.pcd
FILE_NAME="map_406_1_23"

# pgm地图保存目录（Linux路径格式）

PGM_SAVE_DIR="/home/li-nav/sentry_2026/src/sentry_nav/sentry_nav_bringup/map/reality"

# pcd点云保存目录（Linux路径格式）

PCD_SAVE_DIR="/home/li-nav/sentry_2026/src/sentry_nav/sentry_nav_bringup/pcd"


# 点云话题名称（用于保存pcd）
# point_lio发布的话题：
#   - /Laser_map (全局地图点云，推荐，包含所有累积的点云)
#   - /cloud_registered (注册点云，单帧配准后的点云)
#   - /cloud_registered_body (体坐标系点云)
#   - /cloud_effected (效果点云)
# 注意：point_lio没有实时保存服务，只能通过订阅话题保存
POINT_CLOUD_TOPIC="/Laser_map"

# ==================================================================
# 脚本配置区域（一般不需要修改）
# ==================================================================

# 颜色定义
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
NC='\033[0m'

# 检查ROS2环境
if [ -z "$ROS_DISTRO" ]; then
    echo -e "${RED}错误: ROS2环境未设置！${NC}"
    echo "请先运行: source /opt/ros/humble/setup.bash"
    exit 1
fi

# Source ROS2工作空间
source ~/sentry_2026/install/setup.bash 2>/dev/null || {
    echo -e "${YELLOW}警告: 无法source工作空间，继续执行...${NC}"
}

# 创建保存目录（如果不存在）
mkdir -p "$PGM_SAVE_DIR" 2>/dev/null
mkdir -p "$PCD_SAVE_DIR" 2>/dev/null

# 构建完整文件路径
PGM_FILE_PATH="$PGM_SAVE_DIR/$FILE_NAME"
PCD_FILE_PATH="$PCD_SAVE_DIR/$FILE_NAME.pcd"

echo "=" | tr -d '\n' && printf '%.0s=' {1..70} && echo ""
echo -e "${GREEN}开始保存地图和点云${NC}"
echo "=" | tr -d '\n' && printf '%.0s=' {1..70} && echo ""
echo "文件名: $FILE_NAME"
echo "PGM保存路径: $PGM_FILE_PATH"
echo "PCD保存路径: $PCD_FILE_PATH"
echo "点云话题: $POINT_CLOUD_TOPIC"
echo ""

# ==================================================================
# 保存PGM栅格地图
# ==================================================================
echo -e "${YELLOW}[1/2] 正在保存PGM栅格地图...${NC}"

# 尝试保存地图（不限定命名空间）
ros2 run nav2_map_server map_saver_cli \
    -f "$PGM_FILE_PATH" \
    --ros-args -r map:=/map 2>&1

PGM_EXIT_CODE=$?

if [ $PGM_EXIT_CODE -eq 0 ]; then
    if [ -f "${PGM_FILE_PATH}.pgm" ]; then
        echo -e "${GREEN}✓ PGM地图保存成功: ${PGM_FILE_PATH}.pgm${NC}"
        echo -e "${GREEN}✓ YAML配置文件保存成功: ${PGM_FILE_PATH}.yaml${NC}"
    else
        echo -e "${YELLOW}⚠ 命令执行成功，但未找到保存的文件${NC}"
    fi
else
    echo -e "${RED}✗ PGM地图保存失败 (退出码: $PGM_EXIT_CODE)${NC}"
    echo -e "${YELLOW}提示: 如果失败，可能需要检查：${NC}"
    echo "  1. /map话题是否存在 (运行: ros2 topic list | grep map)"
    echo "  2. map_saver服务是否可用"
    echo "  3. 是否有足够的权限写入目录"
fi

echo ""

# ==================================================================
# 保存PCD点云文件
# ==================================================================
echo -e "${YELLOW}[2/2] 正在保存PCD点云文件...${NC}"

# 检查话题是否存在
if ros2 topic list | grep -q "$POINT_CLOUD_TOPIC"; then
    echo "话题 $POINT_CLOUD_TOPIC 存在，开始保存..."
    
    # 检查话题是否有数据
    echo "检查话题数据..."
    TOPIC_INFO=$(ros2 topic info "$POINT_CLOUD_TOPIC" 2>/dev/null)
    if [ $? -eq 0 ]; then
        echo "$TOPIC_INFO" | head -3
    fi
    
    # 使用Python脚本保存点云
    SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    PYTHON_SCRIPT="$SCRIPT_DIR/save_pcd_helper.py"
    
    if [ -f "$PYTHON_SCRIPT" ]; then
        echo "使用Python脚本保存点云（point_lio通过订阅话题保存）..."
        echo "等待接收点云数据..."
        python3 "$PYTHON_SCRIPT" "$POINT_CLOUD_TOPIC" "$PCD_FILE_PATH" 2>&1
        
        if [ -f "$PCD_FILE_PATH" ]; then
            FILE_SIZE=$(du -h "$PCD_FILE_PATH" 2>/dev/null | cut -f1 || echo "未知")
            echo -e "${GREEN}✓ PCD点云保存成功: $PCD_FILE_PATH${NC}"
            echo -e "  文件大小: $FILE_SIZE"
        else
            echo -e "${RED}✗ PCD点云保存失败${NC}"
            echo -e "${YELLOW}可能的原因：${NC}"
            echo "  1. 话题没有数据发布（检查: ros2 topic echo $POINT_CLOUD_TOPIC --once）"
            echo "  2. Python依赖包未安装（需要: pip3 install open3d sensor-msgs）"
            echo "  3. 文件路径权限问题"
            echo ""
            echo -e "${YELLOW}提示: point_lio没有实时保存服务，只能通过订阅话题保存${NC}"
            echo "  如果/Laser_map话题没有数据，可以尝试使用/cloud_registered话题"
        fi
    else
        echo -e "${RED}错误: 未找到Python辅助脚本: $PYTHON_SCRIPT${NC}"
        echo -e "${YELLOW}提示: 请确保 save_pcd_helper.py 在同一目录下${NC}"
    fi
else
    echo -e "${RED}错误: 话题 $POINT_CLOUD_TOPIC 不存在${NC}"
    echo ""
    echo "point_lio可用的话题列表："
    ros2 topic list | grep -i -E "(cloud|laser|map)" | head -10 || echo "  未找到相关话题"
    echo ""
    echo -e "${YELLOW}point_lio发布的话题：${NC}"
    echo "  - /Laser_map (全局地图点云，推荐)"
    echo "  - /cloud_registered (注册点云)"
    echo "  - /cloud_registered_body (体坐标系点云)"
    echo "  - /cloud_effected (效果点云)"
    echo ""
    echo -e "${YELLOW}请检查：${NC}"
    echo "  1. point_lio建图程序是否正在运行"
    echo "  2. 运行 'ros2 topic list' 查看所有可用话题"
    echo "  3. 如果/Laser_map不存在，尝试修改脚本中的POINT_CLOUD_TOPIC为/cloud_registered"
fi

echo ""
echo "=" | tr -d '\n' && printf '%.0s=' {1..70} && echo ""
echo -e "${GREEN}保存完成！${NC}"
echo ""
echo "保存的文件："
if [ -f "${PGM_FILE_PATH}.pgm" ]; then
    echo -e "  ${GREEN}✓${NC} ${PGM_FILE_PATH}.pgm"
    echo -e "  ${GREEN}✓${NC} ${PGM_FILE_PATH}.yaml"
else
    echo -e "  ${RED}✗${NC} ${PGM_FILE_PATH}.pgm (未找到)"
fi

if [ -f "$PCD_FILE_PATH" ]; then
    echo -e "  ${GREEN}✓${NC} $PCD_FILE_PATH"
    FILE_SIZE=$(du -h "$PCD_FILE_PATH" | cut -f1)
    echo -e "    文件大小: $FILE_SIZE"
else
    echo -e "  ${RED}✗${NC} $PCD_FILE_PATH (未找到)"
fi
echo ""
