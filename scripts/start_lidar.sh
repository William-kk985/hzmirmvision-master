#!/bin/bash
# ============================================================================
# HZMIR - 启动雷达建图
# 用法: ./scripts/start_lidar.sh
# ============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
RED='\033[0;31m'
NC='\033[0m'

echo -e "${CYAN}╔══════════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║  HZMIR 雷达建图系统 (FAST-LIO2 + MID-360)    ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════════╝${NC}"

# 检查 ROS2
if ! command -v ros2 &> /dev/null; then
    echo -e "${RED}[错误] ROS2 未安装${NC}"
    exit 1
fi

# Source ROS2 环境
source /opt/ros/humble/setup.bash
source ~/fastlio_ws/install/setup.bash

# 复制配置文件到 FAST-LIO
echo -e "${GREEN}[*] 配置雷达参数...${NC}"
cp "$PROJECT_DIR/configs/fastlio_mid360.yaml" ~/fastlio_ws/src/FAST_LIO/config/mid360.yaml
cp "$PROJECT_DIR/configs/MID360_config.json" ~/fastlio_ws/src/livox_ros_driver2/config/MID360_config.json

# 检查网络配置
echo -e "${YELLOW}[!] 请确保:${NC}"
echo -e "    1. MID-360 已连接并上电"
echo -e "    2. 电脑IP设置为 192.168.1.50"
echo -e "    3. 雷达IP为 192.168.1.1 (默认)"
echo ""

# 启动 Livox 驱动
echo -e "${GREEN}[*] 启动 Livox MID-360 驱动...${NC}"
ros2 launch livox_ros_driver2 msg_MID360_launch.py &
LIVOX_PID=$!
sleep 3

# 检查话题
echo -e "${GREEN}[*] 检查雷达话题...${NC}"
if ros2 topic list | grep -q "/livox/lidar"; then
    echo -e "${GREEN}  [✓] 雷达话题正常${NC}"
else
    echo -e "${RED}  [✗] 未检测到雷达话题，请检查连接${NC}"
fi

# 启动 FAST-LIO2
echo -e "${GREEN}[*] 启动 FAST-LIO2 建图...${NC}"
ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml &
FASTLIO_PID=$!

echo ""
echo -e "${GREEN}╔══════════════════════════════════════════════╗${NC}"
echo -e "${GREEN}║  雷达建图已启动                              ║${NC}"
echo -e "${GREEN}╚══════════════════════════════════════════════╝${NC}"
echo ""
echo -e "Livox 驱动 PID: ${CYAN}$LIVOX_PID${NC}"
echo -e "FAST-LIO PID:   ${CYAN}$FASTLIO_PID${NC}"
echo ""
echo -e "查看点云: ${YELLOW}rviz2${NC}"
echo -e "查看话题: ${YELLOW}ros2 topic list${NC}"
echo -e "查看位姿: ${YELLOW}ros2 topic echo /Odometry${NC}"
echo ""
echo -e "${YELLOW}按 Ctrl+C 停止${NC}"

# 等待并清理
cleanup() {
    echo -e "\n${YELLOW}[*] 停止雷达进程...${NC}"
    kill $LIVOX_PID 2>/dev/null
    kill $FASTLIO_PID 2>/dev/null
    echo -e "${GREEN}[✓] 已停止${NC}"
}

trap cleanup EXIT
wait
