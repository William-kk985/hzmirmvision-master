#!/bin/bash
# ============================================================================
# 哨兵导航模拟器启动脚本
# 
# 特性:
#   - 高速移动 (3m/s)
#   - MID360 级别激光 (10Hz)
#   - 动态障碍物 (模拟敌方机器人)
#   - 完整 Nav2 导航栈
# ============================================================================

cd "$(dirname "${BASH_SOURCE[0]}")/.."

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
RED='\033[0;31m'
NC='\033[0m'

# 检查 ROS2
if ! command -v ros2 &> /dev/null; then
    echo -e "${RED}[错误] ROS2 未安装${NC}"
    exit 1
fi

source /opt/ros/humble/setup.bash
source ~/fastlio_ws/install/setup.bash 2>/dev/null

# 检查地图
MAP_FILE=""
if [ -f "maps/rmul2026_inflated.yaml" ]; then
    MAP_FILE="$(pwd)/maps/rmul2026_inflated.yaml"
elif [ -f "maps/rmul2026.yaml" ]; then
    MAP_FILE="$(pwd)/maps/rmul2026.yaml"
else
    echo -e "${RED}[错误] 未找到地图${NC}"
    echo -e "运行: ${YELLOW}python3 scripts/generate_rmul_map.py${NC}"
    exit 1
fi

echo -e "${CYAN}╔══════════════════════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║  哨兵导航模拟器 (高性能版)                                ║${NC}"
echo -e "${CYAN}╠══════════════════════════════════════════════════════════╣${NC}"
echo -e "${CYAN}║  最大速度: 3.0 m/s                                        ║${NC}"
echo -e "${CYAN}║  激光频率: 10 Hz (MID360)                                 ║${NC}"
echo -e "${CYAN}║  动态障碍: 4 个敌方机器人                                 ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════════════════════╝${NC}"
echo ""

# 启动机器人模拟器
echo -e "${GREEN}[1/5] 启动机器人模拟器...${NC}"
python3 simulation/robot_simulator.py &
SIM_PID=$!
sleep 3

# 启动 Nav2
echo -e "${GREEN}[2/5] 启动 Nav2 导航...${NC}"
ros2 launch nav2_bringup bringup_launch.py \
    params_file:="$(pwd)/simulation/nav2_sim_params.yaml" \
    map:="$MAP_FILE" \
    use_sim_time:=false &
NAV_PID=$!
sleep 10

# 触发全局定位
echo -e "${GREEN}[3/5] 触发 AMCL 全局定位...${NC}"
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty "{}" &
sleep 2

# 启动机器人模型
echo -e "${GREEN}[4/5] 启动机器人模型...${NC}"
ros2 run robot_state_publisher robot_state_publisher \
    --ros-args -p robot_description:="$(cat configs/sentry_robot.urdf)" &
RSP_PID=$!
sleep 1

# 启动导航控制
echo -e "${GREEN}[5/5] 启动导航控制...${NC}"
python3 scripts/sentry_nav.py &
NAV_CTRL_PID=$!

# WSL2 图形设置
export XDG_RUNTIME_DIR=/tmp/runtime-$USER
mkdir -p $XDG_RUNTIME_DIR 2>/dev/null
chmod 0700 $XDG_RUNTIME_DIR 2>/dev/null
export LIBGL_ALWAYS_SOFTWARE=1
export MESA_GL_VERSION_OVERRIDE=4.5

# 启动 RViz
echo -e "${GREEN}[*] 启动 RViz2...${NC}"
rviz2 -d configs/sentry_rviz.rviz &
RVIZ_PID=$!

echo ""
echo -e "${GREEN}╔══════════════════════════════════════════════════════════╗${NC}"
echo -e "${GREEN}║  模拟器已启动!                                            ║${NC}"
echo -e "${GREEN}╚══════════════════════════════════════════════════════════╝${NC}"
echo ""
echo -e "模拟器 PID:   $SIM_PID"
echo -e "Nav2 PID:     $NAV_PID"
echo -e "导航控制 PID: $NAV_CTRL_PID"
echo -e "RViz PID:     $RVIZ_PID"
echo ""
echo -e "${YELLOW}红色圆柱体 = 动态障碍物 (敌方机器人)${NC}"
echo -e "${YELLOW}按 Ctrl+C 停止${NC}"

cleanup() {
    echo -e "\n${YELLOW}[*] 停止模拟...${NC}"
    kill $SIM_PID 2>/dev/null
    kill $NAV_CTRL_PID 2>/dev/null
    kill $RSP_PID 2>/dev/null
    kill $RVIZ_PID 2>/dev/null
    pkill -f "nav2" 2>/dev/null
    pkill -f "robot_simulator" 2>/dev/null
}
trap cleanup EXIT

wait $SIM_PID
