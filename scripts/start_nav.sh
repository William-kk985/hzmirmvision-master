#!/bin/bash
# ============================================================================
# HZMIR - 启动导航系统 (Nav2 + SLAM)
# 用法: ./scripts/start_nav.sh [slam|nav|full]
#   slam - 仅建图模式
#   nav  - 导航模式 (需要已有地图)
#   full - 完整模式 (建图+导航)
# ============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
RED='\033[0;31m'
NC='\033[0m'

MODE=${1:-full}
MAP_FILE=${2:-"$PROJECT_DIR/maps/rm_map.yaml"}

echo -e "${CYAN}╔══════════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║  HZMIR 导航系统 (Nav2)                       ║${NC}"
echo -e "${CYAN}║  模式: ${GREEN}$MODE${CYAN}                                   ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════════╝${NC}"

# 检查 ROS2
if ! command -v ros2 &> /dev/null; then
    echo -e "${RED}[错误] ROS2 未安装${NC}"
    exit 1
fi

# Source ROS2 环境
source /opt/ros/humble/setup.bash
source ~/fastlio_ws/install/setup.bash 2>/dev/null

# 创建地图目录
mkdir -p "$PROJECT_DIR/maps"

# PID 数组
PIDS=()

cleanup() {
    echo -e "\n${YELLOW}[*] 停止所有进程...${NC}"
    for pid in "${PIDS[@]}"; do
        kill $pid 2>/dev/null
    done
    pkill -f "nav2" 2>/dev/null
    pkill -f "slam_toolbox" 2>/dev/null
    pkill -f "livox_ros_driver2" 2>/dev/null
    pkill -f "fast_lio" 2>/dev/null
    echo -e "${GREEN}[✓] 已停止${NC}"
}
trap cleanup EXIT

# 启动雷达
start_lidar() {
    echo -e "${GREEN}[*] 启动 Livox MID-360...${NC}"
    ros2 launch livox_ros_driver2 msg_MID360_launch.py &
    PIDS+=($!)
    sleep 2
    
    echo -e "${GREEN}[*] 启动 FAST-LIO2...${NC}"
    ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml &
    PIDS+=($!)
    sleep 2
}

# 点云转2D激光
start_pointcloud_to_laserscan() {
    echo -e "${GREEN}[*] 启动点云转2D激光...${NC}"
    ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
        --ros-args \
        -r cloud_in:=/cloud_registered \
        -r scan:=/livox/lidar_2d \
        -p target_frame:=base_link \
        -p min_height:=-0.3 \
        -p max_height:=0.3 \
        -p range_min:=0.3 \
        -p range_max:=20.0 &
    PIDS+=($!)
    sleep 1
}

# 启动 SLAM
start_slam() {
    echo -e "${GREEN}[*] 启动 SLAM Toolbox (建图模式)...${NC}"
    ros2 launch slam_toolbox online_async_launch.py \
        params_file:="$PROJECT_DIR/configs/slam_toolbox_params.yaml" &
    PIDS+=($!)
    sleep 2
}

# 启动 Nav2
start_nav2() {
    local use_slam=$1
    
    echo -e "${GREEN}[*] 启动 Nav2 导航...${NC}"
    
    if [ "$use_slam" = "true" ]; then
        # SLAM 模式 - 不需要地图服务器
        ros2 launch nav2_bringup navigation_launch.py \
            params_file:="$PROJECT_DIR/configs/nav2_params.yaml" \
            use_sim_time:=false &
    else
        # 导航模式 - 需要地图
        if [ ! -f "$MAP_FILE" ]; then
            echo -e "${RED}[错误] 地图文件不存在: $MAP_FILE${NC}"
            echo -e "${YELLOW}请先运行建图模式: ./scripts/start_nav.sh slam${NC}"
            exit 1
        fi
        ros2 launch nav2_bringup bringup_launch.py \
            params_file:="$PROJECT_DIR/configs/nav2_params.yaml" \
            map:="$MAP_FILE" \
            use_sim_time:=false &
    fi
    PIDS+=($!)
}

# 保存地图
save_map() {
    echo -e "${YELLOW}[*] 保存地图到 $PROJECT_DIR/maps/rm_map...${NC}"
    ros2 run nav2_map_server map_saver_cli -f "$PROJECT_DIR/maps/rm_map"
    echo -e "${GREEN}[✓] 地图已保存${NC}"
}

# ============================================================================
# 主逻辑
# ============================================================================

case "$MODE" in
    slam)
        echo -e "${YELLOW}[!] 建图模式 - 移动机器人建立地图${NC}"
        start_lidar
        start_pointcloud_to_laserscan
        start_slam
        
        echo ""
        echo -e "${GREEN}╔══════════════════════════════════════════════╗${NC}"
        echo -e "${GREEN}║  建图已启动                                  ║${NC}"
        echo -e "${GREEN}╚══════════════════════════════════════════════╝${NC}"
        echo ""
        echo -e "查看地图: ${YELLOW}rviz2${NC} (添加 /map 话题)"
        echo -e "保存地图: ${YELLOW}ros2 run nav2_map_server map_saver_cli -f maps/rm_map${NC}"
        echo ""
        echo -e "${YELLOW}按 's' 保存地图, Ctrl+C 退出${NC}"
        
        while true; do
            read -n 1 -s key
            if [ "$key" = "s" ]; then
                save_map
            fi
        done
        ;;
        
    nav)
        echo -e "${YELLOW}[!] 导航模式 - 使用已有地图导航${NC}"
        start_lidar
        start_pointcloud_to_laserscan
        start_nav2 "false"
        
        echo ""
        echo -e "${GREEN}╔══════════════════════════════════════════════╗${NC}"
        echo -e "${GREEN}║  导航已启动                                  ║${NC}"
        echo -e "${GREEN}╚══════════════════════════════════════════════╝${NC}"
        echo ""
        echo -e "使用 RViz2 发送导航目标: ${YELLOW}rviz2${NC}"
        echo -e "或使用命令: ${YELLOW}ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \"{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0}}}}\"${NC}"
        echo ""
        echo -e "${YELLOW}按 Ctrl+C 退出${NC}"
        wait
        ;;
        
    full)
        echo -e "${YELLOW}[!] 完整模式 - 建图 + 导航${NC}"
        start_lidar
        start_pointcloud_to_laserscan
        start_slam
        start_nav2 "true"
        
        echo ""
        echo -e "${GREEN}╔══════════════════════════════════════════════╗${NC}"
        echo -e "${GREEN}║  完整导航系统已启动                          ║${NC}"
        echo -e "${GREEN}╚══════════════════════════════════════════════╝${NC}"
        echo ""
        echo -e "查看: ${YELLOW}rviz2${NC}"
        echo -e "保存地图: 按 ${YELLOW}'s'${NC}"
        echo ""
        echo -e "${YELLOW}按 's' 保存地图, Ctrl+C 退出${NC}"
        
        while true; do
            read -n 1 -s key
            if [ "$key" = "s" ]; then
                save_map
            fi
        done
        ;;
        
    *)
        echo -e "${RED}未知模式: $MODE${NC}"
        echo -e "用法: $0 [slam|nav|full]"
        exit 1
        ;;
esac
