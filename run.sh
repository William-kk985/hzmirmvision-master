#!/bin/bash
# HZMIR Vision System - Run Script

cd "$(dirname "${BASH_SOURCE[0]}")"
PROJECT_DIR="$(pwd)"

# 核心修改：添加新版libusb优先级配置（不影响MVS）
# 让系统优先加载/usr/local/lib的新版libusb，解决libusb_set_option缺失问题
export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH

# 注意: MVS 环境变量只在启动 infantry 时设置，避免影响 ROS2

# 检查路径是否包含中文
if echo "$PROJECT_DIR" | grep -qP '[^\x00-\x7F]'; then
    ROS2_WS=~/hzmir_ros2_ws
else
    ROS2_WS="$PROJECT_DIR/ros2_ws"
fi

GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
RED='\033[0;31m'
NC='\033[0m'

get_config() { 
    grep "^$1:" config.yaml 2>/dev/null | sed "s/$1: *//" | tr -d '\r' | sed 's/ *$//' | sed 's/"//g'
}

RUN_MODE=$(get_config "run_mode")

check_vision() {
    if [ ! -f "./infantry" ] || [ ! -f "runtime_config.yaml" ]; then
        echo -e "${RED}[Error] Run ./build.sh first${NC}"
        return 1
    fi
    return 0
}

check_ros2() {
    if ! command -v ros2 &> /dev/null; then
        echo -e "${RED}[Error] ROS2 not installed${NC}"
        return 1
    fi
    return 0
}

cleanup() {
    echo -e "\n${YELLOW}[*] Stopping all processes...${NC}"
    pkill -f "infantry" 2>/dev/null
    pkill -f "livox_ros_driver2" 2>/dev/null
    pkill -f "fast_lio" 2>/dev/null
    pkill -f "nav2" 2>/dev/null
    pkill -f "slam_toolbox" 2>/dev/null
    pkill -f "sentry_nav.py" 2>/dev/null
    pkill -f "robot_simulator.py" 2>/dev/null
    pkill -f "tf_bridge.py" 2>/dev/null
    pkill -f "save_2d_map.py" 2>/dev/null
    pkill -f "pointcloud_to_laserscan" 2>/dev/null
    pkill -f "rviz2" 2>/dev/null
    echo -e "${GREEN}[OK] All stopped${NC}"
}

start_lidar() {
    echo -e "${CYAN}[*] Starting Livox driver...${NC}"
    source /opt/ros/humble/setup.bash
    source "$ROS2_WS/install/setup.bash" 2>/dev/null
    
    # 复制配置文件
    cp configs/MID360_config.json "$ROS2_WS/src/livox_ros_driver2/config/" 2>/dev/null
    
    # 启动 Livox 驱动（继承LD_LIBRARY_PATH，使用新版libusb）
    ros2 launch livox_ros_driver2 msg_MID360_launch.py &
    sleep 3
    
    echo -e "${CYAN}[*] Starting FAST-LIO...${NC}"
    # 启动 FAST-LIO（关键：确保加载新版libusb）
    ros2 launch fast_lio mapping.launch.py config_file:=mid360.yaml rviz:=true &
    sleep 3
}

start_tf_bridge() {
    echo -e "${CYAN}[*] Starting TF bridge...${NC}"
    python3 "$PROJECT_DIR/scripts/tf_bridge.py" &
    sleep 1
}

start_pointcloud_to_laserscan() {
    echo -e "${CYAN}[*] Starting pointcloud to laserscan...${NC}"
    # 使用 body frame 点云，输出到 body frame
    ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
        --ros-args -r cloud_in:=/cloud_registered_body -r scan:=/livox/lidar_2d \
        -p target_frame:=body \
        -p transform_tolerance:=1.0 \
        -p min_height:=-0.3 \
        -p max_height:=0.5 \
        -p angle_min:=-3.14159 \
        -p angle_max:=3.14159 \
        -p range_min:=0.3 \
        -p range_max:=20.0 &
    sleep 2
}

MODE_NAMES=("" "Demo" "Sentry Sim" "Infantry" "Hero" "Sentry" "Mapping")

echo -e "${CYAN}======================================${NC}"
echo -e "${CYAN}  HZMIR Vision System${NC}"
echo -e "${CYAN}  Mode: ${GREEN}${MODE_NAMES[$RUN_MODE]}${NC}"
echo -e "${CYAN}======================================${NC}"

case "$RUN_MODE" in
    1)
        check_vision || exit 1
        echo -e "${GREEN}[*] Demo mode${NC}"
        ENABLE_SERIAL=$(grep "^enable_serial:" runtime_config.yaml 2>/dev/null | sed "s/enable_serial: *//" | tr -d '\r' | sed 's/ *$//')
        if [ "$ENABLE_SERIAL" = "true" ]; then
            echo -e "${CYAN}[*] Sentry serial enabled (BB 66 frame tail)${NC}"
            # MVS驱动单独设置LD_LIBRARY_PATH，不影响ROS2
            MVCAM_COMMON_RUNENV=/opt/MVS/lib LD_LIBRARY_PATH=/opt/MVS/lib/64:/opt/MVS/lib/32:/opt/MVS/bin:$LD_LIBRARY_PATH ./infantry -v=assets/demo/demo.avi --sentry runtime_config.yaml
        else
            MVCAM_COMMON_RUNENV=/opt/MVS/lib LD_LIBRARY_PATH=/opt/MVS/lib/64:/opt/MVS/lib/32:/opt/MVS/bin:$LD_LIBRARY_PATH ./infantry -v=assets/demo/demo.avi runtime_config.yaml
        fi
        ;;
        
    2)
        check_vision || exit 1
        check_ros2 || exit 1
        source /opt/ros/humble/setup.bash
        source "$ROS2_WS/install/setup.bash" 2>/dev/null
        
        MAP_FILE="$PROJECT_DIR/maps/rmul2026.yaml"
        [ -f "maps/rmul2026_inflated.yaml" ] && MAP_FILE="$PROJECT_DIR/maps/rmul2026_inflated.yaml"
        
        echo -e "${GREEN}[*] Starting simulation...${NC}"
        python3 simulation/robot_simulator.py &
        sleep 3
        
        ros2 launch nav2_bringup bringup_launch.py \
            params_file:="$PROJECT_DIR/simulation/nav2_sim_params.yaml" \
            map:="$MAP_FILE" use_sim_time:=false &
        sleep 5
        
        python3 scripts/sentry_nav.py &
        # MVS驱动单独设置LD_LIBRARY_PATH
        MVCAM_COMMON_RUNENV=/opt/MVS/lib LD_LIBRARY_PATH=/opt/MVS/lib/64:/opt/MVS/lib/32:/opt/MVS/bin:$LD_LIBRARY_PATH ./infantry runtime_config.yaml &
        
        trap cleanup EXIT
        echo -e "${GREEN}[OK] Simulation started. Ctrl+C to stop${NC}"
        wait
        ;;
        
    3|4)
        check_vision || exit 1
        echo -e "${GREEN}[*] Competition mode${NC}"
        # MVS驱动单独设置LD_LIBRARY_PATH
        MVCAM_COMMON_RUNENV=/opt/MVS/lib LD_LIBRARY_PATH=/opt/MVS/lib/64:/opt/MVS/lib/32:/opt/MVS/bin:$LD_LIBRARY_PATH ./infantry runtime_config.yaml
        ;;
        
    5)
        # 哨兵比赛模式 = 导航 + 视觉自瞄
        check_vision || exit 1
        check_ros2 || exit 1
        source /opt/ros/humble/setup.bash
        source "$ROS2_WS/install/setup.bash" 2>/dev/null
        
        # 使用你建的地图 rm_map.yaml
        MAP_FILE="$PROJECT_DIR/maps/rm_map.yaml"
        if [ ! -f "$MAP_FILE" ]; then
            echo -e "${RED}[Error] Map not found: $MAP_FILE${NC}"
            echo -e "${YELLOW}请先运行 mode 6 建图${NC}"
            exit 1
        fi
        echo -e "${GREEN}[*] Using map: $MAP_FILE${NC}"
        
        trap cleanup EXIT
        
        # ========== 1. 启动雷达和 FAST-LIO ==========
        echo -e "${CYAN}[1/6] Starting Livox + FAST-LIO...${NC}"
        start_lidar
        sleep 3
        
        # ========== 2. 点云转2D激光 ==========
        echo -e "${CYAN}[2/6] Starting pointcloud to laserscan...${NC}"
        start_pointcloud_to_laserscan
        sleep 2
        
        # ========== 3. TF 桥接 ==========
        echo -e "${CYAN}[3/6] Starting TF bridge...${NC}"
        start_tf_bridge
        sleep 2
        
        # ========== 4. Nav2 导航 ==========
        echo -e "${CYAN}[4/6] Starting Nav2...${NC}"
        ros2 launch nav2_bringup bringup_launch.py \
            params_file:="$PROJECT_DIR/configs/nav2_params.yaml" \
            map:="$MAP_FILE" use_sim_time:=false &
        sleep 8
        
        # ========== 5. 导航 RViz (可选，比赛时可注释掉) ==========
        echo -e "${CYAN}[5/6] Starting Nav2 RViz...${NC}"
        ros2 run rviz2 rviz2 -d "$PROJECT_DIR/configs/nav2_rviz.rviz" &
        sleep 2
        
        # ========== 6. 哨兵导航脚本 ==========
        echo -e "${CYAN}[6/6] Starting sentry navigation...${NC}"
        python3 scripts/sentry_nav.py &
        sleep 1
        
        # ========== 7. 海康摄像头视觉自瞄 ==========
        echo -e "${GREEN}[*] Starting HikRobot vision (auto-aim)...${NC}"
        # MVS驱动单独设置LD_LIBRARY_PATH，隔离libusb环境
        MVCAM_COMMON_RUNENV=/opt/MVS/lib LD_LIBRARY_PATH=/opt/MVS/lib/64:/opt/MVS/lib/32:/opt/MVS/bin:$LD_LIBRARY_PATH ./infantry runtime_config.yaml &
        VISION_PID=$!
        
        echo -e "${CYAN}======================================${NC}"
        echo -e "${GREEN}[OK] Sentry mode started${NC}"
        echo -e "${CYAN}  - Navigation: Nav2 + FAST-LIO${NC}"
        echo -e "${CYAN}  - Vision: HikRobot auto-aim${NC}"
        echo -e "${CYAN}  - TF: map -> camera_init -> body${NC}"
        echo -e "${CYAN}======================================${NC}"
        echo -e "${YELLOW}  Press Ctrl+C to stop all${NC}"
        wait
        ;;
        
    6)
        # 建图模式（核心修复：使用新版libusb启动FAST-LIO）
        check_ros2 || exit 1
        source /opt/ros/humble/setup.bash
        source "$ROS2_WS/install/setup.bash" 2>/dev/null
        
        echo -e "${CYAN}[*] Mapping mode${NC}"
        echo -e "${CYAN}    - Move the robot/lidar to scan the environment${NC}"
        echo -e "${CYAN}    - Press 's' to save map${NC}"
        echo -e "${CYAN}    - Press 'q' to quit${NC}"
        mkdir -p maps
        
        trap cleanup EXIT
        
        # 启动雷达和 FAST-LIO（继承新版libusb环境）
        start_lidar
        sleep 5
        
        # 启动地图生成器
        echo -e "${GREEN}[*] Starting map generator...${NC}"
        python3 "$PROJECT_DIR/scripts/save_2d_map.py" "$PROJECT_DIR/maps/rm_map" &
        MAP_GEN_PID=$!
        sleep 2
        
        echo -e "${GREEN}[OK] Mapping started. Move around to build map.${NC}"
        echo -e "${CYAN}    Press 's' to save, 'q' to quit${NC}"
        
        while true; do
            read -n 1 -s key
            if [ "$key" = "s" ]; then
                echo -e "${YELLOW}[*] Saving map...${NC}"
                kill -INT $MAP_GEN_PID 2>/dev/null
                sleep 2
                if [ -f "$PROJECT_DIR/maps/rm_map.yaml" ]; then
                    echo -e "${GREEN}[OK] Map saved to maps/rm_map.yaml${NC}"
                else
                    echo -e "${RED}[Error] Failed to save map${NC}"
                fi
                # 重启地图生成器继续建图
                python3 "$PROJECT_DIR/scripts/save_2d_map.py" "$PROJECT_DIR/maps/rm_map" &
                MAP_GEN_PID=$!
            elif [ "$key" = "q" ]; then
                echo -e "${YELLOW}[*] Quitting...${NC}"
                kill -INT $MAP_GEN_PID 2>/dev/null
                sleep 1
                break
            fi
        done
        ;;
        
    *)
        echo -e "${RED}[Error] Invalid mode: $RUN_MODE${NC}"
        echo -e "Available: 1-Demo 2-Sim 3-Infantry 4-Hero 5-Sentry 6-Mapping"
        exit 1
        ;;
esac