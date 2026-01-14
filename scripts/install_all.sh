#!/bin/bash
# ============================================================================
# HZMIR Vision System - 一键环境配置脚本
# 包含：基础依赖 + OpenVINO + ROS2 + FAST-LIO2 + Nav2
# 所有第三方库使用本地 third_party 目录，无需重复下载
# ============================================================================

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

# 获取脚本所在目录的绝对路径
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
THIRD_PARTY="$PROJECT_DIR/third_party"

# 检查路径是否包含中文，如果有则使用外部工作空间（ROS2不支持中文路径）
if echo "$PROJECT_DIR" | grep -qP '[^\x00-\x7F]'; then
    echo -e "${YELLOW}警告: 项目路径包含中文，ROS2工作空间将创建在 ~/hzmir_ros2_ws${NC}"
    echo -e "${YELLOW}建议: 将项目移动到英文路径，如 ~/2026RM/v1/hzmirmvision${NC}"
    FASTLIO_WS=~/hzmir_ros2_ws
else
    FASTLIO_WS="$PROJECT_DIR/ros2_ws"
fi

echo -e "${CYAN}╔══════════════════════════════════════════════════════════╗${NC}"
echo -e "${CYAN}║  HZMIR Vision System - 一键环境配置                      ║${NC}"
echo -e "${CYAN}║  基础依赖 + OpenVINO + ROS2 + FAST-LIO2 + Nav2           ║${NC}"
echo -e "${CYAN}╚══════════════════════════════════════════════════════════╝${NC}"
echo ""
echo -e "项目目录: ${CYAN}$PROJECT_DIR${NC}"
echo -e "第三方库: ${CYAN}$THIRD_PARTY${NC}"
echo ""

# ============================================================================
# 辅助函数
# ============================================================================
check_command() {
    command -v "$1" &> /dev/null
}

# ============================================================================
# Step 1: 换源（可选）
# ============================================================================
setup_mirrors() {
    echo -e "${GREEN}[1/8] 检查软件源...${NC}"
    
    read -p "是否换成清华源加速下载？(y/N): " -n 1 -r
    echo
    if [[ $REPLY =~ ^[Yy]$ ]]; then
        echo -e "${CYAN}  备份并更换软件源...${NC}"
        sudo cp /etc/apt/sources.list /etc/apt/sources.list.bak
        
        sudo tee /etc/apt/sources.list << 'EOF'
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ jammy main restricted universe multiverse
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ jammy-updates main restricted universe multiverse
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ jammy-backports main restricted universe multiverse
deb https://mirrors.tuna.tsinghua.edu.cn/ubuntu/ jammy-security main restricted universe multiverse
EOF
        echo -e "${GREEN}  [✓] 已换成清华源${NC}"
    else
        echo -e "${YELLOW}  跳过换源${NC}"
    fi
    
    sudo apt update
}

# ============================================================================
# Step 2: 安装基础依赖
# ============================================================================
install_base_deps() {
    echo -e "${GREEN}[2/8] 安装基础依赖...${NC}"
    
    sudo apt install -y \
        build-essential cmake git pkg-config wget curl gnupg2 \
        lsb-release software-properties-common locales
    
    # 设置 locale
    sudo locale-gen en_US en_US.UTF-8
    export LANG=en_US.UTF-8
    
    echo -e "${GREEN}  [✓] 基础依赖安装完成${NC}"
}

# ============================================================================
# Step 3: 安装视觉依赖
# ============================================================================
install_vision_deps() {
    echo -e "${GREEN}[3/8] 安装视觉依赖...${NC}"
    
    sudo apt install -y \
        libopencv-dev libfmt-dev libeigen3-dev libspdlog-dev \
        libyaml-cpp-dev nlohmann-json3-dev libceres-dev
    
    # libusb（海康相机需要）
    sudo apt install -y libusb-1.0-0-dev || {
        echo -e "${YELLOW}  libusb 安装失败，尝试修复...${NC}"
        sudo apt install -y libusb-1.0-0-dev --fix-broken || true
    }
    
    echo -e "${GREEN}  [✓] 视觉依赖安装完成${NC}"
}

# ============================================================================
# Step 4: 安装 OpenVINO
# ============================================================================
install_openvino() {
    echo -e "${GREEN}[4/8] 安装 OpenVINO 2024...${NC}"
    
    if [ -d "/opt/intel/openvino_2024" ]; then
        echo -e "${YELLOW}  OpenVINO 已安装，跳过${NC}"
        return
    fi
    
    # 添加 Intel 源
    wget -qO - https://apt.repos.intel.com/intel-gpg-keys/GPG-PUB-KEY-INTEL-SW-PRODUCTS.PUB | \
        sudo gpg --dearmor -o /usr/share/keyrings/intel-openvino-archive-keyring.gpg 2>/dev/null || true
    
    echo "deb [signed-by=/usr/share/keyrings/intel-openvino-archive-keyring.gpg] https://apt.repos.intel.com/openvino/2024 ubuntu22 main" | \
        sudo tee /etc/apt/sources.list.d/intel-openvino-2024.list
    
    sudo apt update
    sudo apt install -y openvino-2024.6.0
    
    echo -e "${GREEN}  [✓] OpenVINO 安装完成${NC}"
}

# ============================================================================
# Step 5: 安装 ROS2 Humble
# ============================================================================
install_ros2() {
    echo -e "${GREEN}[5/8] 安装 ROS2 Humble...${NC}"
    
    if check_command ros2; then
        source /opt/ros/humble/setup.bash
        echo -e "${YELLOW}  ROS2 已安装: $(ros2 --version)${NC}"
        return
    fi
    
    # 添加 ROS2 源
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    
    ARCH=$(dpkg --print-architecture)
    CODENAME=$(lsb_release -cs)
    echo "deb [arch=${ARCH} signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${CODENAME} main" | \
        sudo tee /etc/apt/sources.list.d/ros2.list
    
    sudo apt update
    sudo apt install -y ros-humble-desktop ros-dev-tools
    
    # 添加到 bashrc
    if ! grep -q "source /opt/ros/humble/setup.bash" ~/.bashrc; then
        echo "" >> ~/.bashrc
        echo "# ROS2 Humble" >> ~/.bashrc
        echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
    fi
    
    source /opt/ros/humble/setup.bash
    echo -e "${GREEN}  [✓] ROS2 Humble 安装完成${NC}"
}

# ============================================================================
# Step 6: 安装 ROS2 依赖包 + Nav2
# ============================================================================
install_ros2_deps() {
    echo -e "${GREEN}[6/8] 安装 ROS2 依赖包 + Nav2...${NC}"
    
    source /opt/ros/humble/setup.bash
    
    sudo apt install -y \
        ros-humble-pcl-conversions ros-humble-pcl-ros \
        ros-humble-cv-bridge ros-humble-tf2-ros ros-humble-tf2-eigen \
        ros-humble-tf2-geometry-msgs ros-humble-nav-msgs \
        ros-humble-sensor-msgs ros-humble-geometry-msgs \
        ros-humble-visualization-msgs \
        ros-humble-navigation2 ros-humble-nav2-bringup \
        ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan \
        ros-humble-robot-localization ros-humble-joint-state-publisher \
        ros-humble-xacro ros-humble-robot-state-publisher
    
    echo -e "${GREEN}  [✓] ROS2 依赖包 + Nav2 安装完成${NC}"
}

# ============================================================================
# Step 7: 安装 Livox SDK2
# ============================================================================
install_livox_sdk2() {
    echo -e "${GREEN}[7/8] 安装 Livox SDK2...${NC}"
    
    if [ -f "/usr/local/lib/liblivox_lidar_sdk_shared.so" ]; then
        echo -e "${YELLOW}  Livox SDK2 已安装，跳过${NC}"
        return
    fi
    
    # 检查本地源码
    if [ ! -d "$THIRD_PARTY/Livox-SDK2-master" ]; then
        echo -e "${CYAN}  下载 Livox-SDK2...${NC}"
        mkdir -p "$THIRD_PARTY"
        cd "$THIRD_PARTY"
        git clone https://github.com/Livox-SDK/Livox-SDK2.git Livox-SDK2-master || \
        git clone https://gitee.com/livox-sdk/Livox-SDK2.git Livox-SDK2-master
    fi
    
    echo -e "${CYAN}  编译 Livox SDK2...${NC}"
    cd "$THIRD_PARTY/Livox-SDK2-master"
    mkdir -p build && cd build
    cmake .. && make -j$(nproc)
    sudo make install
    sudo ldconfig
    
    echo -e "${GREEN}  [✓] Livox SDK2 安装完成${NC}"
}

# ============================================================================
# Step 8: 安装 FAST-LIO2 + livox_ros_driver2
# ============================================================================
install_fastlio() {
    echo -e "${GREEN}[8/8] 安装 FAST-LIO2 + livox_ros_driver2...${NC}"
    
    source /opt/ros/humble/setup.bash
    mkdir -p $FASTLIO_WS/src
    
    # ========== livox_ros_driver2 ==========
    echo -e "${CYAN}  [8a] 配置 livox_ros_driver2...${NC}"
    
    # 检查本地源码
    if [ ! -d "$THIRD_PARTY/livox_ros_driver2-master" ]; then
        echo -e "${CYAN}  下载 livox_ros_driver2...${NC}"
        cd "$THIRD_PARTY"
        git clone https://github.com/Livox-SDK/livox_ros_driver2.git livox_ros_driver2-master || \
        git clone https://gitee.com/livox-sdk/livox_ros_driver2.git livox_ros_driver2-master
    fi
    
    # 确保 package.xml 存在
    if [ ! -f "$THIRD_PARTY/livox_ros_driver2-master/package.xml" ]; then
        cp "$THIRD_PARTY/livox_ros_driver2-master/package_ROS2.xml" \
           "$THIRD_PARTY/livox_ros_driver2-master/package.xml"
    fi
    
    # 复制到工作空间
    if [ ! -d "$FASTLIO_WS/src/livox_ros_driver2" ]; then
        cp -r "$THIRD_PARTY/livox_ros_driver2-master" "$FASTLIO_WS/src/livox_ros_driver2"
    fi
    
    # ========== FAST-LIO2 ==========
    echo -e "${CYAN}  [8b] 配置 FAST-LIO2...${NC}"
    
    # 检查本地源码
    if [ ! -d "$THIRD_PARTY/FAST_LIO-ROS2" ]; then
        echo -e "${CYAN}  下载 FAST-LIO2...${NC}"
        cd "$THIRD_PARTY"
        git clone https://github.com/Taeyoung96/FAST_LIO_ROS2.git FAST_LIO-ROS2 || \
        git clone https://gitee.com/mirrors/FAST_LIO_ROS2.git FAST_LIO-ROS2
    fi
    
    # 检查 ikd-Tree
    if [ ! -f "$THIRD_PARTY/FAST_LIO-ROS2/include/ikd-Tree/ikd_Tree.cpp" ]; then
        echo -e "${CYAN}  下载 ikd-Tree...${NC}"
        cd "$THIRD_PARTY/FAST_LIO-ROS2/include"
        rm -rf ikd-Tree
        git clone https://github.com/hku-mars/ikd-Tree.git ikd-Tree || \
        git clone https://gitee.com/mirrors/ikd-Tree.git ikd-Tree
        # 复制源文件到正确位置
        if [ -d "ikd-Tree/ikd-Tree" ]; then
            cp ikd-Tree/ikd-Tree/* ikd-Tree/
        fi
    fi
    
    # 复制到工作空间
    if [ ! -d "$FASTLIO_WS/src/fast_lio" ]; then
        cp -r "$THIRD_PARTY/FAST_LIO-ROS2" "$FASTLIO_WS/src/fast_lio"
    fi
    
    # ========== 编译 ==========
    echo -e "${CYAN}  [8c] 编译 ROS2 工作空间...${NC}"
    cd $FASTLIO_WS
    
    colcon build --packages-select livox_ros_driver2 \
        --cmake-args -DROS_EDITION="ROS2" -DHUMBLE_ROS="humble" || {
        echo -e "${RED}  livox_ros_driver2 编译失败${NC}"
    }
    
    source $FASTLIO_WS/install/setup.bash 2>/dev/null || true
    
    colcon build --packages-select fast_lio \
        --cmake-args -DCMAKE_BUILD_TYPE=Release || {
        echo -e "${RED}  fast_lio 编译失败${NC}"
    }
    
    # 添加到 bashrc
    if ! grep -q "source.*hzmirmvision/ros2_ws/install/setup.bash" ~/.bashrc; then
        echo "" >> ~/.bashrc
        echo "# HZMIR ROS2 workspace" >> ~/.bashrc
        echo "source $FASTLIO_WS/install/setup.bash" >> ~/.bashrc
    fi
    
    echo -e "${GREEN}  [✓] FAST-LIO2 + livox_ros_driver2 安装完成${NC}"
}

# ============================================================================
# 复制配置文件
# ============================================================================
copy_configs() {
    echo -e "${GREEN}[*] 复制配置文件...${NC}"
    
    # 复制 MID-360 配置
    if [ -f "$PROJECT_DIR/configs/MID360_config.json" ]; then
        mkdir -p $FASTLIO_WS/src/livox_ros_driver2/config/
        cp "$PROJECT_DIR/configs/MID360_config.json" \
           "$FASTLIO_WS/src/livox_ros_driver2/config/"
    fi
    
    # 复制 FAST-LIO 配置
    if [ -f "$PROJECT_DIR/configs/fastlio_mid360.yaml" ]; then
        mkdir -p $FASTLIO_WS/src/fast_lio/config/
        cp "$PROJECT_DIR/configs/fastlio_mid360.yaml" \
           "$FASTLIO_WS/src/fast_lio/config/mid360.yaml"
    fi
    
    echo -e "${GREEN}  [✓] 配置文件复制完成${NC}"
}

# ============================================================================
# 主流程
# ============================================================================
main() {
    echo -e "${YELLOW}开始安装，整个过程可能需要 30-60 分钟...${NC}"
    echo ""
    
    setup_mirrors
    install_base_deps
    install_vision_deps
    install_openvino
    install_ros2
    install_ros2_deps
    install_livox_sdk2
    install_fastlio
    copy_configs
    
    echo ""
    echo -e "${GREEN}╔══════════════════════════════════════════════════════════╗${NC}"
    echo -e "${GREEN}║  环境配置完成!                                           ║${NC}"
    echo -e "${GREEN}╚══════════════════════════════════════════════════════════╝${NC}"
    echo ""
    echo -e "请运行: ${YELLOW}source ~/.bashrc${NC}"
    echo ""
    echo -e "然后编译视觉系统:"
    echo -e "  ${CYAN}cd $PROJECT_DIR${NC}"
    echo -e "  ${CYAN}./build.sh${NC}"
    echo ""
    echo -e "运行:"
    echo -e "  ${CYAN}./run.sh${NC}              # 演示/步兵/英雄"
    echo -e "  ${CYAN}./run.sh sentry-map${NC}   # 哨兵建图"
    echo -e "  ${CYAN}./run.sh sentry-nav${NC}   # 哨兵导航"
    echo ""
}

main "$@"
