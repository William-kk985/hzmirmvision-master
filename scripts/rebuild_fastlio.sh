#!/bin/bash
# 重新编译 FAST-LIO (修改源码后使用)

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"

# 检查路径是否包含中文
if echo "$PROJECT_DIR" | grep -qP '[^\x00-\x7F]'; then
    ROS2_WS=~/hzmir_ros2_ws
else
    ROS2_WS="$PROJECT_DIR/ros2_ws"
fi

echo "ROS2 工作空间: $ROS2_WS"

source /opt/ros/humble/setup.bash
cd "$ROS2_WS"

# 清理旧的编译
rm -rf build/fast_lio install/fast_lio

# 重新编译
colcon build --packages-select fast_lio --cmake-args -DCMAKE_BUILD_TYPE=Release

echo ""
echo "编译完成！请运行: source $ROS2_WS/install/setup.bash"
