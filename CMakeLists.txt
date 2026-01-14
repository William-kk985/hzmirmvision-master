cmake_minimum_required(VERSION 3.16.3)
project(hzmir_vision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# ============================================================================
# 编译选项
# ============================================================================
option(BUILD_SENTRY "编译哨兵(需要ROS2)" OFF)
option(BUILD_UAV "编译无人机" OFF)
option(BUILD_CALIBRATION "编译标定程序" ON)
option(BUILD_TESTS "编译测试程序" OFF)

message(STATUS "============================================")
message(STATUS "BUILD_SENTRY: ${BUILD_SENTRY}")
message(STATUS "BUILD_UAV: ${BUILD_UAV}")
message(STATUS "BUILD_CALIBRATION: ${BUILD_CALIBRATION}")
message(STATUS "BUILD_TESTS: ${BUILD_TESTS}")
message(STATUS "============================================")

# ============================================================================
# 依赖查找
# ============================================================================
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(spdlog REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nlohmann_json REQUIRED)

# OpenVINO
if(EXISTS "/opt/intel/openvino_2024.6.0/runtime/cmake/")
  set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake/")
elseif(EXISTS "/usr/lib/x86_64-linux-gnu/cmake/openvino2024/")
  set(OpenVINO_DIR "/usr/lib/x86_64-linux-gnu/cmake/openvino2024/")
endif()
find_package(OpenVINO REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR}/src)

# ============================================================================
# 子模块
# ============================================================================
add_subdirectory(src/utils)
add_subdirectory(src/drivers)
add_subdirectory(src/core)
add_subdirectory(src/perception)

# ============================================================================
# 主程序
# ============================================================================
add_executable(infantry src/apps/infantry.cpp)
target_link_libraries(infantry ${OpenCV_LIBS} fmt::fmt yaml-cpp core utils drivers)

# ============================================================================
# 主程序 (ROS2版本，支持rviz2显示)
# ============================================================================
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(visualization_msgs QUIET)
find_package(tf2_ros QUIET)

if(ament_cmake_FOUND AND rclcpp_FOUND AND visualization_msgs_FOUND AND tf2_ros_FOUND AND tf2_geometry_msgs_FOUND)
  message(STATUS "ROS2 found, building infantry_ros2 with rviz2 marker support...")
  
  add_executable(infantry_ros2 src/apps/infantry.cpp)
  target_compile_definitions(infantry_ros2 PRIVATE USE_ROS2)
  target_link_libraries(infantry_ros2 ${OpenCV_LIBS} fmt::fmt yaml-cpp core utils drivers)
else()
  message(STATUS "ROS2 not found, infantry_ros2 will not be built")
endif()

# ============================================================================
# 无人机
# ============================================================================
if(BUILD_UAV)
  add_executable(uav src/apps/uav.cpp)
  add_executable(uav_debug src/apps/uav_debug.cpp)
  target_link_libraries(uav ${OpenCV_LIBS} fmt::fmt yaml-cpp core utils drivers)
  target_link_libraries(uav_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp core utils drivers)
endif()

# ============================================================================
# 标定程序
# ============================================================================
if(BUILD_CALIBRATION)
  add_executable(capture src/calibration/capture.cpp)
  add_executable(calibrate_camera src/calibration/calibrate_camera.cpp)
  add_executable(calibrate_handeye src/calibration/calibrate_handeye.cpp)
  add_executable(calibrate_robotworld_handeye src/calibration/calibrate_robotworld_handeye.cpp)
  add_executable(split_video src/calibration/split_video.cpp)

  target_link_libraries(capture ${OpenCV_LIBS} fmt::fmt utils drivers)
  target_link_libraries(calibrate_camera ${OpenCV_LIBS} fmt::fmt yaml-cpp utils)
  target_link_libraries(calibrate_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp utils)
  target_link_libraries(calibrate_robotworld_handeye ${OpenCV_LIBS} fmt::fmt yaml-cpp utils)
  target_link_libraries(split_video ${OpenCV_LIBS} fmt::fmt utils)
endif()

# ============================================================================
# 测试程序
# ============================================================================
if(BUILD_TESTS)
  add_executable(auto_aim_test src/tests/auto_aim_test.cpp)
  target_link_libraries(auto_aim_test ${OpenCV_LIBS} fmt::fmt yaml-cpp utils drivers core)

  add_executable(camera_test src/tests/camera_test.cpp)
  add_executable(camera_detect_test src/tests/camera_detect_test.cpp)
  target_link_libraries(camera_test ${OpenCV_LIBS} fmt::fmt utils drivers)
  target_link_libraries(camera_detect_test ${OpenCV_LIBS} fmt::fmt yaml-cpp utils core drivers)
  
  # 相对角度自瞄测试 (不需要 IMU)
  add_executable(auto_aim_relative src/apps/auto_aim_relative.cpp)
  target_link_libraries(auto_aim_relative ${OpenCV_LIBS} fmt::fmt yaml-cpp utils drivers core)
endif()

# ============================================================================
# 哨兵 (需要ROS2)
# ============================================================================
if(BUILD_SENTRY)
  find_package(ament_cmake QUIET)
  find_package(rclcpp QUIET)
  find_package(std_msgs QUIET)
  find_package(rosidl_typesupport_cpp QUIET)
  find_package(sp_msgs QUIET)

  if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND)
    message(STATUS "ROS2 found, building sentry...")
    
    add_executable(sentry src/apps/sentry.cpp)
    add_executable(sentry_debug src/apps/sentry_debug.cpp)

    target_link_libraries(sentry ${OpenCV_LIBS} fmt::fmt yaml-cpp core perception utils drivers)
    target_link_libraries(sentry_debug ${OpenCV_LIBS} fmt::fmt yaml-cpp core perception utils drivers)
  else()
    message(WARNING "BUILD_SENTRY=ON but ROS2 not found")
  endif()
endif()

message(STATUS "")
message(STATUS "编译目标: infantry")
message(STATUS "")
