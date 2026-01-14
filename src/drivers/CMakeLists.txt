cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_subdirectory(serial)

# 创建目标 drivers
add_library(drivers STATIC 
    hikrobot/hikrobot.cpp    
    mindvision/mindvision.cpp  
    usbcamera/usbcamera.cpp
    webcam/webcam.cpp
    camera.cpp
    cboard.cpp
    dm_imu/dm_imu.cpp
    gimbal/gimbal.cpp
    sentry_serial/sentry_serial.cpp
)

# hikrobot
target_include_directories(drivers PUBLIC hikrobot/include)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(drivers PUBLIC hikrobot/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_link_directories(drivers PUBLIC hikrobot/lib/arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

# mindvision
target_include_directories(drivers PUBLIC mindvision/include)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(drivers PUBLIC mindvision/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_link_directories(drivers PUBLIC mindvision/lib/arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

target_link_libraries(drivers MvCameraControl MVSDK usb-1.0 yaml-cpp serial)

################## 检查 ROS 环境 ##################
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
find_package(rosidl_typesupport_cpp QUIET)
find_package(sp_msgs QUIET)
find_package(visualization_msgs QUIET)
find_package(geometry_msgs QUIET)
find_package(tf2 QUIET)
find_package(tf2_ros QUIET)
find_package(tf2_geometry_msgs QUIET)

# NavMarkerPublisher 只需要基础 ROS2 包
if(ament_cmake_FOUND AND rclcpp_FOUND AND visualization_msgs_FOUND AND tf2_ros_FOUND AND tf2_geometry_msgs_FOUND)
    message(STATUS "ROS2 visualization packages found, compiling NavMarkerPublisher...")
    
    target_sources(drivers PRIVATE ros2/nav_marker_publisher.cpp)
    target_compile_definitions(drivers PUBLIC USE_ROS2)
    ament_target_dependencies(drivers 
        rclcpp 
        visualization_msgs 
        geometry_msgs 
        tf2 
        tf2_ros 
        tf2_geometry_msgs
    )
else()
    message(STATUS "ROS2 visualization packages not found, NavMarkerPublisher disabled.")
endif()

# 完整 ROS2 功能需要 sp_msgs
if(ament_cmake_FOUND AND rclcpp_FOUND AND std_msgs_FOUND AND rosidl_typesupport_cpp_FOUND AND sp_msgs_FOUND)
    message(STATUS "Full ROS2 environment found, compiling all ROS2 code.")
    
    target_sources(drivers PRIVATE 
        ros2/publish2nav.cpp 
        ros2/ros2.cpp 
        ros2/subscribe2nav.cpp
    )

    include_directories(${std_msgs_INCLUDE_DIRS})
    ament_target_dependencies(drivers rclcpp std_msgs sp_msgs)
else()
    message(STATUS "sp_msgs not found, skipping publish2nav/subscribe2nav.")
endif()
