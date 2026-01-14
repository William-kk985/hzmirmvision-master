/**
 * @file infantry.cpp
 * @brief HZMIR Infantry/Sentry Vision System - Full Auto-Aim Pipeline
 */

#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <fstream>
#include <opencv2/opencv.hpp>

#include "drivers/camera.hpp"
#include "drivers/gimbal/gimbal.hpp"
#include "drivers/sentry_serial/sentry_serial.hpp"
#include "core/aimer.hpp"
#include "core/solver.hpp"
#include "core/tracker.hpp"
#include "core/yolo.hpp"
#include "utils/exiter.hpp"
#include "utils/img_tools.hpp"
#include "utils/logger.hpp"
#include "utils/math_tools.hpp"

// ROS2 Marker 发布 (可选)
#ifdef USE_ROS2
#include "drivers/ros2/nav_marker_publisher.hpp"
#endif

const std::string keys =
  "{help h usage ? |       | Print help message}"
  "{video v        |       | Video file path (use camera if not specified)}"
  "{sentry         |       | Use sentry serial protocol (frame tail BB 66)}"
  "{@config-path   |       | YAML config file path}";

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  auto video_path = cli.get<std::string>("video");
  bool use_sentry_serial = cli.has("sentry");
  
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  auto yaml = YAML::LoadFile(config_path);
  bool enable_serial = yaml["enable_serial"] ? yaml["enable_serial"].as<bool>() : false;
  double bullet_speed = yaml["bullet_speed"] ? yaml["bullet_speed"].as<double>() : 27.0;

  tools::logger()->info("=== HZMIR Vision System ===");
  tools::logger()->info("Config: {}", config_path);
  tools::logger()->info("Bullet speed: {:.1f} m/s", bullet_speed);
  tools::logger()->info("Serial: {} ({})", enable_serial ? "enabled" : "disabled",
                        use_sentry_serial ? "sentry protocol" : "gimbal protocol");

  tools::Exiter exiter;

  // Video or Camera
  std::unique_ptr<io::Camera> camera;
  std::unique_ptr<cv::VideoCapture> video;
  std::unique_ptr<std::ifstream> pose_file;
  bool use_video = !video_path.empty();
  
  if (use_video) {
    video = std::make_unique<cv::VideoCapture>(video_path);
    tools::logger()->info("Video mode: {}", video_path);
    
    std::string pose_path = video_path;
    size_t dot_pos = pose_path.rfind('.');
    if (dot_pos != std::string::npos) {
      pose_path = pose_path.substr(0, dot_pos) + ".txt";
    } else {
      pose_path += ".txt";
    }
    
    pose_file = std::make_unique<std::ifstream>(pose_path);
    if (pose_file->is_open()) {
      tools::logger()->info("Pose file loaded: {}", pose_path);
    } else {
      tools::logger()->warn("No pose file: {}", pose_path);
      pose_file.reset();
    }
  } else {
    camera = std::make_unique<io::Camera>(config_path);
    tools::logger()->info("Camera mode");
  }

  // Serial communication (gimbal or sentry)
  std::unique_ptr<io::Gimbal> gimbal;
  std::unique_ptr<io::SentrySerial> sentry_serial;
  
  if (enable_serial) {
    if (use_sentry_serial) {
      sentry_serial = std::make_unique<io::SentrySerial>(config_path);
      tools::logger()->info("Sentry serial initialized (frame tail: BB 66)");
    } else {
      gimbal = std::make_unique<io::Gimbal>(config_path);
      tools::logger()->info("Gimbal serial initialized (CRC16)");
    }
  }

  // ROS2 Marker publisher for rviz2 visualization (可选)
#ifdef USE_ROS2
  std::shared_ptr<io::NavMarkerPublisher> nav_marker_pub;
  std::thread marker_spin_thread;
  if (use_sentry_serial) {
    rclcpp::init(argc, argv);
    nav_marker_pub = std::make_shared<io::NavMarkerPublisher>();
    marker_spin_thread = std::thread([nav_marker_pub]() {
      rclcpp::spin(nav_marker_pub);
    });
    tools::logger()->info("NavMarkerPublisher initialized for rviz2");
  }
#endif

  // Auto-aim modules
  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);

  cv::Mat img;
  auto t0 = std::chrono::steady_clock::now();
  io::Command last_command;
  int frame_count = 0;

  tools::logger()->info("Press 'q' to quit, space to pause");

  while (!exiter.exit()) {
    std::chrono::steady_clock::time_point timestamp;
    Eigen::Quaterniond q;

    if (use_video) {
      video->read(img);
      if (img.empty()) break;
      
      if (pose_file && pose_file->is_open()) {
        double t, w, x, y, z;
        if (*pose_file >> t >> w >> x >> y >> z) {
          timestamp = t0 + std::chrono::microseconds(int(t * 1e6));
          q = Eigen::Quaterniond(w, x, y, z);
        } else {
          timestamp = t0 + std::chrono::milliseconds(frame_count * 33);
          q = Eigen::Quaterniond::Identity();
        }
      } else {
        timestamp = t0 + std::chrono::milliseconds(frame_count * 33);
        q = Eigen::Quaterniond::Identity();
      }
    } else {
      camera->read(img, timestamp);
      if (enable_serial) {
        if (use_sentry_serial && sentry_serial) {
          q = sentry_serial->q(timestamp);
        } else if (gimbal) {
          q = gimbal->q(timestamp);
        }
      } else {
        q = Eigen::Quaterniond::Identity();
      }
    }

    if (img.empty()) continue;

    solver.set_R_gimbal2world(q);

    // ===== Auto-aim core logic =====
    auto armors = yolo.detect(img, frame_count);
    auto targets = tracker.track(armors, timestamp);
    auto command = aimer.aim(targets, timestamp, bullet_speed, false);

    if (!targets.empty() && aimer.debug_aim_point.valid &&
        std::abs(command.yaw - last_command.yaw) * 57.3 < 2) {
      command.shoot = true;
    }
    if (command.control) last_command = command;

    // Send command via serial
    if (enable_serial && command.control) {
      // 计算导航目标: 把云台yaw/pitch转换成世界坐标系下的方向向量
      // nav_x, nav_y 是目标方向的单位向量在水平面的投影
      // nav_w 是目标方向的yaw角（弧度）
      float nav_x = 0, nav_y = 0, nav_w = 0;
      
      if (!targets.empty()) {
        // 方法1: 直接用目标的世界坐标
        auto& target = targets.front();
        Eigen::VectorXd ekf_x = target.ekf_x();
        // ekf_x[0] = x, ekf_x[2] = y (水平面), ekf_x[4] = z (高度)
        float target_x = ekf_x[0];  // 目标x坐标 (m)
        float target_y = ekf_x[2];  // 目标y坐标 (m)
        float distance = std::sqrt(target_x * target_x + target_y * target_y);
        
        if (distance > 0.1f) {
          // 归一化为单位向量，表示目标方向
          nav_x = target_x / distance;
          nav_y = target_y / distance;
          nav_w = std::atan2(target_y, target_x);  // 目标方向的yaw角
        }
      }
      
      if (use_sentry_serial && sentry_serial) {
        sentry_serial->send(
          command.control, command.shoot,
          command.yaw, 0, 0,
          command.pitch, 0, 0,
          nav_x, nav_y, nav_w);
        
        // 更新 rviz2 Marker 显示
#ifdef USE_ROS2
        if (nav_marker_pub) {
          nav_marker_pub->update(nav_x, nav_y, nav_w);
        }
#endif
      } else if (gimbal) {
        gimbal->send(command.control, command.shoot,
                     command.yaw, 0, 0,
                     command.pitch, 0, 0);
      }
    }

    // ===== Visualization =====
    std::string serial_info = "Serial: OFF";
    if (enable_serial) {
      if (use_sentry_serial && sentry_serial) {
        auto state = sentry_serial->state();
        serial_info = fmt::format("Sentry: {} bullet={:.1f}m/s cnt={}",
          sentry_serial->mode_str(sentry_serial->mode()),
          state.bullet_speed, state.bullet_count);
      } else if (gimbal) {
        serial_info = fmt::format("Gimbal: {}", gimbal->str(gimbal->mode()));
      }
    }

    tools::draw_text(img,
      fmt::format("Frame:{} Detected:{} State:{}", 
        frame_count, armors.size(), tracker.state()),
      {10, 30}, {255, 255, 255});

    tools::draw_text(img,
      fmt::format("Cmd: yaw={:.2f} pitch={:.2f} shoot={}", 
        command.yaw * 57.3, command.pitch * 57.3, command.shoot ? "YES" : "NO"),
      {10, 60}, {154, 50, 205});

    tools::draw_text(img, serial_info, {10, 120}, {255, 200, 0});

    // Draw detected armors (yellow)
    for (const auto& armor : armors) {
      tools::draw_points(img, armor.points, {0, 255, 255});
    }

    // Draw predicted armor positions and aim point
    if (!targets.empty()) {
      auto& target = targets.front();
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      
      tools::draw_text(img,
        fmt::format("Target:{} Armors:{} w={:.2f}", 
          auto_aim::ARMOR_NAMES[target.name],
          armor_xyza_list.size(),
          target.ekf_x()[7]),
        {10, 90}, {0, 255, 0});

      // Draw ALL predicted armor positions (GREEN)
      for (const Eigen::Vector4d& xyza : armor_xyza_list) {
        auto image_points = solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      // Draw aim point (RED) - 击打点用粗线条和十字准星明确标出
      auto aim_point = aimer.debug_aim_point;
      Eigen::Vector4d aim_xyza = aim_point.xyza;
      auto image_points = solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
      if (aim_point.valid) {
        // 绘制装甲板轮廓（粗红线）
        tools::draw_points(img, image_points, {0, 0, 255}, 4);
        // 绘制击打点中心（十字准星 + 圆圈）
        tools::draw_aim_point(img, image_points, {0, 0, 255}, 20, 5);
        
        // 计算击打点像素中心 (4个角点的中心)
        cv::Point2f aim_pixel(0, 0);
        for (const auto& pt : image_points) {
          aim_pixel.x += pt.x;
          aim_pixel.y += pt.y;
        }
        aim_pixel.x /= 4;
        aim_pixel.y /= 4;
        
        // 显示击打点像素坐标
        tools::draw_text(img,
          fmt::format("AimPixel: ({:.1f}, {:.1f})", aim_pixel.x, aim_pixel.y),
          {10, 150}, {0, 0, 255});
        
        // 显示击打点 xyz 坐标
        Eigen::Vector3d aim_xyz = aim_xyza.head(3);
        tools::draw_text(img,
          fmt::format("AimXYZ: ({:.3f}, {:.3f}, {:.3f})", aim_xyz[0], aim_xyz[1], aim_xyz[2]),
          {10, 180}, {0, 255, 255});
        
        // 显示由 xyz 计算出的 raw yaw
        double raw_yaw = std::atan2(aim_xyz[1], aim_xyz[0]) * 57.3;
        tools::draw_text(img,
          fmt::format("RawYaw: {:.2f} deg", raw_yaw),
          {10, 210}, {255, 255, 0});
      }
    }

    // Display
    cv::Mat display;
    if (img.cols > 1280) cv::resize(img, display, {}, 0.5, 0.5);
    else display = img;
    
    cv::imshow("HZMIR Vision", display);
    int key = cv::waitKey(use_video ? 30 : 1);
    if (key == 'q' || key == 27) break;
    if (key == ' ') cv::waitKey(0);

    frame_count++;
  }

  // 清理 ROS2
#ifdef USE_ROS2
  if (use_sentry_serial && nav_marker_pub) {
    rclcpp::shutdown();
    if (marker_spin_thread.joinable()) {
      marker_spin_thread.join();
    }
  }
#endif

  tools::logger()->info("Finished, total {} frames", frame_count);
  return 0;
}
