/**
 * @file auto_aim_relative.cpp
 * @brief 相对角度自瞄测试程序 - 不需要 IMU
 * 
 * 输出的 yaw/pitch 是相对于云台当前朝向的偏差角度
 * yaw = 0 表示目标在正前方
 */

#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <opencv2/opencv.hpp>

#include "drivers/camera.hpp"
#include "core/aimer.hpp"
#include "core/solver.hpp"
#include "core/tracker.hpp"
#include "core/yolo.hpp"
#include "utils/exiter.hpp"
#include "utils/img_tools.hpp"
#include "utils/logger.hpp"

using namespace std::chrono;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/sentry.yaml    | yaml配置文件路径 }"
  "{bullet-speed b | 27.0                   | 弹速 m/s }";

int main(int argc, char * argv[])
{
  tools::Exiter exiter;

  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  auto config_path = cli.get<std::string>(0);
  auto bullet_speed = cli.get<double>("bullet-speed");

  // 检查是否启用相对角度模式
  auto yaml = YAML::LoadFile(config_path);
  bool use_relative_mode = yaml["use_relative_mode"] ? yaml["use_relative_mode"].as<bool>() : false;
  if (!use_relative_mode) {
    tools::logger()->warn("请在配置文件中设置 use_relative_mode: true");
  }

  io::Camera camera(config_path);
  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Aimer aimer(config_path);

  cv::Mat img;
  std::chrono::steady_clock::time_point timestamp;

  tools::logger()->info("===========================================");
  tools::logger()->info("相对角度自瞄测试程序");
  tools::logger()->info("弹速: {:.1f} m/s", bullet_speed);
  tools::logger()->info("输出的 yaw/pitch 是相对于云台的偏差角度");
  tools::logger()->info("yaw=0 表示目标在正前方");
  tools::logger()->info("===========================================");

  while (!exiter.exit()) {
    camera.read(img, timestamp);

    // 相对角度模式下，使用单位四元数（不需要 IMU）
    Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
    solver.set_R_gimbal2world(q);

    auto armors = yolo.detect(img);
    auto targets = tracker.track(armors, timestamp);

    io::Command command{false, false, 0, 0};

    if (!targets.empty()) {
      command = aimer.aim(targets, timestamp, bullet_speed, true);
    }

    // 绘制检测结果
    tools::draw_text(img, fmt::format("[{}]", tracker.state()), {10, 30}, {255, 255, 255});

    for (const auto & armor : armors) {
      tools::draw_points(img, armor.points, {0, 255, 0}, 2);
      tools::draw_text(img, auto_aim::ARMOR_NAMES[armor.name], armor.center, {0, 255, 0});
    }

    if (!targets.empty()) {
      auto target = targets.front();

      // 绘制预测的装甲板位置
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      // 绘制击打点
      auto aim_point = aimer.debug_aim_point;
      if (aim_point.valid) {
        Eigen::Vector4d aim_xyza = aim_point.xyza;
        auto image_points =
          solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 0, 255}, 4);
        tools::draw_aim_point(img, image_points, {0, 0, 255}, 20, 5);
      }
    }

    // 显示相对角度
    if (command.control) {
      double rel_yaw_deg = command.yaw * 57.3;
      double rel_pitch_deg = command.pitch * 57.3;
      
      tools::draw_text(img, fmt::format("rel_yaw: {:.2f} deg", rel_yaw_deg), {10, 60}, {0, 255, 255});
      tools::draw_text(img, fmt::format("rel_pitch: {:.2f} deg", rel_pitch_deg), {10, 90}, {0, 255, 255});
      
      // 在画面中心画十字线
      int cx = img.cols / 2;
      int cy = img.rows / 2;
      cv::line(img, {cx - 30, cy}, {cx + 30, cy}, {255, 255, 0}, 1);
      cv::line(img, {cx, cy - 30}, {cx, cy + 30}, {255, 255, 0}, 1);
    }

    cv::resize(img, img, {}, 0.5, 0.5);
    cv::imshow("Auto Aim Relative", img);
    auto key = cv::waitKey(1);
    if (key == 'q') break;
  }

  return 0;
}
