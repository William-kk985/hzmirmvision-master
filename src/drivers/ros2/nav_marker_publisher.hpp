/**
 * @file nav_marker_publisher.hpp
 * @brief 在 rviz2 上显示导航目标方向的 Marker
 */

#ifndef IO__NAV_MARKER_PUBLISHER_HPP
#define IO__NAV_MARKER_PUBLISHER_HPP

#include <rclcpp/rclcpp.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>

#include <memory>
#include <string>
#include <atomic>
#include <thread>
#include <mutex>

namespace io
{

class NavMarkerPublisher : public rclcpp::Node
{
public:
  NavMarkerPublisher();
  ~NavMarkerPublisher();

  /**
   * @brief 更新导航目标方向
   * @param nav_x 目标方向单位向量 X 分量
   * @param nav_y 目标方向单位向量 Y 分量  
   * @param nav_w 目标方向 yaw 角 (rad)
   */
  void update(float nav_x, float nav_y, float nav_w);

  void start();

private:
  void timer_callback();

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::mutex mutex_;
  float nav_x_ = 0;
  float nav_y_ = 0;
  float nav_w_ = 0;
  bool has_target_ = false;

  std::string base_frame_ = "body";
  std::string global_frame_ = "camera_init";
};

}  // namespace io

#endif  // IO__NAV_MARKER_PUBLISHER_HPP
