/**
 * @file nav_marker_publisher.cpp
 * @brief 在 rviz2 上显示导航目标方向的 Marker 实现
 */

#include "nav_marker_publisher.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <cmath>
#include <sstream>
#include <iomanip>

namespace io
{

NavMarkerPublisher::NavMarkerPublisher() : Node("nav_marker_publisher")
{
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "nav_target_marker", 10);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  // 10Hz 更新 Marker
  timer_ = this->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&NavMarkerPublisher::timer_callback, this));

  RCLCPP_INFO(this->get_logger(), "NavMarkerPublisher initialized");
}

NavMarkerPublisher::~NavMarkerPublisher()
{
  RCLCPP_INFO(this->get_logger(), "NavMarkerPublisher shutting down");
}

void NavMarkerPublisher::update(float nav_x, float nav_y, float nav_w)
{
  std::lock_guard<std::mutex> lock(mutex_);
  nav_x_ = nav_x;
  nav_y_ = nav_y;
  nav_w_ = nav_w;
  has_target_ = (std::abs(nav_x) > 0.01f || std::abs(nav_y) > 0.01f);
}

void NavMarkerPublisher::timer_callback()
{
  float nav_x, nav_y, nav_w;
  bool has_target;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    nav_x = nav_x_;
    nav_y = nav_y_;
    nav_w = nav_w_;
    has_target = has_target_;
  }

  // 获取机器人当前位置
  geometry_msgs::msg::TransformStamped transform;
  try {
    transform = tf_buffer_->lookupTransform(
      global_frame_, base_frame_, tf2::TimePointZero);
  } catch (const tf2::TransformException& ex) {
    return;  // TF 还没准备好
  }

  auto marker_array = visualization_msgs::msg::MarkerArray();
  auto now = this->get_clock()->now();

  // ========== Marker 1: 箭头显示目标方向 ==========
  auto arrow_marker = visualization_msgs::msg::Marker();
  arrow_marker.header.frame_id = global_frame_;
  arrow_marker.header.stamp = now;
  arrow_marker.ns = "nav_target";
  arrow_marker.id = 0;
  arrow_marker.type = visualization_msgs::msg::Marker::ARROW;
  
  if (has_target) {
    arrow_marker.action = visualization_msgs::msg::Marker::ADD;
    
    // 箭头起点: 机器人当前位置
    arrow_marker.pose.position.x = transform.transform.translation.x;
    arrow_marker.pose.position.y = transform.transform.translation.y;
    arrow_marker.pose.position.z = transform.transform.translation.z + 0.3;  // 稍微抬高
    
    // 箭头方向: nav_w
    tf2::Quaternion q;
    q.setRPY(0, 0, nav_w);
    arrow_marker.pose.orientation.x = q.x();
    arrow_marker.pose.orientation.y = q.y();
    arrow_marker.pose.orientation.z = q.z();
    arrow_marker.pose.orientation.w = q.w();
    
    // 箭头大小
    arrow_marker.scale.x = 1.5;  // 长度
    arrow_marker.scale.y = 0.15; // 宽度
    arrow_marker.scale.z = 0.15; // 高度
    
    // 红色
    arrow_marker.color.r = 1.0;
    arrow_marker.color.g = 0.2;
    arrow_marker.color.b = 0.2;
    arrow_marker.color.a = 0.9;
  } else {
    arrow_marker.action = visualization_msgs::msg::Marker::DELETE;
  }
  
  arrow_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
  marker_array.markers.push_back(arrow_marker);

  // ========== Marker 2: 文字显示 X, Y, W 数值 ==========
  auto text_marker = visualization_msgs::msg::Marker();
  text_marker.header.frame_id = global_frame_;
  text_marker.header.stamp = now;
  text_marker.ns = "nav_target";
  text_marker.id = 1;
  text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  
  if (has_target) {
    text_marker.action = visualization_msgs::msg::Marker::ADD;
    
    // 文字位置: 机器人上方
    text_marker.pose.position.x = transform.transform.translation.x;
    text_marker.pose.position.y = transform.transform.translation.y;
    text_marker.pose.position.z = transform.transform.translation.z + 1.0;
    
    // 格式化文字
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    oss << "X:" << nav_x << " Y:" << nav_y << "\n";
    oss << "W:" << (nav_w * 57.3) << "°";  // 转换为角度显示
    text_marker.text = oss.str();
    
    // 文字大小
    text_marker.scale.z = 0.3;
    
    // 黄色
    text_marker.color.r = 1.0;
    text_marker.color.g = 1.0;
    text_marker.color.b = 0.0;
    text_marker.color.a = 1.0;
  } else {
    text_marker.action = visualization_msgs::msg::Marker::DELETE;
  }
  
  text_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
  marker_array.markers.push_back(text_marker);

  // ========== Marker 3: 目标点球体 ==========
  auto sphere_marker = visualization_msgs::msg::Marker();
  sphere_marker.header.frame_id = global_frame_;
  sphere_marker.header.stamp = now;
  sphere_marker.ns = "nav_target";
  sphere_marker.id = 2;
  sphere_marker.type = visualization_msgs::msg::Marker::SPHERE;
  
  if (has_target) {
    sphere_marker.action = visualization_msgs::msg::Marker::ADD;
    
    // 球体位置: 箭头指向的方向 2m 处
    sphere_marker.pose.position.x = transform.transform.translation.x + nav_x * 2.0;
    sphere_marker.pose.position.y = transform.transform.translation.y + nav_y * 2.0;
    sphere_marker.pose.position.z = transform.transform.translation.z + 0.3;
    
    sphere_marker.pose.orientation.w = 1.0;
    
    // 球体大小
    sphere_marker.scale.x = 0.2;
    sphere_marker.scale.y = 0.2;
    sphere_marker.scale.z = 0.2;
    
    // 绿色
    sphere_marker.color.r = 0.2;
    sphere_marker.color.g = 1.0;
    sphere_marker.color.b = 0.2;
    sphere_marker.color.a = 0.8;
  } else {
    sphere_marker.action = visualization_msgs::msg::Marker::DELETE;
  }
  
  sphere_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
  marker_array.markers.push_back(sphere_marker);

  marker_pub_->publish(marker_array);
}

void NavMarkerPublisher::start()
{
  RCLCPP_INFO(this->get_logger(), "NavMarkerPublisher starting to spin...");
  rclcpp::spin(this->shared_from_this());
}

}  // namespace io
