#include "img_tools.hpp"

namespace tools
{
void draw_point(cv::Mat & img, const cv::Point & point, const cv::Scalar & color, int radius)
{
  cv::circle(img, point, radius, color, -1);
}

void draw_points(
  cv::Mat & img, const std::vector<cv::Point> & points, const cv::Scalar & color, int thickness)
{
  std::vector<std::vector<cv::Point>> contours = {points};
  cv::drawContours(img, contours, -1, color, thickness);
}

void draw_points(
  cv::Mat & img, const std::vector<cv::Point2f> & points, const cv::Scalar & color, int thickness)
{
  std::vector<cv::Point> int_points(points.begin(), points.end());
  draw_points(img, int_points, color, thickness);
}

void draw_text(
  cv::Mat & img, const std::string & text, const cv::Point & point, const cv::Scalar & color,
  double font_scale, int thickness)
{
  cv::putText(img, text, point, cv::FONT_HERSHEY_SIMPLEX, font_scale, color, thickness);
}

void draw_aim_point(
  cv::Mat & img, const cv::Point & center, const cv::Scalar & color, int radius, int thickness)
{
  // 绘制外圈
  cv::circle(img, center, radius, color, thickness);
  // 绘制内圈（实心小圆）
  cv::circle(img, center, radius / 3, color, -1);
  // 绘制十字准星
  int cross_len = radius + 10;
  cv::line(img, cv::Point(center.x - cross_len, center.y), 
           cv::Point(center.x + cross_len, center.y), color, thickness);
  cv::line(img, cv::Point(center.x, center.y - cross_len), 
           cv::Point(center.x, center.y + cross_len), color, thickness);
}

void draw_aim_point(
  cv::Mat & img, const std::vector<cv::Point2f> & armor_points, const cv::Scalar & color,
  int radius, int thickness)
{
  if (armor_points.size() < 4) return;
  
  // 计算装甲板中心点
  cv::Point2f center(0, 0);
  for (const auto & pt : armor_points) {
    center += pt;
  }
  center.x /= armor_points.size();
  center.y /= armor_points.size();
  
  draw_aim_point(img, cv::Point(center.x, center.y), color, radius, thickness);
}

}  // namespace tools
