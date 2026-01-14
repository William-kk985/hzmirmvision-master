#ifndef TOOLS__IMG_TOOLS_HPP
#define TOOLS__IMG_TOOLS_HPP

#include <opencv2/opencv.hpp>
#include <string>
#include <vector>

namespace tools
{
void draw_point(
  cv::Mat & img, const cv::Point & point, const cv::Scalar & color = {0, 0, 255}, int radius = 3);

void draw_points(
  cv::Mat & img, const std::vector<cv::Point> & points, const cv::Scalar & color = {0, 0, 255},
  int thickness = 2);

void draw_points(
  cv::Mat & img, const std::vector<cv::Point2f> & points, const cv::Scalar & color = {0, 0, 255},
  int thickness = 2);

void draw_text(
  cv::Mat & img, const std::string & text, const cv::Point & point,
  const cv::Scalar & color = {0, 255, 255}, double font_scale = 1.0, int thickness = 2);

// 绘制击打点（十字准星 + 圆圈）
void draw_aim_point(
  cv::Mat & img, const cv::Point & center, const cv::Scalar & color = {0, 0, 255},
  int radius = 15, int thickness = 4);

// 绘制击打点（从装甲板四个角点计算中心）
void draw_aim_point(
  cv::Mat & img, const std::vector<cv::Point2f> & armor_points, const cv::Scalar & color = {0, 0, 255},
  int radius = 15, int thickness = 4);

}  // namespace tools

#endif  // TOOLS__IMG_TOOLS_HPP
