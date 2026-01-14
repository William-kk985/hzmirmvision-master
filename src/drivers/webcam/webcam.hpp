#ifndef IO__WEBCAM_HPP
#define IO__WEBCAM_HPP

#include <chrono>
#include <opencv2/opencv.hpp>

#include "drivers/camera.hpp"

namespace io
{
/**
 * @brief 简单的网络摄像�?笔记本摄像头封装
 * 用于调试，使�?cv::VideoCapture(0)
 */
class Webcam : public CameraBase
{
public:
  Webcam(int device_id = 0);
  ~Webcam();
  
  void read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp) override;

private:
  cv::VideoCapture cap_;
  int device_id_;
  bool is_video_file_ = false;
  cv::Mat last_frame_;
};

}  // namespace io

#endif  // IO__WEBCAM_HPP
