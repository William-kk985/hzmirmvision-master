#include "webcam.hpp"

#include "utils/logger.hpp"
#include <thread>

namespace io
{
Webcam::Webcam(int device_id) : device_id_(device_id)
{
  // 尝试打开本地摄像�?
  cap_.open(device_id_, cv::CAP_V4L2);
  if (!cap_.isOpened()) {
    cap_.open(device_id_);
  }
  
  if (cap_.isOpened()) {
    tools::logger()->info("[Webcam] 打开摄像�?{}", device_id_);
    
    // 设置参数
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    cap_.set(cv::CAP_PROP_BUFFERSIZE, 1);
    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
    
    // 预热
    cv::Mat dummy;
    for (int i = 0; i < 5; i++) {
      cap_.read(dummy);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    
    tools::logger()->info("[Webcam] 分辨�? {}x{}", 
      (int)cap_.get(cv::CAP_PROP_FRAME_WIDTH),
      (int)cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
    return;
  }
  
  // 回退到示例视�?
  tools::logger()->warn("[Webcam] 无法打开摄像�?{}, 使用示例视频", device_id_);
  cap_.open("assets/demo/demo.avi");
  if (cap_.isOpened()) {
    tools::logger()->info("[Webcam] 使用: assets/demo/demo.avi");
    is_video_file_ = true;
    return;
  }
  
  throw std::runtime_error("无法打开摄像头或视频!");
}

Webcam::~Webcam()
{
  if (cap_.isOpened()) {
    cap_.release();
  }
}

void Webcam::read(cv::Mat & img, std::chrono::steady_clock::time_point & timestamp)
{
  if (cap_.read(img) && !img.empty()) {
    timestamp = std::chrono::steady_clock::now();
    last_frame_ = img.clone();
    return;
  }
  
  if (!last_frame_.empty()) {
    img = last_frame_.clone();
    timestamp = std::chrono::steady_clock::now();
  }
}

}  // namespace io
