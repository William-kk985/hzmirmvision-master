/**
 * @file sentry_serial.hpp
 * @brief Sentry serial communication with fixed frame tail (BB 66)
 */

#ifndef IO__SENTRY_SERIAL_HPP
#define IO__SENTRY_SERIAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <mutex>
#include <string>
#include <thread>

#include "serial/serial.h"
#include "utils/thread_safe_queue.hpp"

namespace io
{

// Frame header: "SP" (0x53 0x50)
// Frame tail: 0xBB 0x66
constexpr uint8_t FRAME_HEAD[2] = {0x53, 0x50};  // "SP"
constexpr uint8_t FRAME_TAIL[2] = {0xBB, 0x66};

// Sentry -> Vision packet (receive)
struct __attribute__((packed)) SentryToVisionPacket
{
  uint8_t head[2] = {0x53, 0x50};  // "SP"
  uint8_t mode;                    // 0: idle, 1: auto_aim, 2: small_buff, 3: big_buff
  float q[4];                      // quaternion wxyz
  float yaw;                       // rad
  float yaw_vel;                   // rad/s
  float pitch;                     // rad
  float pitch_vel;                 // rad/s
  float bullet_speed;              // m/s
  uint16_t bullet_count;           // bullet counter
  uint16_t health;                 // robot health (HP)
  uint8_t game_state;              // 0: game_end, 1: game_start
  uint8_t tail[2] = {0xBB, 0x66};  // frame tail
};

// Vision -> Sentry packet (send)
struct __attribute__((packed)) VisionToSentryPacket
{
  uint8_t head[2] = {0x53, 0x50};  // "SP"
  uint8_t mode;                    // 0: no control, 1: control no fire, 2: control and fire
  float yaw;                       // rad
  float yaw_vel;                   // rad/s
  float yaw_acc;                   // rad/s^2
  float pitch;                     // rad
  float pitch_vel;                 // rad/s
  float pitch_acc;                 // rad/s^2
  float nav_x;                     // navigation x (m)
  float nav_y;                     // navigation y (m)
  float nav_w;                     // navigation yaw (rad)
  uint8_t tail[2] = {0xBB, 0x66};  // frame tail (no CRC)
};

enum class SentryMode
{
  IDLE,        // idle
  AUTO_AIM,    // auto aim
  SMALL_BUFF,  // small buff
  BIG_BUFF     // big buff
};

struct SentryState
{
  float yaw = 0;
  float yaw_vel = 0;
  float pitch = 0;
  float pitch_vel = 0;
  float bullet_speed = 27.0f;
  uint16_t bullet_count = 0;
  uint16_t health = 0;
  uint8_t game_state = 0;  // 0: game_end, 1: game_start
};

class SentrySerial
{
public:
  SentrySerial(const std::string& config_path);
  ~SentrySerial();

  // Get current mode
  SentryMode mode() const;
  
  // Get current state
  SentryState state() const;
  
  // Get mode string
  std::string mode_str(SentryMode mode) const;
  
  // Get quaternion at timestamp (interpolated)
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);
  
  // Get latest quaternion
  Eigen::Quaterniond latest_q() const;

  // Send control command
  void send(bool control, bool fire, 
            float yaw, float yaw_vel, float yaw_acc,
            float pitch, float pitch_vel, float pitch_acc,
            float nav_x = 0, float nav_y = 0, float nav_w = 0);

  // Check if connected
  bool is_connected() const { return connected_; }
  
  // Get last received packet for debugging
  SentryToVisionPacket last_rx_packet() const;

private:
  serial::Serial serial_;
  std::string port_name_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  std::atomic<bool> connected_ = false;
  mutable std::mutex mutex_;

  SentryToVisionPacket rx_data_;
  VisionToSentryPacket tx_data_;

  SentryMode mode_ = SentryMode::IDLE;
  SentryState state_;
  Eigen::Quaterniond latest_q_ = Eigen::Quaterniond::Identity();
  
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>>
    queue_{1000};

  bool read_bytes(uint8_t* buffer, size_t size);
  void read_thread();
  void reconnect();
  void print_rx_packet(const SentryToVisionPacket& pkt);
};

}  // namespace io

#endif  // IO__SENTRY_SERIAL_HPP
