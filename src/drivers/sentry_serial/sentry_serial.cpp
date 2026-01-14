/**
 * @file sentry_serial.cpp
 * @brief Sentry serial communication implementation
 */

#include "sentry_serial.hpp"

#include <fmt/core.h>
#include "utils/logger.hpp"
#include "utils/math_tools.hpp"
#include "utils/yaml.hpp"

namespace io
{

SentrySerial::SentrySerial(const std::string& config_path)
{
  auto yaml = tools::load(config_path);
  port_name_ = tools::read<std::string>(yaml, "com_port");

  tools::logger()->info("[SentrySerial] Opening port: {}", port_name_);

  try {
    serial_.setPort(port_name_);
    serial_.setBaudrate(115200);
    auto timeout = serial::Timeout::simpleTimeout(100);
    serial_.setTimeout(timeout);
    serial_.open();
    connected_ = true;
    tools::logger()->info("[SentrySerial] Port opened successfully");
  } catch (const std::exception& e) {
    tools::logger()->error("[SentrySerial] Failed to open serial: {}", e.what());
    connected_ = false;
  }

  if (connected_) {
    thread_ = std::thread(&SentrySerial::read_thread, this);
  }
}

SentrySerial::~SentrySerial()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  if (serial_.isOpen()) serial_.close();
}

SentryMode SentrySerial::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

SentryState SentrySerial::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string SentrySerial::mode_str(SentryMode mode) const
{
  switch (mode) {
    case SentryMode::IDLE: return "IDLE";
    case SentryMode::AUTO_AIM: return "AUTO_AIM";
    case SentryMode::SMALL_BUFF: return "SMALL_BUFF";
    case SentryMode::BIG_BUFF: return "BIG_BUFF";
    default: return "UNKNOWN";
  }
}

Eigen::Quaterniond SentrySerial::q(std::chrono::steady_clock::time_point t)
{
  if (queue_.empty()) {
    return latest_q_;
  }
  
  while (true) {
    auto [q_a, t_a] = queue_.pop();
    if (queue_.empty()) return q_a;
    
    auto [q_b, t_b] = queue_.front();
    auto t_ab = tools::delta_time(t_a, t_b);
    auto t_ac = tools::delta_time(t_a, t);
    
    if (t_ab <= 0) return q_a;
    
    auto k = t_ac / t_ab;
    k = std::clamp(k, 0.0, 1.0);
    
    Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();
    if (t < t_a) return q_c;
    if (!(t_a < t && t <= t_b)) continue;
    return q_c;
  }
}

Eigen::Quaterniond SentrySerial::latest_q() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return latest_q_;
}

SentryToVisionPacket SentrySerial::last_rx_packet() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return rx_data_;
}

void SentrySerial::send(bool control, bool fire,
                        float yaw, float yaw_vel, float yaw_acc,
                        float pitch, float pitch_vel, float pitch_acc,
                        float nav_x, float nav_y, float nav_w)
{
  if (!connected_ || !serial_.isOpen()) return;

  tx_data_.head[0] = FRAME_HEAD[0];
  tx_data_.head[1] = FRAME_HEAD[1];
  tx_data_.mode = control ? (fire ? 2 : 1) : 0;
  tx_data_.yaw = yaw;
  tx_data_.yaw_vel = yaw_vel;
  tx_data_.yaw_acc = yaw_acc;
  tx_data_.pitch = pitch;
  tx_data_.pitch_vel = pitch_vel;
  tx_data_.pitch_acc = pitch_acc;
  tx_data_.nav_x = nav_x;
  tx_data_.nav_y = nav_y;
  tx_data_.nav_w = nav_w;
  tx_data_.tail[0] = FRAME_TAIL[0];
  tx_data_.tail[1] = FRAME_TAIL[1];

  try {
    serial_.write(reinterpret_cast<uint8_t*>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception& e) {
    tools::logger()->warn("[SentrySerial] Send failed: {}", e.what());
  }
}

bool SentrySerial::read_bytes(uint8_t* buffer, size_t size)
{
  try {
    return serial_.read(buffer, size) == size;
  } catch (const std::exception& e) {
    return false;
  }
}

void SentrySerial::print_rx_packet(const SentryToVisionPacket& pkt)
{
  const char* game_str = pkt.game_state == 0 ? "GAME_END" : "GAME_START";
  
  tools::logger()->info("=== Sentry RX Packet ===");
  tools::logger()->info("  Mode: {} ({})", pkt.mode, mode_str(static_cast<SentryMode>(pkt.mode)));
  tools::logger()->info("  Game State: {} ({})", pkt.game_state, game_str);
  tools::logger()->info("  Quaternion: w={:.4f} x={:.4f} y={:.4f} z={:.4f}", 
                        pkt.q[0], pkt.q[1], pkt.q[2], pkt.q[3]);
  tools::logger()->info("  Yaw: {:.3f} rad ({:.2f} deg), vel={:.3f} rad/s",
                        pkt.yaw, pkt.yaw * 57.3, pkt.yaw_vel);
  tools::logger()->info("  Pitch: {:.3f} rad ({:.2f} deg), vel={:.3f} rad/s",
                        pkt.pitch, pkt.pitch * 57.3, pkt.pitch_vel);
  tools::logger()->info("  Bullet: speed={:.1f} m/s, count={}", 
                        pkt.bullet_speed, pkt.bullet_count);
  tools::logger()->info("  Health: {}", pkt.health);
}

void SentrySerial::read_thread()
{
  tools::logger()->info("[SentrySerial] Read thread started");
  
  constexpr size_t PACKET_SIZE = sizeof(SentryToVisionPacket);
  uint8_t buffer[PACKET_SIZE];
  int error_count = 0;
  int rx_count = 0;

  while (!quit_) {
    if (error_count > 1000) {
      error_count = 0;
      tools::logger()->warn("[SentrySerial] Too many errors, reconnecting...");
      reconnect();
      continue;
    }

    // Read one byte at a time looking for frame header
    uint8_t byte;
    if (!read_bytes(&byte, 1)) {
      error_count++;
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }

    // Look for first header byte 'S' (0x53)
    if (byte != FRAME_HEAD[0]) continue;

    // Read second header byte
    if (!read_bytes(&byte, 1)) {
      error_count++;
      continue;
    }

    // Check for 'P' (0x50)
    if (byte != FRAME_HEAD[1]) continue;

    auto timestamp = std::chrono::steady_clock::now();

    // Read rest of packet
    buffer[0] = FRAME_HEAD[0];
    buffer[1] = FRAME_HEAD[1];
    
    if (!read_bytes(buffer + 2, PACKET_SIZE - 2)) {
      error_count++;
      continue;
    }

    // Verify frame tail (BB 66)
    SentryToVisionPacket* pkt = reinterpret_cast<SentryToVisionPacket*>(buffer);
    if (pkt->tail[0] != FRAME_TAIL[0] || pkt->tail[1] != FRAME_TAIL[1]) {
      tools::logger()->debug("[SentrySerial] Invalid frame tail: {:02X} {:02X}", 
                             pkt->tail[0], pkt->tail[1]);
      error_count++;
      continue;
    }

    // Valid packet received
    error_count = 0;
    rx_count++;

    // Update quaternion queue
    Eigen::Quaterniond q(pkt->q[0], pkt->q[1], pkt->q[2], pkt->q[3]);
    queue_.push({q, timestamp});

    // Update state
    {
      std::lock_guard<std::mutex> lock(mutex_);
      rx_data_ = *pkt;
      latest_q_ = q;
      
      state_.yaw = pkt->yaw;
      state_.yaw_vel = pkt->yaw_vel;
      state_.pitch = pkt->pitch;
      state_.pitch_vel = pkt->pitch_vel;
      state_.bullet_speed = pkt->bullet_speed;
      state_.bullet_count = pkt->bullet_count;
      state_.health = pkt->health;
      state_.game_state = pkt->game_state;

      switch (pkt->mode) {
        case 0: mode_ = SentryMode::IDLE; break;
        case 1: mode_ = SentryMode::AUTO_AIM; break;
        case 2: mode_ = SentryMode::SMALL_BUFF; break;
        case 3: mode_ = SentryMode::BIG_BUFF; break;
        default: 
          mode_ = SentryMode::IDLE;
          tools::logger()->warn("[SentrySerial] Invalid mode: {}", pkt->mode);
          break;
      }
    }

    // Print every 30 packets (about 1 second at 30Hz)
    if (rx_count % 30 == 1) {
      print_rx_packet(*pkt);
    }
  }

  tools::logger()->info("[SentrySerial] Read thread stopped");
}

void SentrySerial::reconnect()
{
  connected_ = false;
  
  for (int i = 0; i < 10 && !quit_; ++i) {
    tools::logger()->warn("[SentrySerial] Reconnect attempt {}/10...", i + 1);
    
    try {
      if (serial_.isOpen()) serial_.close();
      std::this_thread::sleep_for(std::chrono::seconds(1));
      serial_.open();
      connected_ = true;
      queue_.clear();
      tools::logger()->info("[SentrySerial] Reconnected successfully");
      return;
    } catch (const std::exception& e) {
      tools::logger()->warn("[SentrySerial] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

}  // namespace io
