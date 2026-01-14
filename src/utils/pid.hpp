#ifndef TOOLS__PID_HPP
#define TOOLS__PID_HPP

namespace tools
{
class PID
{
public:
  // dt: 控制周期, 单位: s
  // kp: P项系�?
  // ki: I项系�?
  // kd: D项系�?
  // max_out: PID最大输出�?
  // max_iout I项最大输出�?
  PID(float dt, float kp, float ki, float kd, float max_out, float max_iout, bool angular = false);

  float pout = 0.0f;  // P项输�? 用于调试
  float iout = 0.0f;  // I项输�? 用于调试
  float dout = 0.0f;  // D项输�? 用于调试

  // 计算PID输出�?
  // set: 目标�?
  // fdb: 反馈�?feedback)
  float calc(float set, float fdb);

private:
  const float dt_;
  const float kp_, ki_, kd_;
  const float max_out_, max_iout_;
  const bool angular_;

  float last_fdb_ = 0.0f;  // 上次反馈�?
};

}  // namespace tools

#endif  // TOOLS__PID_HPP
