/**
 * @file ballistic_solver.cpp
 * @brief 弹道解算器实�?- 四阶龙格-库塔 (RK4) 算法
 */

#include "ballistic_solver.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace tools
{

// 17mm 小弹丸参�?(RM 官方数据)
constexpr double SMALL_BULLET_MASS = 0.0032;      // 3.2g
constexpr double SMALL_BULLET_DIAMETER = 0.017;   // 17mm
constexpr double SMALL_BULLET_CD = 0.47;          // 球形阻力系数

// 42mm 大弹丸参�?(RM 官方数据)
constexpr double BIG_BULLET_MASS = 0.044;         // 44g (高尔夫球)
constexpr double BIG_BULLET_DIAMETER = 0.042;     // 42mm
constexpr double BIG_BULLET_CD = 0.25;            // 高尔夫球阻力系数 (有凹�?

BallisticSolver::BallisticSolver(BulletType bullet_type)
{
  switch (bullet_type) {
    case BulletType::BIG_42MM:
      mass_ = BIG_BULLET_MASS;
      diameter_ = BIG_BULLET_DIAMETER;
      drag_coeff_ = BIG_BULLET_CD;
      break;
    case BulletType::SMALL_17MM:
    default:
      mass_ = SMALL_BULLET_MASS;
      diameter_ = SMALL_BULLET_DIAMETER;
      drag_coeff_ = SMALL_BULLET_CD;
      break;
  }
  update_k();
}

void BallisticSolver::set_bullet_params(double mass, double diameter, double drag_coeff)
{
  mass_ = mass;
  diameter_ = diameter;
  drag_coeff_ = drag_coeff;
  update_k();
}

void BallisticSolver::update_k()
{
  // k = 0.5 * rho * Cd * A / m
  // A = pi * r^2 = pi * (d/2)^2
  double area = M_PI * (diameter_ / 2) * (diameter_ / 2);
  k_ = 0.5 * rho_ * drag_coeff_ * area / mass_;
}

BallisticResult BallisticSolver::solve(double v0, double distance, double height,
                                        bool use_air_resistance) const
{
  if (use_air_resistance) {
    return solve_rk4(v0, distance, height);
  } else {
    return solve_simple(v0, distance, height);
  }
}

BallisticResult BallisticSolver::solve_simple(double v0, double distance, double height) const
{
  BallisticResult result;
  result.solved = false;
  result.iterations = 1;
  result.drop = 0;

  // 简单抛物线模型: h = d*tan(θ) - g*d²/(2*v0²*cos²(θ))
  // 整理: g*d²/(2*v0²) * (1+tan²(θ)) - d*tan(θ) + h = 0
  // �?t = tan(θ), a = g*d²/(2*v0²)
  // a*t² - d*t + (a + h) = 0

  double a = g_ * distance * distance / (2 * v0 * v0);
  double b = -distance;
  double c = a + height;
  double delta = b * b - 4 * a * c;

  if (delta < 0) {
    return result;
  }

  double tan_pitch_1 = (-b + std::sqrt(delta)) / (2 * a);
  double tan_pitch_2 = (-b - std::sqrt(delta)) / (2 * a);
  double pitch_1 = std::atan(tan_pitch_1);
  double pitch_2 = std::atan(tan_pitch_2);
  double t_1 = distance / (v0 * std::cos(pitch_1));
  double t_2 = distance / (v0 * std::cos(pitch_2));

  // 选择飞行时间较短的解 (低弹�?
  result.solved = true;
  result.pitch = (t_1 < t_2) ? pitch_1 : pitch_2;
  result.fly_time = (t_1 < t_2) ? t_1 : t_2;
  result.drop = 0;  // 简单模型不计算额外下坠

  return result;
}

BallisticResult BallisticSolver::solve_rk4(double v0, double distance, double height) const
{
  BallisticResult result;
  result.solved = false;
  result.iterations = 0;

  // 先用简单模型获取初始估�?
  auto simple_result = solve_simple(v0, distance, height);
  if (!simple_result.solved) {
    return result;
  }

  // 二分法搜索正确的发射�?
  double pitch_low = 0.0;
  double pitch_high = M_PI / 4;  // 最�?5�?
  double pitch_mid = simple_result.pitch;

  // 确保初始范围包含�?
  double y_low, y_high, t_low, t_high;
  if (!simulate_trajectory(v0, pitch_low, distance, y_low, t_low)) {
    y_low = -std::numeric_limits<double>::max();
  }
  if (!simulate_trajectory(v0, pitch_high, distance, y_high, t_high)) {
    y_high = std::numeric_limits<double>::max();
  }

  // 迭代求解
  for (int iter = 0; iter < max_iter_; ++iter) {
    result.iterations = iter + 1;

    double y_mid, t_mid;
    if (!simulate_trajectory(v0, pitch_mid, distance, y_mid, t_mid)) {
      // 无法到达目标距离，增大仰�?
      pitch_low = pitch_mid;
      pitch_mid = (pitch_low + pitch_high) / 2;
      continue;
    }

    double error = y_mid - height;

    // 检查收�?
    if (std::abs(error) < tol_) {
      result.solved = true;
      result.pitch = pitch_mid;
      result.fly_time = t_mid;
      
      // 计算相对于简单模型的额外下坠�?
      double simple_y = distance * std::tan(simple_result.pitch) - 
                        0.5 * g_ * simple_result.fly_time * simple_result.fly_time;
      result.drop = simple_y - y_mid;
      
      return result;
    }

    // 二分更新
    if (error > 0) {
      // 打高了，减小仰角
      pitch_high = pitch_mid;
    } else {
      // 打低了，增大仰角
      pitch_low = pitch_mid;
    }
    pitch_mid = (pitch_low + pitch_high) / 2;
  }

  // 未收敛，返回最后结�?
  double y_final, t_final;
  if (simulate_trajectory(v0, pitch_mid, distance, y_final, t_final)) {
    result.solved = true;
    result.pitch = pitch_mid;
    result.fly_time = t_final;
    result.drop = height - y_final;
  }

  return result;
}

bool BallisticSolver::simulate_trajectory(double v0, double pitch, double target_x,
                                           double& final_y, double& fly_time) const
{
  // 初始状�? [x, y, vx, vy]
  std::array<double, 4> state = {
    0.0,                      // x
    0.0,                      // y
    v0 * std::cos(pitch),     // vx
    v0 * std::sin(pitch)      // vy
  };

  double t = 0.0;
  
  while (t < max_time_) {
    // 检查是否到达目标水平距�?
    if (state[0] >= target_x) {
      // 线性插值获取精确�?
      auto prev_state = state;
      // 回退一�?
      double dt_back = (state[0] - target_x) / state[2];
      final_y = state[1] - state[3] * dt_back;
      fly_time = t - dt_back;
      return true;
    }

    // 检查是否落�?(y < -10m 认为无效)
    if (state[1] < -10.0) {
      return false;
    }

    // RK4 积分
    state = rk4_step(state, dt_);
    t += dt_;
  }

  return false;  // 超时
}

std::array<double, 4> BallisticSolver::rk4_step(const std::array<double, 4>& state, 
                                                  double dt) const
{
  // k1 = f(t, y)
  auto k1 = derivatives(state);

  // k2 = f(t + dt/2, y + dt/2 * k1)
  std::array<double, 4> state2;
  for (int i = 0; i < 4; ++i) {
    state2[i] = state[i] + 0.5 * dt * k1[i];
  }
  auto k2 = derivatives(state2);

  // k3 = f(t + dt/2, y + dt/2 * k2)
  std::array<double, 4> state3;
  for (int i = 0; i < 4; ++i) {
    state3[i] = state[i] + 0.5 * dt * k2[i];
  }
  auto k3 = derivatives(state3);

  // k4 = f(t + dt, y + dt * k3)
  std::array<double, 4> state4;
  for (int i = 0; i < 4; ++i) {
    state4[i] = state[i] + dt * k3[i];
  }
  auto k4 = derivatives(state4);

  // y_new = y + dt/6 * (k1 + 2*k2 + 2*k3 + k4)
  std::array<double, 4> new_state;
  for (int i = 0; i < 4; ++i) {
    new_state[i] = state[i] + dt / 6.0 * (k1[i] + 2*k2[i] + 2*k3[i] + k4[i]);
  }

  return new_state;
}

std::array<double, 4> BallisticSolver::derivatives(const std::array<double, 4>& state) const
{
  // state = [x, y, vx, vy]
  double vx = state[2];
  double vy = state[3];
  double v = std::sqrt(vx * vx + vy * vy);

  // 空气阻力: F_drag = -k * v * velocity
  // 加速度: a = F/m = -k * v * velocity / m
  // �?k 已经包含�?/m，所�?a = -k * v * velocity

  double ax = -k_ * v * vx;
  double ay = -g_ - k_ * v * vy;

  return {vx, vy, ax, ay};
}

}  // namespace tools
