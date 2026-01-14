/**
 * @file ballistic_solver.hpp
 * @brief 弹道解算�?- 支持空气阻力的四阶龙�?库塔 (RK4) 算法
 * 
 * 适用�?
 * - 步兵 17mm 小弹�?(可选空气阻�?
 * - 英雄 42mm 大弹�?(必须考虑空气阻力)
 */

#ifndef TOOLS__BALLISTIC_SOLVER_HPP
#define TOOLS__BALLISTIC_SOLVER_HPP

#include <cmath>
#include <functional>

namespace tools
{

/**
 * @brief 弹丸类型
 */
enum class BulletType {
  SMALL_17MM,  // 17mm 小弹�?(步兵/哨兵)
  BIG_42MM     // 42mm 大弹�?(英雄)
};

/**
 * @brief 弹道解算结果
 */
struct BallisticResult {
  bool solved;       // 是否求解成功
  double pitch;      // 发射仰角 (rad, 抬头为正)
  double fly_time;   // 飞行时间 (s)
  double drop;       // 弹道下坠�?(m)
  int iterations;    // 迭代次数
};

/**
 * @brief 弹道解算�?
 * 
 * 使用四阶龙格-库塔方法求解考虑空气阻力的弹道方�?
 * 
 * 运动方程:
 *   dvx/dt = -k * v * vx
 *   dvy/dt = -g - k * v * vy
 *   dx/dt = vx
 *   dy/dt = vy
 * 
 * 其中:
 *   k = 0.5 * rho * Cd * A / m  (阻力系数)
 *   v = sqrt(vx^2 + vy^2)       (速度大小)
 */
class BallisticSolver
{
public:
  /**
   * @brief 构造函�?
   * @param bullet_type 弹丸类型
   */
  explicit BallisticSolver(BulletType bullet_type = BulletType::SMALL_17MM);

  /**
   * @brief 设置弹丸参数 (自定�?
   * @param mass 弹丸质量 (kg)
   * @param diameter 弹丸直径 (m)
   * @param drag_coeff 阻力系数 Cd
   */
  void set_bullet_params(double mass, double diameter, double drag_coeff);

  /**
   * @brief 求解弹道
   * @param v0 初速度 (m/s)
   * @param distance 水平距离 (m)
   * @param height 目标高度�?(m, 向上为正)
   * @param use_air_resistance 是否考虑空气阻力
   * @return 弹道解算结果
   */
  BallisticResult solve(double v0, double distance, double height, 
                        bool use_air_resistance = true) const;

  /**
   * @brief 简单模型求�?(不考虑空气阻力)
   */
  BallisticResult solve_simple(double v0, double distance, double height) const;

  /**
   * @brief RK4 模型求解 (考虑空气阻力)
   */
  BallisticResult solve_rk4(double v0, double distance, double height) const;

  /**
   * @brief 计算给定仰角的弹道轨�?
   * @param v0 初速度
   * @param pitch 发射仰角 (rad)
   * @param target_x 目标水平距离
   * @param[out] final_y 到达目标水平距离时的高度
   * @param[out] fly_time 飞行时间
   * @return 是否成功到达目标距离
   */
  bool simulate_trajectory(double v0, double pitch, double target_x,
                           double& final_y, double& fly_time) const;

private:
  // 物理常数
  static constexpr double g_ = 9.7833;        // 重力加速度 (m/s^2)
  static constexpr double rho_ = 1.204;       // 空气密度 (kg/m^3) @ 20°C

  // 弹丸参数
  double mass_;        // 质量 (kg)
  double diameter_;    // 直径 (m)
  double drag_coeff_;  // 阻力系数 Cd
  double k_;           // 综合阻力系数 = 0.5 * rho * Cd * A / m

  // 求解参数
  static constexpr double dt_ = 0.0001;       // RK4 时间步长 (s)
  static constexpr double max_time_ = 3.0;    // 最大飞行时�?(s)
  static constexpr int max_iter_ = 50;        // 最大迭代次�?
  static constexpr double tol_ = 0.001;       // 收敛容差 (m)

  /**
   * @brief 计算综合阻力系数
   */
  void update_k();

  /**
   * @brief RK4 单步积分
   * @param state [x, y, vx, vy]
   * @param dt 时间步长
   * @return 新状�?
   */
  std::array<double, 4> rk4_step(const std::array<double, 4>& state, double dt) const;

  /**
   * @brief 状态导�?
   * @param state [x, y, vx, vy]
   * @return [vx, vy, ax, ay]
   */
  std::array<double, 4> derivatives(const std::array<double, 4>& state) const;
};

}  // namespace tools

#endif  // TOOLS__BALLISTIC_SOLVER_HPP
