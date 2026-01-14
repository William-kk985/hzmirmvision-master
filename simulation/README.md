# 哨兵导航模拟器

用于在没有真实硬件的情况下测试导航系统。

## 特性

- **高速移动**: 最大 3m/s (真实哨兵速度)
- **MID360 激光**: 10Hz 扫描频率，360度覆盖
- **动态障碍物**: 4个移动的敌方机器人
- **AMCL 定位**: 自动全局重定位
- **Nav2 导航**: 完整路径规划和避障

## 使用方法

```bash
# 方式1: 通过 run.sh
./run.sh sentry-nav-sim

# 方式2: 直接运行
cd simulation
./start_sim.sh
```

## 文件说明

| 文件 | 说明 |
|------|------|
| `robot_simulator.py` | 机器人模拟器 (激光、里程计、动态障碍物) |
| `nav2_sim_params.yaml` | Nav2 高速参数配置 |
| `start_sim.sh` | 启动脚本 |

## 参数调整

### 机器人速度
编辑 `nav2_sim_params.yaml`:
```yaml
max_vel_x: 3.0      # 最大线速度
max_vel_theta: 4.0  # 最大角速度
acc_lim_x: 4.0      # 线加速度
```

### 动态障碍物
编辑 `robot_simulator.py` 中的 `init_dynamic_obstacles()`:
```python
obstacle_configs = [
    (x, y, radius, vx, vy),  # 位置、半径、速度
    ...
]
```

## 与真实系统的区别

| 项目 | 模拟 | 真实 |
|------|------|------|
| 激光来源 | 地图射线追踪 | MID360 雷达 |
| 里程计 | 模拟积分 | FAST-LIO2 |
| 动态障碍 | 预设轨迹 | 视觉检测 |
| 定位 | AMCL | FAST-LIO2 + AMCL |
