# HZMIR Vision System

<p align="center">
  <b>沈阳工业大学 · 赫兹矩阵战队 · RoboMaster 2025 视觉系统</b>
</p>

## 📖 简介

HZMIR Vision System 是一套完整的 RoboMaster 机器人视觉解决方案，支持步兵、英雄、哨兵等多种机器人类型。系统采用模块化设计，集成了装甲板检测、目标跟踪、弹道解算、自动瞄准等核心功能，并为哨兵机器人提供了基于 ROS2 的自主导航能力。

## ✨ 特性

- 🎯 **自动瞄准**: 基于传统视觉+深度学习的装甲板检测与识别
- 🔮 **目标预测**: 扩展卡尔曼滤波 (EKF) 实现目标状态估计与预测
- 🚀 **弹道解算**: 支持空气阻力模型的 RK4 弹道解算器
- 🤖 **哨兵导航**: 基于 FAST-LIO + Nav2 的自主导航系统
- 📷 **多相机支持**: 海康威视、迈德威视、USB 摄像头
- ⚡ **高性能推理**: OpenVINO 加速的 YOLO 目标检测

## 🏗️ 系统架构

```
┌─────────────────────────────────────────────────────────────────┐
│                        HZMIR Vision System                       │
├─────────────────────────────────────────────────────────────────┤
│  ┌─────────┐  ┌─────────┐  ┌─────────┐  ┌─────────┐            │
│  │ Camera  │→ │Detector │→ │ Tracker │→ │  Aimer  │→ Command   │
│  └─────────┘  └─────────┘  └─────────┘  └─────────┘            │
│       ↓            ↓            ↓            ↓                  │
│  ┌─────────┐  ┌─────────┐  ┌─────────┐  ┌─────────┐            │
│  │HikRobot │  │  YOLO   │  │   EKF   │  │Ballistic│            │
│  │MindVis  │  │Classifier│ │ Filter  │  │ Solver  │            │
│  │ Webcam  │  └─────────┘  └─────────┘  └─────────┘            │
│  └─────────┘                                                    │
├─────────────────────────────────────────────────────────────────┤
│  Sentry Navigation (ROS2)                                       │
│  ┌─────────┐  ┌─────────┐  ┌─────────┐  ┌─────────┐            │
│  │ Livox   │→ │FAST-LIO │→ │  Nav2   │→ │ Sentry  │            │
│  │ MID360  │  │  SLAM   │  │ Planner │  │  Nav    │            │
│  └─────────┘  └─────────┘  └─────────┘  └─────────┘            │
└─────────────────────────────────────────────────────────────────┘
```

## 📁 项目结构

```
hzmir_vision/
├── src/
│   ├── apps/           # 主程序入口
│   │   ├── infantry.cpp    # 步兵/通用主程序
│   │   ├── sentry.cpp      # 哨兵主程序
│   │   └── uav.cpp         # 无人机主程序
│   ├── core/           # 核心算法
│   │   ├── detector.*      # 装甲板检测器
│   │   ├── tracker.*       # 目标跟踪器 (EKF)
│   │   ├── aimer.*         # 自动瞄准
│   │   ├── solver.*        # PnP 解算
│   │   ├── shooter.*       # 射击决策
│   │   └── yolo.*          # YOLO 检测器
│   ├── drivers/        # 硬件驱动
│   │   ├── hikrobot/       # 海康威视相机
│   │   ├── mindvision/     # 迈德威视相机
│   │   ├── serial/         # 串口通信
│   │   └── ros2/           # ROS2 接口
│   ├── perception/     # 感知模块
│   ├── utils/          # 工具库
│   │   ├── ballistic_solver.*  # 弹道解算
│   │   ├── extended_kalman_filter.*  # EKF
│   │   └── math_tools.*    # 数学工具
│   ├── calibration/    # 标定工具
│   └── tests/          # 测试程序
├── configs/            # 配置文件
├── assets/             # 模型文件
├── maps/               # 地图文件
├── scripts/            # 脚本工具
├── simulation/         # 仿真环境
├── ros2_ws/            # ROS2 工作空间
└── docs/               # 文档
```

## 🚀 快速开始

### 环境要求

- Ubuntu 22.04 LTS
- OpenCV 4.x
- OpenVINO 2024
- ROS2 Humble (哨兵模式)
- Livox SDK2 (哨兵模式)

### 安装

```bash
# 1. 克隆仓库
git clone https://gitee.com/your-repo/hzmir_vision.git
cd hzmir_vision

# 2. 安装依赖
./build.sh install

# 3. (可选) 安装海康相机驱动
./scripts/install_hikrobot_mvs.sh

# 4. (可选) 安装 ROS2 和导航依赖 (哨兵模式)
./scripts/install_all.sh
```

### 编译

```bash
# 编译主程序
./build.sh

# 清理编译
./build.sh clean
```

### 运行

```bash
# 1. 修改配置文件
vim config.yaml

# 2. 运行
./run.sh
```

## ⚙️ 配置说明

编辑 `config.yaml` 配置系统参数：

```yaml
# 运行模式
run_mode: 5          # 1-演示 2-仿真 3-步兵 4-英雄 5-哨兵 6-建图

# 比赛配置
our_color: blue      # 我方颜色: red | blue
bullet_speed: 27.0   # 弹速 (m/s)

# 硬件配置
camera_type: hikrobot  # 相机类型: hikrobot | mindvision | webcam
serial_port: /dev/ttyACM0
enable_serial: true    # 串口开关

# 相机参数
exposure_ms: 15        # 曝光时间
gain: 16               # 增益

# 推理设备
device: CPU            # CPU | GPU
```

## 🎮 运行模式

| 模式 | 说明 | 依赖 |
|:----:|------|------|
| 1 | 演示视频 | 无 |
| 2 | 哨兵导航仿真 | ROS2 |
| 3 | 步兵比赛模式 | 相机 + 串口 |
| 4 | 英雄比赛模式 | 相机 + 串口 |
| 5 | 哨兵比赛模式 | ROS2 + 雷达 + 相机 |
| 6 | 哨兵建图模式 | ROS2 + 雷达 |

## 🔧 核心模块

### 装甲板检测 (Detector)

采用传统视觉方法检测灯条，结合 CNN 分类器识别装甲板数字：

1. 颜色分割提取灯条
2. 几何约束筛选灯条对
3. PCA 角点优化
4. CNN 数字分类

### 目标跟踪 (Tracker)

基于扩展卡尔曼滤波的目标状态估计：

- 状态向量: `[x, y, z, vx, vy, vz, yaw, vyaw, r]`
- 支持装甲板切换检测
- 自适应噪声调整

### 弹道解算 (Ballistic Solver)

支持两种弹道模型：

- **理想模型**: 不考虑空气阻力
- **空气阻力模型**: RK4 数值积分，考虑空气阻力

### 哨兵导航

基于 ROS2 的自主导航系统：

- **SLAM**: FAST-LIO (Livox MID360)
- **定位**: AMCL
- **规划**: Nav2 (DWB Controller)
- **决策**: 基于血量的巡逻/撤退策略

## 📡 通信协议

详见 [通信协议文档](docs/通信协议.md)

### 发送帧格式 (视觉 → 电控)

| 字段 | 长度 | 说明 |
|------|------|------|
| Header | 2 | 0xAA 0x55 |
| Yaw | 4 | float, 弧度 |
| Pitch | 4 | float, 弧度 |
| Distance | 4 | float, 米 |
| Fire | 1 | 0/1 |
| Tail | 2 | 0xBB 0x66 |

## 🛠️ 标定工具

```bash
# 编译标定程序
cmake -B build -DBUILD_CALIBRATION=ON
make -C build

# 采集标定图像
./build/capture

# 相机内参标定
./build/calibrate_camera

# 手眼标定
./build/calibrate_handeye
```

## 📚 文档

- [环境配置](docs/环境配置.md) - 详细的环境安装指南
- [通信协议](docs/通信协议.md) - 视觉与电控通信协议
- [哨兵导航](docs/哨兵导航.md) - 哨兵导航系统说明
- [代码分析报告](docs/代码分析报告.md) - 代码架构分析

## 🤝 贡献

欢迎提交 Issue 和 Pull Request！

## 📄 许可证

本项目采用 MIT 许可证，详见 [LICENSE](LICENSE) 文件。

## 🙏 致谢

- [FAST-LIO](https://github.com/hku-mars/FAST_LIO) - 高性能 LiDAR-IMU 里程计
- [Nav2](https://navigation.ros.org/) - ROS2 导航框架
- [OpenVINO](https://docs.openvino.ai/) - Intel 推理引擎
- [FYT2024_vision](https://github.com/CSU-FYT-Vision/FYT2024_vision) - 参考了 PCA 角点优化方法

---

<p align="center">
  <b>沈阳工业大学 赫兹矩阵战队</b><br>
  RoboMaster 2025
</p>
