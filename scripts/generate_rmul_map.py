#!/usr/bin/env python3
"""
RMUL 2026 场地地图生成器
根据官方场地尺寸生成 ROS2 Nav2 可用的占用栅格地图
"""

import numpy as np
from PIL import Image
import os

# RMUL 场地参数 (单位: 米)
# 参考 RoboMaster 官方规则手册
FIELD_LENGTH = 15.0  # 场地长度
FIELD_WIDTH = 8.0    # 场地宽度
RESOLUTION = 0.02    # 地图分辨率 (米/像素), 2cm精度

# 障碍物定义 (矩形: [x, y, width, height])
# 坐标系: 场地中心为原点
OBSTACLES = [
    # 外墙 (用边界表示)
    
    # 中央障碍物区域 (根据RMUL规则调整)
    # 中间的高地/障碍
    {"type": "rect", "x": -1.5, "y": -0.5, "w": 3.0, "h": 1.0},
    
    # 两侧的掩体
    {"type": "rect", "x": -5.0, "y": 2.5, "w": 1.0, "h": 1.0},
    {"type": "rect", "x": -5.0, "y": -3.5, "w": 1.0, "h": 1.0},
    {"type": "rect", "x": 4.0, "y": 2.5, "w": 1.0, "h": 1.0},
    {"type": "rect", "x": 4.0, "y": -3.5, "w": 1.0, "h": 1.0},
    
    # 基地区域障碍
    {"type": "rect", "x": -6.5, "y": -1.0, "w": 0.5, "h": 2.0},
    {"type": "rect", "x": 6.0, "y": -1.0, "w": 0.5, "h": 2.0},
]

# 关键点定义
WAYPOINTS = {
    "red_start": {"x": -6.0, "y": 0.0, "yaw": 0.0},      # 红方出生点
    "blue_start": {"x": 6.0, "y": 0.0, "yaw": 3.14},     # 蓝方出生点
    "center": {"x": 0.0, "y": 0.0, "yaw": 0.0},          # 场地中心
    "red_attack": {"x": 3.0, "y": 0.0, "yaw": 0.0},      # 红方进攻点
    "red_defense": {"x": -5.0, "y": 0.0, "yaw": 3.14},   # 红方防守点
    "blue_attack": {"x": -3.0, "y": 0.0, "yaw": 3.14},   # 蓝方进攻点
    "blue_defense": {"x": 5.0, "y": 0.0, "yaw": 0.0},    # 蓝方防守点
}


def world_to_pixel(x, y, origin_x, origin_y, resolution):
    """世界坐标转像素坐标"""
    px = int((x - origin_x) / resolution)
    py = int((y - origin_y) / resolution)
    return px, py


def generate_map():
    """生成占用栅格地图"""
    # 计算地图尺寸 (像素)
    # 留出1米边界
    margin = 1.0
    map_width = int((FIELD_LENGTH + 2 * margin) / RESOLUTION)
    map_height = int((FIELD_WIDTH + 2 * margin) / RESOLUTION)
    
    # 地图原点 (左下角在世界坐标系中的位置)
    origin_x = -FIELD_LENGTH / 2 - margin
    origin_y = -FIELD_WIDTH / 2 - margin
    
    # 创建地图 (255=可通行, 0=障碍物, 205=未知)
    # 初始化为可通行
    map_data = np.ones((map_height, map_width), dtype=np.uint8) * 255
    
    # 绘制外墙 (场地边界)
    wall_thickness = int(0.1 / RESOLUTION)  # 10cm墙厚
    
    # 上下墙
    for x in range(map_width):
        wx = origin_x + x * RESOLUTION
        if -FIELD_LENGTH/2 <= wx <= FIELD_LENGTH/2:
            # 下墙
            for t in range(wall_thickness):
                py = int(((-FIELD_WIDTH/2) - origin_y) / RESOLUTION) - t
                if 0 <= py < map_height:
                    map_data[py, x] = 0
            # 上墙
            for t in range(wall_thickness):
                py = int(((FIELD_WIDTH/2) - origin_y) / RESOLUTION) + t
                if 0 <= py < map_height:
                    map_data[py, x] = 0
    
    # 左右墙
    for y in range(map_height):
        wy = origin_y + y * RESOLUTION
        if -FIELD_WIDTH/2 <= wy <= FIELD_WIDTH/2:
            # 左墙
            for t in range(wall_thickness):
                px = int(((-FIELD_LENGTH/2) - origin_x) / RESOLUTION) - t
                if 0 <= px < map_width:
                    map_data[y, px] = 0
            # 右墙
            for t in range(wall_thickness):
                px = int(((FIELD_LENGTH/2) - origin_x) / RESOLUTION) + t
                if 0 <= px < map_width:
                    map_data[y, px] = 0
    
    # 绘制障碍物
    for obs in OBSTACLES:
        if obs["type"] == "rect":
            x1, y1 = world_to_pixel(obs["x"], obs["y"], origin_x, origin_y, RESOLUTION)
            x2, y2 = world_to_pixel(obs["x"] + obs["w"], obs["y"] + obs["h"], origin_x, origin_y, RESOLUTION)
            
            # 确保坐标在范围内
            x1 = max(0, min(x1, map_width - 1))
            x2 = max(0, min(x2, map_width - 1))
            y1 = max(0, min(y1, map_height - 1))
            y2 = max(0, min(y2, map_height - 1))
            
            # 填充障碍物
            map_data[y1:y2, x1:x2] = 0
    
    # 膨胀障碍物 (机器人半径约0.3m)
    robot_radius = 0.25
    inflate_pixels = int(robot_radius / RESOLUTION)
    
    # 简单膨胀
    inflated = map_data.copy()
    for y in range(map_height):
        for x in range(map_width):
            if map_data[y, x] == 0:
                for dy in range(-inflate_pixels, inflate_pixels + 1):
                    for dx in range(-inflate_pixels, inflate_pixels + 1):
                        ny, nx = y + dy, x + dx
                        if 0 <= ny < map_height and 0 <= nx < map_width:
                            if inflated[ny, nx] == 255:
                                inflated[ny, nx] = 200  # 膨胀区域用灰色
    
    return map_data, inflated, origin_x, origin_y, map_width, map_height


def save_map(map_data, filename, origin_x, origin_y):
    """保存地图文件"""
    script_dir = os.path.dirname(os.path.abspath(__file__))
    maps_dir = os.path.join(os.path.dirname(script_dir), 'maps')
    os.makedirs(maps_dir, exist_ok=True)
    
    # 保存 PGM 图像 (需要翻转Y轴，因为图像坐标系Y向下)
    img = Image.fromarray(np.flipud(map_data))
    pgm_path = os.path.join(maps_dir, f'{filename}.pgm')
    img.save(pgm_path)
    print(f'保存地图图像: {pgm_path}')
    
    # 保存 YAML 配置
    yaml_content = f"""# RMUL 2026 场地地图
# 自动生成，基于官方场地尺寸

image: {filename}.pgm
resolution: {RESOLUTION}
origin: [{origin_x}, {origin_y}, 0.0]
negate: 0
occupied_thresh: 0.65
free_thresh: 0.196
mode: trinary
"""
    yaml_path = os.path.join(maps_dir, f'{filename}.yaml')
    with open(yaml_path, 'w') as f:
        f.write(yaml_content)
    print(f'保存地图配置: {yaml_path}')
    
    return pgm_path, yaml_path


def save_waypoints():
    """保存航点配置"""
    script_dir = os.path.dirname(os.path.abspath(__file__))
    config_path = os.path.join(os.path.dirname(script_dir), 'configs', 'sentry_waypoints.yaml')
    
    # 假设使用红方
    content = f"""# ============================================================================
# RMUL 2026 哨兵导航配置
# 自动生成，基于场地尺寸
# ============================================================================

waypoints:
  # 初始位置 - 红方出生点
  initial:
    - name: "start"
      x: {WAYPOINTS['red_start']['x']}
      y: {WAYPOINTS['red_start']['y']}
      yaw: {WAYPOINTS['red_start']['yaw']}

  # 进攻点 - 向蓝方推进
  attack:
    - name: "attack"
      x: {WAYPOINTS['red_attack']['x']}
      y: {WAYPOINTS['red_attack']['y']}
      yaw: {WAYPOINTS['red_attack']['yaw']}

  # 防守点 - 回撤到己方区域
  defense:
    - name: "defense"
      x: {WAYPOINTS['red_defense']['x']}
      y: {WAYPOINTS['red_defense']['y']}
      yaw: {WAYPOINTS['red_defense']['yaw']}

# 触发条件
triggers:
  # 血量阈值：高于此值去进攻点，低于此值去防守点
  health_threshold: 200

# 所有可用航点参考
all_waypoints:
  red_start: {{x: {WAYPOINTS['red_start']['x']}, y: {WAYPOINTS['red_start']['y']}, yaw: {WAYPOINTS['red_start']['yaw']}}}
  blue_start: {{x: {WAYPOINTS['blue_start']['x']}, y: {WAYPOINTS['blue_start']['y']}, yaw: {WAYPOINTS['blue_start']['yaw']}}}
  center: {{x: {WAYPOINTS['center']['x']}, y: {WAYPOINTS['center']['y']}, yaw: {WAYPOINTS['center']['yaw']}}}
  red_attack: {{x: {WAYPOINTS['red_attack']['x']}, y: {WAYPOINTS['red_attack']['y']}, yaw: {WAYPOINTS['red_attack']['yaw']}}}
  red_defense: {{x: {WAYPOINTS['red_defense']['x']}, y: {WAYPOINTS['red_defense']['y']}, yaw: {WAYPOINTS['red_defense']['yaw']}}}
  blue_attack: {{x: {WAYPOINTS['blue_attack']['x']}, y: {WAYPOINTS['blue_attack']['y']}, yaw: {WAYPOINTS['blue_attack']['yaw']}}}
  blue_defense: {{x: {WAYPOINTS['blue_defense']['x']}, y: {WAYPOINTS['blue_defense']['y']}, yaw: {WAYPOINTS['blue_defense']['yaw']}}}
"""
    
    with open(config_path, 'w', encoding='utf-8') as f:
        f.write(content)
    print(f'保存航点配置: {config_path}')


def main():
    print('='*60)
    print('RMUL 2026 场地地图生成器')
    print('='*60)
    print(f'场地尺寸: {FIELD_LENGTH}m x {FIELD_WIDTH}m')
    print(f'地图分辨率: {RESOLUTION}m/pixel')
    print()
    
    # 生成地图
    map_data, inflated_map, origin_x, origin_y, w, h = generate_map()
    print(f'地图尺寸: {w} x {h} 像素')
    print(f'地图原点: ({origin_x}, {origin_y})')
    print()
    
    # 保存原始地图
    save_map(map_data, 'rmul2026', origin_x, origin_y)
    
    # 保存膨胀地图 (用于导航)
    save_map(inflated_map, 'rmul2026_inflated', origin_x, origin_y)
    
    # 保存航点
    save_waypoints()
    
    print()
    print('='*60)
    print('生成完成!')
    print('地图文件: maps/rmul2026.yaml, maps/rmul2026.pgm')
    print('膨胀地图: maps/rmul2026_inflated.yaml (推荐用于导航)')
    print('航点配置: configs/sentry_waypoints.yaml')
    print('='*60)


if __name__ == '__main__':
    main()
