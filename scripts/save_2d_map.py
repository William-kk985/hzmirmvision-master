#!/usr/bin/env python3
"""
从 FAST-LIO 的 3D 点云生成 2D 占用栅格地图
用于 Nav2 导航

改进版：
- 更大的地图范围
- 更好的空闲空间标记
- 实时显示建图进度
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import struct
import yaml
from PIL import Image
import os
import signal
import sys


class MapGenerator(Node):
    def __init__(self, output_path='map'):
        super().__init__('map_generator')
        
        self.output_path = output_path
        
        # 地图参数 - 更大范围
        self.resolution = 0.05  # 5cm per pixel
        self.map_size = 40.0    # 40m x 40m
        self.origin_x = -self.map_size / 2
        self.origin_y = -self.map_size / 2
        
        # 高度过滤 - 只保留障碍物高度
        self.min_height = -0.1  # 地面以上
        self.max_height = 1.5   # 1.5m 以下
        
        # 计算地图尺寸
        self.width = int(self.map_size / self.resolution)
        self.height = int(self.map_size / self.resolution)
        
        # 初始化地图 - 使用计数器
        self.hit_count = np.zeros((self.height, self.width), dtype=np.int32)
        self.miss_count = np.zeros((self.height, self.width), dtype=np.int32)
        
        # 机器人位置
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_positions = []  # 记录轨迹
        
        # 订阅点云 - 使用 camera_init 坐标系的点云
        self.pc_sub = self.create_subscription(
            PointCloud2,
            '/cloud_registered',  # camera_init 坐标系
            self.pointcloud_callback,
            10
        )
        
        # 订阅里程计
        self.odom_sub = self.create_subscription(
            Odometry,
            '/Odometry',
            self.odom_callback,
            10
        )
        
        # 发布地图
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 10)
        
        # 定时发布和显示状态
        self.timer = self.create_timer(1.0, self.publish_map)
        self.status_timer = self.create_timer(3.0, self.print_status)
        
        # 统计
        self.pc_count = 0
        self.total_points = 0
        
        # 信号处理
        self.save_requested = False
        signal.signal(signal.SIGINT, self.signal_handler)
        
        self.get_logger().info(f'=== Map Generator Started ===')
        self.get_logger().info(f'Map size: {self.width}x{self.height} ({self.map_size}m x {self.map_size}m)')
        self.get_logger().info(f'Resolution: {self.resolution}m')
        self.get_logger().info(f'Height filter: {self.min_height}m ~ {self.max_height}m')
        self.get_logger().info(f'Output: {self.output_path}')
        self.get_logger().info(f'Press Ctrl+C to save and exit')
    
    def signal_handler(self, sig, frame):
        self.get_logger().info('Saving map...')
        self.save_map(self.output_path)
        self.save_requested = True
        rclpy.shutdown()
    
    def print_status(self):
        occupied = np.sum(self.hit_count > 3)
        free = np.sum(self.miss_count > 5)
        total = self.width * self.height
        coverage = (occupied + free) / total * 100
        
        self.get_logger().info(
            f'Status: frames={self.pc_count}, points={self.total_points}, '
            f'occupied={occupied}, free={free}, coverage={coverage:.1f}%'
        )
    
    def odom_callback(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        
        # 记录轨迹（每隔一段距离）
        if len(self.robot_positions) == 0:
            self.robot_positions.append((self.robot_x, self.robot_y))
        else:
            last = self.robot_positions[-1]
            dist = np.sqrt((self.robot_x - last[0])**2 + (self.robot_y - last[1])**2)
            if dist > 0.5:  # 每0.5m记录一次
                self.robot_positions.append((self.robot_x, self.robot_y))
    
    def pointcloud_callback(self, msg):
        points = self.parse_pointcloud2(msg)
        if points is None or len(points) == 0:
            return
        
        self.pc_count += 1
        self.total_points += len(points)
        
        # 过滤高度
        mask = (points[:, 2] >= self.min_height) & (points[:, 2] <= self.max_height)
        obstacle_points = points[mask]
        
        # 机器人在地图中的位置
        robot_mx = int((self.robot_x - self.origin_x) / self.resolution)
        robot_my = int((self.robot_y - self.origin_y) / self.resolution)
        
        # 限制在地图范围内
        robot_mx = max(0, min(self.width - 1, robot_mx))
        robot_my = max(0, min(self.height - 1, robot_my))
        
        # 标记机器人周围为空闲（机器人能到达的地方）
        radius = int(0.5 / self.resolution)  # 0.5m 半径
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                mx, my = robot_mx + dx, robot_my + dy
                if 0 <= mx < self.width and 0 <= my < self.height:
                    if dx*dx + dy*dy <= radius*radius:
                        self.miss_count[my, mx] += 1
        
        # 处理障碍物点
        if len(obstacle_points) > 0:
            # 限制点数
            if len(obstacle_points) > 3000:
                indices = np.random.choice(len(obstacle_points), 3000, replace=False)
                obstacle_points = obstacle_points[indices]
            
            # 转换为地图坐标
            map_x = ((obstacle_points[:, 0] - self.origin_x) / self.resolution).astype(np.int32)
            map_y = ((obstacle_points[:, 1] - self.origin_y) / self.resolution).astype(np.int32)
            
            # 过滤越界点
            valid = (map_x >= 0) & (map_x < self.width) & (map_y >= 0) & (map_y < self.height)
            map_x = map_x[valid]
            map_y = map_y[valid]
            
            # 射线追踪标记空闲空间
            for px, py in zip(map_x, map_y):
                self.bresenham_ray(robot_mx, robot_my, px, py)
                # 标记障碍物
                self.hit_count[py, px] += 1
    
    def bresenham_ray(self, x0, y0, x1, y1):
        """Bresenham 射线追踪，标记空闲空间"""
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        
        x, y = x0, y0
        
        while True:
            if x == x1 and y == y1:
                break
            
            if 0 <= x < self.width and 0 <= y < self.height:
                self.miss_count[y, x] += 1
            
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy
    
    def parse_pointcloud2(self, msg):
        try:
            x_offset = y_offset = z_offset = None
            for field in msg.fields:
                if field.name == 'x':
                    x_offset = field.offset
                elif field.name == 'y':
                    y_offset = field.offset
                elif field.name == 'z':
                    z_offset = field.offset
            
            if x_offset is None:
                return None
            
            points = []
            for i in range(0, len(msg.data), msg.point_step):
                x = struct.unpack('f', msg.data[i+x_offset:i+x_offset+4])[0]
                y = struct.unpack('f', msg.data[i+y_offset:i+y_offset+4])[0]
                z = struct.unpack('f', msg.data[i+z_offset:i+z_offset+4])[0]
                if not (np.isnan(x) or np.isnan(y) or np.isnan(z)):
                    points.append([x, y, z])
            
            return np.array(points) if points else None
        except Exception as e:
            self.get_logger().error(f'Error parsing pointcloud: {e}')
            return None

    def publish_map(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        
        msg.info.resolution = self.resolution
        msg.info.width = self.width
        msg.info.height = self.height
        msg.info.origin.position.x = self.origin_x
        msg.info.origin.position.y = self.origin_y
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0
        
        # 计算占用概率
        map_data = np.full((self.height, self.width), -1, dtype=np.int8)
        
        # 有足够观测的区域
        total = self.hit_count + self.miss_count
        observed = total > 2
        
        # 计算占用概率
        prob = np.zeros_like(self.hit_count, dtype=np.float32)
        prob[observed] = self.hit_count[observed] / total[observed]
        
        # 转换为 ROS 格式
        map_data[observed & (prob > 0.6)] = 100   # 占用
        map_data[observed & (prob < 0.3)] = 0     # 空闲
        
        msg.data = map_data.flatten().tolist()
        self.map_pub.publish(msg)
    
    def save_map(self, filename):
        self.get_logger().info(f'Saving map to {filename}...')
        
        # 计算占用概率
        total = self.hit_count + self.miss_count
        observed = total > 2
        
        prob = np.zeros_like(self.hit_count, dtype=np.float32)
        prob[observed] = self.hit_count[observed] / total[observed]
        
        # 转换为图像
        # PGM: 0=黑色(占用), 254=白色(空闲), 205=灰色(未知)
        img_data = np.full((self.height, self.width), 205, dtype=np.uint8)
        img_data[observed & (prob > 0.6)] = 0      # 占用 -> 黑色
        img_data[observed & (prob < 0.3)] = 254    # 空闲 -> 白色
        
        # 在轨迹上标记空闲（确保机器人走过的地方是空闲的）
        for rx, ry in self.robot_positions:
            mx = int((rx - self.origin_x) / self.resolution)
            my = int((ry - self.origin_y) / self.resolution)
            radius = int(0.3 / self.resolution)
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    px, py = mx + dx, my + dy
                    if 0 <= px < self.width and 0 <= py < self.height:
                        if dx*dx + dy*dy <= radius*radius:
                            # 只有未知区域才标记为空闲
                            if img_data[py, px] == 205:
                                img_data[py, px] = 254
        
        # 翻转Y轴
        img_data = np.flipud(img_data)
        
        # 保存 PGM
        img = Image.fromarray(img_data, mode='L')
        pgm_file = filename + '.pgm'
        img.save(pgm_file)
        
        # 保存 YAML
        yaml_data = {
            'image': os.path.basename(pgm_file),
            'resolution': float(self.resolution),
            'origin': [float(self.origin_x), float(self.origin_y), 0.0],
            'negate': 0,
            'occupied_thresh': 0.65,
            'free_thresh': 0.25,
            'mode': 'trinary'
        }
        
        yaml_file = filename + '.yaml'
        with open(yaml_file, 'w') as f:
            yaml.dump(yaml_data, f, default_flow_style=False)
        
        self.get_logger().info(f'Map saved: {yaml_file}, {pgm_file}')
        
        # 统计
        occupied = np.sum(img_data == 0)
        free = np.sum(img_data == 254)
        unknown = np.sum(img_data == 205)
        self.get_logger().info(f'Stats: occupied={occupied}, free={free}, unknown={unknown}')
        
        return True


def main(args=None):
    rclpy.init(args=args)
    
    output_path = sys.argv[1] if len(sys.argv) > 1 else 'map'
    
    node = MapGenerator(output_path)
    
    try:
        rclpy.spin(node)
    except Exception as e:
        node.get_logger().error(f'Error: {e}')
    finally:
        if not node.save_requested:
            node.save_map(output_path)
        
        try:
            node.destroy_node()
        except:
            pass


if __name__ == '__main__':
    main()
