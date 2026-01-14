#!/usr/bin/env python3
"""
哨兵机器人模拟器 (高性能版)

特性:
- MID360 级别激光扫描 (10Hz, 360度)
- 高速移动 (最大 3m/s)
- 动态障碍物 (模拟其他机器人)
- AMCL 重定位支持
"""

import rclpy
from rclpy.node import Node
import rclpy.time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped, Twist, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster
from std_srvs.srv import Empty
import tf2_ros
import math
import numpy as np
import yaml
import os
from PIL import Image
import random


class DynamicObstacle:
    """动态障碍物 (模拟其他机器人)"""
    def __init__(self, x, y, radius, vx, vy, bounds):
        self.x = x
        self.y = y
        self.radius = radius
        self.vx = vx
        self.vy = vy
        self.bounds = bounds  # (min_x, max_x, min_y, max_y)
    
    def update(self, dt):
        self.x += self.vx * dt
        self.y += self.vy * dt
        
        # 边界反弹
        if self.x < self.bounds[0] or self.x > self.bounds[1]:
            self.vx = -self.vx
        if self.y < self.bounds[2] or self.y > self.bounds[3]:
            self.vy = -self.vy
        
        # 限制在边界内
        self.x = max(self.bounds[0], min(self.bounds[1], self.x))
        self.y = max(self.bounds[2], min(self.bounds[3], self.y))


class RobotSimulator(Node):
    def __init__(self):
        super().__init__('robot_simulator')
        
        # ============ 机器人参数 ============
        # 真实世界位置 (用于生成激光) - 在地图空闲区域
        self.world_x = -2.0   # 起始 X (己方区域)
        self.world_y = 0.0    # 起始 Y (中线)
        self.world_theta = 0.0  # 朝向 (面向敌方)
        
        # 里程计位置 (从 0,0 开始)
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        
        # 速度限制 (哨兵高速)
        self.max_vx = 3.0       # 最大线速度 3m/s
        self.max_vtheta = 4.0   # 最大角速度 4rad/s
        self.vx = 0.0
        self.vy = 0.0  # 全向移动
        self.vtheta = 0.0
        
        # ============ 地图 ============
        self.map_data = None
        self.map_resolution = 0.02
        self.map_origin = [-8.5, -5.0]
        self.load_map()
        
        # ============ 动态障碍物 ============
        self.obstacles = []
        self.init_dynamic_obstacles()
        
        # ============ 发布器 ============
        self.odom_pub = self.create_publisher(Odometry, '/Odometry', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/livox/lidar_2d', 10)
        self.obstacle_pub = self.create_publisher(MarkerArray, '/dynamic_obstacles', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # TF buffer
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.amcl_active = False
        
        # ============ 订阅器 ============
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # ============ 服务 ============
        self.reset_odom_srv = self.create_service(
            Empty, '/reset_odom', self.reset_odom_callback)
        self.set_pose_srv = self.create_service(
            Empty, '/teleport_random', self.teleport_random_callback)
        
        # ============ 定时器 ============
        # 主循环 100Hz (高精度控制)
        self.dt = 0.01
        self.timer = self.create_timer(self.dt, self.update)
        
        # 激光扫描 10Hz (MID360 级别)
        self.scan_timer = self.create_timer(0.1, self.publish_scan)
        
        # 障碍物可视化 5Hz
        self.obstacle_timer = self.create_timer(0.2, self.publish_obstacles)
        
        self.get_logger().info('='*60)
        self.get_logger().info('哨兵机器人模拟器 (高性能版)')
        self.get_logger().info(f'最大速度: {self.max_vx} m/s, {self.max_vtheta} rad/s')
        self.get_logger().info(f'激光频率: 10 Hz (MID360)')
        self.get_logger().info(f'动态障碍物: {len(self.obstacles)} 个')
        self.get_logger().info('='*60)
    
    def load_map(self):
        """加载地图"""
        script_dir = os.path.dirname(os.path.abspath(__file__))
        project_dir = os.path.dirname(script_dir)
        
        map_paths = [
            os.path.join(project_dir, 'maps/rmul2026_inflated.yaml'),
            os.path.join(project_dir, 'maps/rmul2026.yaml'),
            os.path.join(project_dir, 'maps/rm_map.yaml'),
            'maps/rmul2026_inflated.yaml',
            'maps/rmul2026.yaml',
        ]
        
        for yaml_path in map_paths:
            if os.path.exists(yaml_path):
                try:
                    for encoding in ['utf-8', 'gbk', 'latin-1']:
                        try:
                            with open(yaml_path, 'r', encoding=encoding) as f:
                                map_info = yaml.safe_load(f)
                            break
                        except UnicodeDecodeError:
                            continue
                    
                    if map_info is None:
                        continue
                    
                    self.map_resolution = map_info.get('resolution', 0.02)
                    origin = map_info.get('origin', [-8.5, -5.0, 0.0])
                    self.map_origin = [origin[0], origin[1]]
                    
                    img_path = map_info.get('image', '')
                    if not os.path.isabs(img_path):
                        img_path = os.path.join(os.path.dirname(yaml_path), 
                                               os.path.basename(img_path))
                    
                    if os.path.exists(img_path):
                        img = Image.open(img_path)
                        self.map_data = np.array(img)
                        self.get_logger().info(f'地图: {yaml_path}')
                        return
                except Exception as e:
                    self.get_logger().warn(f'加载地图失败: {e}')
        
        # 创建空地图
        self.get_logger().warn('未找到地图，创建空白地图')
        self.map_data = np.ones((500, 850), dtype=np.uint8) * 255
    
    def init_dynamic_obstacles(self):
        """初始化动态障碍物 (模拟敌方机器人)"""
        # 场地边界 (RMUL 2026: 17m x 10m)
        bounds = (-7.0, 7.0, -4.0, 4.0)
        
        # 创建 4 个动态障碍物
        obstacle_configs = [
            # (x, y, radius, vx, vy)
            (3.0, 2.0, 0.3, 0.8, 0.5),   # 敌方步兵1
            (4.0, -1.0, 0.3, -0.6, 0.7), # 敌方步兵2
            (-2.0, 2.5, 0.3, 0.5, -0.6), # 敌方英雄
            (5.0, 0.0, 0.25, -0.4, 0.4), # 敌方工程
        ]
        
        for x, y, r, vx, vy in obstacle_configs:
            self.obstacles.append(DynamicObstacle(x, y, r, vx, vy, bounds))
    
    def cmd_vel_callback(self, msg: Twist):
        """接收速度命令"""
        # 限制速度
        self.vx = max(-self.max_vx, min(self.max_vx, msg.linear.x))
        self.vy = max(-self.max_vx, min(self.max_vx, msg.linear.y))
        self.vtheta = max(-self.max_vtheta, min(self.max_vtheta, msg.angular.z))
    
    def reset_odom_callback(self, request, response):
        """重置里程计"""
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        self.get_logger().info('里程计已重置')
        return response
    
    def teleport_random_callback(self, request, response):
        """随机传送 (测试用)"""
        self.world_x = random.uniform(-5.0, 5.0)
        self.world_y = random.uniform(-3.0, 3.0)
        self.world_theta = random.uniform(-math.pi, math.pi)
        self.get_logger().info(f'传送到: ({self.world_x:.2f}, {self.world_y:.2f})')
        return response
    
    def update(self):
        """主更新循环 (100Hz)"""
        # 更新动态障碍物
        for obs in self.obstacles:
            obs.update(self.dt)
        
        # 计算位移 (全向移动)
        cos_t = math.cos(self.world_theta)
        sin_t = math.sin(self.world_theta)
        
        dx = (self.vx * cos_t - self.vy * sin_t) * self.dt
        dy = (self.vx * sin_t + self.vy * cos_t) * self.dt
        dtheta = self.vtheta * self.dt
        
        # 更新真实位置
        new_x = self.world_x + dx
        new_y = self.world_y + dy
        
        # 碰撞检测 (地图 + 动态障碍物)
        if not self.check_collision(new_x, new_y):
            self.world_x = new_x
            self.world_y = new_y
        
        self.world_theta += dtheta
        self.world_theta = self.normalize_angle(self.world_theta)
        
        # 更新里程计
        odom_dx = (self.vx * math.cos(self.odom_theta) - self.vy * math.sin(self.odom_theta)) * self.dt
        odom_dy = (self.vx * math.sin(self.odom_theta) + self.vy * math.cos(self.odom_theta)) * self.dt
        self.odom_x += odom_dx
        self.odom_y += odom_dy
        self.odom_theta += dtheta
        self.odom_theta = self.normalize_angle(self.odom_theta)
        
        now = self.get_clock().now().to_msg()
        self.publish_tf(now)
        self.publish_odom(now)
    
    def check_collision(self, x, y, robot_radius=0.35):
        """碰撞检测"""
        # 检查地图障碍物
        if self.map_data is not None:
            mx = int((x - self.map_origin[0]) / self.map_resolution)
            my = int((y - self.map_origin[1]) / self.map_resolution)
            h, w = self.map_data.shape[:2]
            img_y = h - 1 - my
            
            if 0 <= mx < w and 0 <= img_y < h:
                pixel = self.map_data[img_y, mx]
                if isinstance(pixel, np.ndarray):
                    pixel = pixel[0]
                if pixel < 128:
                    return True
        
        # 检查动态障碍物
        for obs in self.obstacles:
            dist = math.sqrt((x - obs.x)**2 + (y - obs.y)**2)
            if dist < (robot_radius + obs.radius):
                return True
        
        return False
    
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    def publish_tf(self, stamp):
        """发布 TF"""
        # odom -> base_link
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.odom_x
        t.transform.translation.y = self.odom_y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = math.sin(self.odom_theta / 2)
        t.transform.rotation.w = math.cos(self.odom_theta / 2)
        self.tf_broadcaster.sendTransform(t)
        
        # map -> odom (在 AMCL 接管之前)
        if not self.amcl_active:
            try:
                self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
                self.amcl_active = True
                self.get_logger().info('AMCL 已接管 map->odom')
            except:
                t2 = TransformStamped()
                t2.header.stamp = stamp
                t2.header.frame_id = 'map'
                t2.child_frame_id = 'odom'
                t2.transform.rotation.w = 1.0
                self.tf_broadcaster.sendTransform(t2)
    
    def publish_odom(self, stamp):
        """发布里程计"""
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.odom_x
        odom.pose.pose.position.y = self.odom_y
        odom.pose.pose.orientation.z = math.sin(self.odom_theta / 2)
        odom.pose.pose.orientation.w = math.cos(self.odom_theta / 2)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.angular.z = self.vtheta
        self.odom_pub.publish(odom)
    
    def publish_scan(self):
        """发布激光扫描 (10Hz, MID360 级别)"""
        stamp = self.get_clock().now().to_msg()
        
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'base_link'
        
        # MID360 参数
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.pi / 180  # 1度分辨率
        scan.time_increment = 0.0
        scan.scan_time = 0.1  # 10Hz
        scan.range_min = 0.1
        scan.range_max = 40.0  # MID360 最大 40m
        
        num_readings = int((scan.angle_max - scan.angle_min) / scan.angle_increment)
        ranges = []
        
        for i in range(num_readings):
            angle = scan.angle_min + i * scan.angle_increment
            ray_angle = self.world_theta + angle
            range_val = self.raycast(self.world_x, self.world_y, ray_angle, scan.range_max)
            
            # 添加噪声 (模拟真实传感器)
            if range_val < scan.range_max:
                range_val += random.gauss(0, 0.01)  # 1cm 噪声
            
            ranges.append(max(scan.range_min, range_val))
        
        scan.ranges = ranges
        self.scan_pub.publish(scan)
    
    def raycast(self, x, y, angle, max_range):
        """射线追踪 (包含动态障碍物)"""
        step = self.map_resolution / 2
        dist = 0.0
        
        while dist < max_range:
            px = x + dist * math.cos(angle)
            py = y + dist * math.sin(angle)
            
            # 检查地图
            if self.map_data is not None:
                mx = int((px - self.map_origin[0]) / self.map_resolution)
                my = int((py - self.map_origin[1]) / self.map_resolution)
                h, w = self.map_data.shape[:2]
                img_y = h - 1 - my
                
                if 0 <= mx < w and 0 <= img_y < h:
                    pixel = self.map_data[img_y, mx]
                    if isinstance(pixel, np.ndarray):
                        pixel = pixel[0]
                    if pixel < 128:
                        return dist
                elif mx < 0 or mx >= w or img_y < 0 or img_y >= h:
                    return dist
            
            # 检查动态障碍物
            for obs in self.obstacles:
                obs_dist = math.sqrt((px - obs.x)**2 + (py - obs.y)**2)
                if obs_dist < obs.radius:
                    return dist
            
            dist += step
        
        return max_range
    
    def publish_obstacles(self):
        """发布动态障碍物可视化"""
        markers = MarkerArray()
        
        for i, obs in enumerate(self.obstacles):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'dynamic_obstacles'
            marker.id = i
            marker.type = Marker.CYLINDER
            marker.action = Marker.ADD
            marker.pose.position.x = obs.x
            marker.pose.position.y = obs.y
            marker.pose.position.z = 0.4
            marker.scale.x = obs.radius * 2
            marker.scale.y = obs.radius * 2
            marker.scale.z = 0.8
            marker.color.r = 1.0
            marker.color.g = 0.0
            marker.color.b = 0.0
            marker.color.a = 0.7
            markers.markers.append(marker)
        
        self.obstacle_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = RobotSimulator()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except:
            pass


if __name__ == '__main__':
    main()
