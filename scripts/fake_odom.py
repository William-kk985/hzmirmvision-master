#!/usr/bin/env python3
"""
完整的机器人模拟器 (支持 AMCL 重定位)

工作原理:
- 机器人有"真实世界位置" (world_x, world_y, world_theta) 用于生成激光
- 里程计只记录相对于启动点的累积位移 (odom_x, odom_y, odom_theta)
- AMCL 通过激光匹配来估计 map->odom 变换，实现重定位
- 可以通过 /set_robot_pose 服务设置机器人真实位置（用于测试）
"""

import rclpy
from rclpy.node import Node
import rclpy.time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped, Twist
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from std_srvs.srv import Empty
import tf2_ros
import math
import numpy as np
import yaml
import os
from PIL import Image


class RobotSimulator(Node):
    def __init__(self):
        super().__init__('robot_simulator')
        
        # 机器人真实世界位置 (用于生成激光)
        # 设置在地图空闲区域
        self.world_x = -2.0   # 真实 X (己方区域)
        self.world_y = 0.0    # 真实 Y (中线)
        self.world_theta = 0.0  # 真实朝向
        
        # 里程计位置 (从 0,0 开始，AMCL 不知道真实位置)
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        
        # 速度
        self.vx = 0.0
        self.vtheta = 0.0
        
        # 加载地图
        self.map_data = None
        self.map_resolution = 0.02
        self.map_origin = [-8.5, -5.0]
        self.load_map()
        
        # 发布器
        self.odom_pub = self.create_publisher(Odometry, '/Odometry', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/livox/lidar_2d', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        
        # TF buffer 用于检查 AMCL 是否已发布 map->odom
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.amcl_active = False
        
        # 发布初始 map -> odom (在 AMCL 接管之前)
        self.publish_initial_map_odom()
        
        # 订阅速度命令
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # 服务: 重置里程计
        self.reset_odom_srv = self.create_service(
            Empty, '/reset_odom', self.reset_odom_callback)
        
        # 定时器 50Hz
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.update)
        
        self.get_logger().info('='*50)
        self.get_logger().info('机器人模拟器已启动')
        self.get_logger().info(f'真实位置: ({self.world_x:.2f}, {self.world_y:.2f}, {math.degrees(self.world_theta):.1f}°)')
        self.get_logger().info(f'里程计起点: (0, 0, 0°)')
        self.get_logger().info('AMCL 需要通过激光匹配自动定位!')
        self.get_logger().info('='*50)
    
    def load_map(self):
        """加载地图用于激光模拟"""
        map_paths = [
            'maps/rmul2026_inflated.yaml',
            'maps/rmul2026.yaml', 
            'maps/rm_map.yaml'
        ]
        
        for yaml_path in map_paths:
            if os.path.exists(yaml_path):
                try:
                    # 尝试不同编码
                    map_info = None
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
                        self.get_logger().info(f'加载地图: {yaml_path}')
                        self.get_logger().info(f'地图大小: {self.map_data.shape}, 分辨率: {self.map_resolution}m')
                        return
                except Exception as e:
                    self.get_logger().warn(f'加载地图失败 {yaml_path}: {e}')
        
        # 如果都失败了，创建一个简单的空地图
        self.get_logger().warn('未找到地图，创建空白地图')
        self.map_data = np.ones((500, 850), dtype=np.uint8) * 255  # 全白 = 空闲
        self.map_resolution = 0.02
        self.map_origin = [-8.5, -5.0]
    
    def cmd_vel_callback(self, msg: Twist):
        """接收速度命令"""
        self.vx = msg.linear.x
        self.vtheta = msg.angular.z
    
    def reset_odom_callback(self, request, response):
        """重置里程计"""
        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_theta = 0.0
        self.get_logger().info('里程计已重置')
        return response
    
    def update(self):
        """更新机器人状态"""
        # 计算位移增量
        dx = self.vx * math.cos(self.world_theta) * self.dt
        dy = self.vx * math.sin(self.world_theta) * self.dt
        dtheta = self.vtheta * self.dt
        
        # 更新真实世界位置
        self.world_x += dx
        self.world_y += dy
        self.world_theta += dtheta
        
        # 更新里程计位置 (同样的增量)
        self.odom_x += self.vx * math.cos(self.odom_theta) * self.dt
        self.odom_y += self.vx * math.sin(self.odom_theta) * self.dt
        self.odom_theta += dtheta
        
        # 归一化角度
        self.world_theta = self.normalize_angle(self.world_theta)
        self.odom_theta = self.normalize_angle(self.odom_theta)
        
        now = self.get_clock().now().to_msg()
        
        # 发布 TF (只发布 odom -> base_link)
        self.publish_tf(now)
        
        # 发布里程计
        self.publish_odom(now)
        
        # 发布激光 (基于真实世界位置)
        self.publish_scan(now)
    
    def normalize_angle(self, angle):
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    def publish_initial_map_odom(self):
        """发布初始 map -> odom TF (在 AMCL 接管之前)"""
        # 使用动态 TF，这样 AMCL 可以覆盖它
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(t)
        self.get_logger().info('发布初始 map->odom TF (等待 AMCL 接管)')
    
    def publish_tf(self, stamp):
        """发布 TF"""
        # 发布 odom -> base_link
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
        
        # 检查 AMCL 是否已经在发布 map -> odom
        if not self.amcl_active:
            try:
                # 尝试从 AMCL 获取 map -> odom
                self.tf_buffer.lookup_transform('map', 'odom', rclpy.time.Time())
                self.amcl_active = True
                self.get_logger().info('AMCL 已接管 map->odom TF')
            except:
                # AMCL 还没发布，我们继续发布初始 TF
                t2 = TransformStamped()
                t2.header.stamp = stamp
                t2.header.frame_id = 'map'
                t2.child_frame_id = 'odom'
                t2.transform.translation.x = 0.0
                t2.transform.translation.y = 0.0
                t2.transform.translation.z = 0.0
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
        odom.twist.twist.angular.z = self.vtheta
        self.odom_pub.publish(odom)
    
    def publish_scan(self, stamp):
        """发布激光扫描 (基于真实世界位置)"""
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'base_link'
        
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = math.pi / 180  # 1度
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = 0.1
        scan.range_max = 30.0
        
        num_readings = int((scan.angle_max - scan.angle_min) / scan.angle_increment)
        ranges = []
        
        for i in range(num_readings):
            angle = scan.angle_min + i * scan.angle_increment
            # 使用真实世界位置进行射线追踪
            ray_angle = self.world_theta + angle
            range_val = self.raycast(self.world_x, self.world_y, ray_angle, scan.range_max)
            ranges.append(range_val)
        
        scan.ranges = ranges
        self.scan_pub.publish(scan)
    
    def raycast(self, x, y, angle, max_range):
        """射线追踪"""
        if self.map_data is None:
            return max_range
        
        step = self.map_resolution / 2
        dist = 0.0
        
        while dist < max_range:
            px = x + dist * math.cos(angle)
            py = y + dist * math.sin(angle)
            
            mx = int((px - self.map_origin[0]) / self.map_resolution)
            my = int((py - self.map_origin[1]) / self.map_resolution)
            
            if self.map_data is not None:
                h, w = self.map_data.shape[:2]
                img_y = h - 1 - my
                
                if 0 <= mx < w and 0 <= img_y < h:
                    pixel = self.map_data[img_y, mx]
                    if isinstance(pixel, np.ndarray):
                        pixel = pixel[0]
                    if pixel < 128:
                        return dist
                else:
                    return dist
            
            dist += step
        
        return max_range


def main(args=None):
    rclpy.init(args=args)
    node = RobotSimulator()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        node.get_logger().error(f'异常: {e}')
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
