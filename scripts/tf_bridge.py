#!/usr/bin/env python3
"""
TF 桥接节点 - FAST-LIO + Nav2 集成

功能:
1. 发布 map -> camera_init 静态 TF (FAST-LIO 的世界坐标系)
2. 转发 /Odometry -> /odom
3. 转发 /livox/lidar_2d -> /scan

TF 链: map -> camera_init -> body
- map: Nav2 全局地图坐标系
- camera_init: FAST-LIO 世界坐标系 (里程计原点)
- body: 机器人本体坐标系 (由 FAST-LIO 发布)

注意: FAST-LIO 已修改为使用系统时间，无需时间戳转换
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster


class TFBridge(Node):
    def __init__(self):
        super().__init__('tf_bridge')
        
        # 静态 TF 广播器 - map -> camera_init
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        
        # 发布静态 TF: map -> camera_init (单位变换)
        self.publish_static_tf()
        
        # QoS 配置 - 使用 BEST_EFFORT 匹配 sensor 数据
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # 发布用的 QoS - RELIABLE 给 Nav2
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        
        # 订阅 FAST-LIO 输出 (BEST_EFFORT)
        self.odom_sub = self.create_subscription(
            Odometry, '/Odometry', self.odom_callback, sensor_qos)
        
        self.scan_sub = self.create_subscription(
            LaserScan, '/livox/lidar_2d', self.scan_callback, sensor_qos)
        
        # 发布到 Nav2 期望的话题 (RELIABLE)
        self.odom_pub = self.create_publisher(Odometry, '/odom', reliable_qos)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', reliable_qos)
        
        # 统计
        self.odom_count = 0
        self.scan_count = 0
        self.log_timer = self.create_timer(5.0, self.log_status)
        
        self.get_logger().info('TF Bridge started')
        self.get_logger().info('  Static TF: map -> camera_init')
        self.get_logger().info('  FAST-LIO TF: camera_init -> body')
        self.get_logger().info('  Topics: /Odometry -> /odom, /livox/lidar_2d -> /scan')
    
    def publish_static_tf(self):
        """发布静态 TF: map -> camera_init"""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'camera_init'
        # 单位变换 (map 和 camera_init 重合)
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        
        self.static_tf_broadcaster.sendTransform(t)
        self.get_logger().info('Published static TF: map -> camera_init')
    
    def log_status(self):
        self.get_logger().info(f'Received: odom={self.odom_count}, scan={self.scan_count}')
    
    def odom_callback(self, msg):
        self.odom_count += 1
        # 直接转发，FAST-LIO 已使用系统时间
        self.odom_pub.publish(msg)
    
    def scan_callback(self, msg):
        self.scan_count += 1
        # 直接转发
        self.scan_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TFBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        pass
    finally:
        try:
            node.destroy_node()
        except:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except:
            pass


if __name__ == '__main__':
    main()
