#!/usr/bin/env python3
"""
HZMIR 哨兵导航控制节点
- 初始位置: 由 AMCL 定位自动获取
- 目标位置: 从 config.yaml 读取
- 血量高 -> 去目标点
- 血量低 -> 回初始位置
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Int32, Bool, String
from visualization_msgs.msg import Marker, MarkerArray
from nav_msgs.msg import Odometry
import yaml
import os
import math
import time
from enum import Enum


class SentryState(Enum):
    WAITING_LOCALIZATION = 0  # 等待定位收敛
    WAITING_GAME = 1          # 等待比赛开始
    GO_TARGET = 2             # 去目标点
    GO_HOME = 3               # 回初始位置


# 测试模式: 通过环境变量控制，默认 False
# 设置 SENTRY_TEST_MODE=true 跳过等待比赛开始信号
TEST_MODE = os.getenv('SENTRY_TEST_MODE', 'false').lower() == 'true'


class SentryNavigator(Node):
    def __init__(self):
        super().__init__('sentry_navigator')
        
        # 加载配置
        self.load_config()
        
        # Nav2 Action Client
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # 状态
        self.state = SentryState.WAITING_LOCALIZATION
        self.current_health = 600
        self.game_started = False
        self.is_navigating = False
        self.localization_ready = False
        self.goal_handle = None
        
        # 初始位置 (由 AMCL 定位获取)
        self.home_point = None
        
        # 导航重试控制
        self.nav_retry_count = 0
        self.max_nav_retries = 3
        self.last_nav_failure_time = None
        self.nav_cooldown_sec = 5.0
        
        # 当前位置
        self.current_pose = None
        self.pose_history = []
        
        # 订阅
        self.odom_sub = self.create_subscription(
            Odometry, '/Odometry', self.odom_callback, 10)
        self.amcl_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_pose_callback, 10)
        self.health_sub = self.create_subscription(
            Int32, '/referee/robot_health', self.health_callback, 10)
        self.game_start_sub = self.create_subscription(
            Bool, '/referee/game_start', self.game_start_callback, 10)
        
        # 发布
        self.state_pub = self.create_publisher(String, '/sentry/state', 10)
        self.pose_pub = self.create_publisher(String, '/sentry/current_pose', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/sentry/waypoints', 10)
        
        # 定时器
        self.decision_timer = self.create_timer(0.5, self.decision_loop)
        self.localization_check_timer = self.create_timer(1.0, self.check_localization)
        self.marker_timer = self.create_timer(1.0, self.publish_waypoint_markers)
        
        self.get_logger().info('='*50)
        self.get_logger().info('哨兵导航节点已启动')
        self.get_logger().info(f'目标点: ({self.target_point["x"]}, {self.target_point["y"]})')
        self.get_logger().info(f'初始位置: 等待 AMCL 定位...')
        self.get_logger().info(f'血量阈值: {self.health_threshold}')
        self.get_logger().info('='*50)
    
    def load_config(self):
        """加载配置"""
        script_dir = os.path.dirname(os.path.abspath(__file__))
        project_dir = os.path.dirname(script_dir)
        config_path = os.path.join(project_dir, 'config.yaml')
        
        # 默认配置
        self.target_point = {'x': 3.0, 'y': 0.0, 'yaw': 0.0}
        self.health_threshold = 200
        self.localization_tolerance = 0.1
        self.localization_samples = 5
        
        try:
            if os.path.exists(config_path):
                with open(config_path, 'r', encoding='utf-8') as f:
                    config = yaml.safe_load(f)
                    
                    self.target_point = {
                        'x': config.get('target_x', 3.0),
                        'y': config.get('target_y', 0.0),
                        'yaw': config.get('target_yaw', 0.0)
                    }
                    self.health_threshold = config.get('health_threshold', 200)
                    
                self.get_logger().info(f'加载配置: {config_path}')
        except Exception as e:
            self.get_logger().warn(f'加载配置失败: {e}, 使用默认值')
    
    def publish_waypoint_markers(self):
        """发布目标点标记到 RViz"""
        markers = MarkerArray()
        
        # 目标点 - 绿色圆柱
        target_marker = Marker()
        target_marker.header.frame_id = 'map'
        target_marker.header.stamp = self.get_clock().now().to_msg()
        target_marker.ns = 'waypoints'
        target_marker.id = 0
        target_marker.type = Marker.CYLINDER
        target_marker.action = Marker.ADD
        target_marker.pose.position.x = float(self.target_point['x'])
        target_marker.pose.position.y = float(self.target_point['y'])
        target_marker.pose.position.z = 0.5
        target_marker.scale.x = 0.5
        target_marker.scale.y = 0.5
        target_marker.scale.z = 1.0
        target_marker.color.r = 0.0
        target_marker.color.g = 1.0
        target_marker.color.b = 0.0
        target_marker.color.a = 0.7
        markers.markers.append(target_marker)
        
        # 目标点文字
        target_text = Marker()
        target_text.header.frame_id = 'map'
        target_text.header.stamp = self.get_clock().now().to_msg()
        target_text.ns = 'waypoints'
        target_text.id = 1
        target_text.type = Marker.TEXT_VIEW_FACING
        target_text.action = Marker.ADD
        target_text.pose.position.x = float(self.target_point['x'])
        target_text.pose.position.y = float(self.target_point['y'])
        target_text.pose.position.z = 1.5
        target_text.scale.z = 0.5
        target_text.color.r = 0.0
        target_text.color.g = 1.0
        target_text.color.b = 0.0
        target_text.color.a = 1.0
        target_text.text = f'TARGET\n({self.target_point["x"]}, {self.target_point["y"]})'
        markers.markers.append(target_text)
        
        # 初始位置 - 蓝色圆柱 (定位收敛后显示)
        if self.home_point is not None:
            home_marker = Marker()
            home_marker.header.frame_id = 'map'
            home_marker.header.stamp = self.get_clock().now().to_msg()
            home_marker.ns = 'waypoints'
            home_marker.id = 2
            home_marker.type = Marker.CYLINDER
            home_marker.action = Marker.ADD
            home_marker.pose.position.x = float(self.home_point['x'])
            home_marker.pose.position.y = float(self.home_point['y'])
            home_marker.pose.position.z = 0.5
            home_marker.scale.x = 0.5
            home_marker.scale.y = 0.5
            home_marker.scale.z = 1.0
            home_marker.color.r = 0.0
            home_marker.color.g = 0.5
            home_marker.color.b = 1.0
            home_marker.color.a = 0.7
            markers.markers.append(home_marker)
            
            # 初始位置文字
            home_text = Marker()
            home_text.header.frame_id = 'map'
            home_text.header.stamp = self.get_clock().now().to_msg()
            home_text.ns = 'waypoints'
            home_text.id = 3
            home_text.type = Marker.TEXT_VIEW_FACING
            home_text.action = Marker.ADD
            home_text.pose.position.x = float(self.home_point['x'])
            home_text.pose.position.y = float(self.home_point['y'])
            home_text.pose.position.z = 1.5
            home_text.scale.z = 0.5
            home_text.color.r = 0.0
            home_text.color.g = 0.5
            home_text.color.b = 1.0
            home_text.color.a = 1.0
            home_text.text = f'HOME\n({self.home_point["x"]:.1f}, {self.home_point["y"]:.1f})'
            markers.markers.append(home_text)
        
        self.marker_pub.publish(markers)
    
    def odom_callback(self, msg):
        self.current_pose = {
            'x': msg.pose.pose.position.x,
            'y': msg.pose.pose.position.y,
            'z': msg.pose.pose.orientation.z,
            'w': msg.pose.pose.orientation.w
        }
    
    def amcl_pose_callback(self, msg):
        self.current_pose = {
            'x': msg.pose.pose.position.x,
            'y': msg.pose.pose.position.y,
            'z': msg.pose.pose.orientation.z,
            'w': msg.pose.pose.orientation.w
        }
    
    def check_localization(self):
        if self.localization_ready:
            return
        
        if self.current_pose is None:
            self.get_logger().info('等待定位数据...')
            return
        
        self.pose_history.append((self.current_pose['x'], self.current_pose['y']))
        if len(self.pose_history) > self.localization_samples:
            self.pose_history.pop(0)
        
        if len(self.pose_history) >= self.localization_samples:
            max_diff = 0.0
            for i in range(1, len(self.pose_history)):
                dx = self.pose_history[i][0] - self.pose_history[i-1][0]
                dy = self.pose_history[i][1] - self.pose_history[i-1][1]
                diff = math.sqrt(dx*dx + dy*dy)
                max_diff = max(max_diff, diff)
            
            if max_diff < self.localization_tolerance:
                self.localization_ready = True
                self.state = SentryState.WAITING_GAME
                
                # 记录初始位置
                self.home_point = {
                    'x': self.current_pose['x'],
                    'y': self.current_pose['y'],
                    'yaw': math.atan2(2 * self.current_pose['z'] * self.current_pose['w'],
                                      1 - 2 * self.current_pose['z']**2)
                }
                
                self.get_logger().info('='*50)
                self.get_logger().info(f'定位收敛!')
                self.get_logger().info(f'初始位置 (HOME): ({self.home_point["x"]:.2f}, {self.home_point["y"]:.2f})')
                self.get_logger().info(f'目标位置 (TARGET): ({self.target_point["x"]}, {self.target_point["y"]})')
                if TEST_MODE:
                    self.game_started = True
                    self.get_logger().info('测试模式: 自动开始导航!')
                else:
                    self.get_logger().info('等待比赛开始信号...')
                self.get_logger().info('='*50)
            else:
                self.get_logger().info(f'定位中... 位置变化: {max_diff:.3f}m')
    
    def health_callback(self, msg):
        self.current_health = msg.data
    
    def game_start_callback(self, msg):
        if msg.data and not self.game_started:
            self.game_started = True
            self.get_logger().info('收到比赛开始信号!')
    
    def decision_loop(self):
        state_msg = String()
        state_msg.data = f'{self.state.name} HP:{self.current_health}'
        self.state_pub.publish(state_msg)
        
        if self.current_pose:
            pose_msg = String()
            pose_msg.data = f'x:{self.current_pose["x"]:.2f} y:{self.current_pose["y"]:.2f}'
            self.pose_pub.publish(pose_msg)
        
        if not self.localization_ready or not self.game_started:
            return
        
        # 血量高 -> 去目标点，血量低 -> 回初始位置
        if self.current_health >= self.health_threshold:
            target_state = SentryState.GO_TARGET
            target_point = self.target_point
        else:
            target_state = SentryState.GO_HOME
            target_point = self.home_point
        
        if self.state != target_state or not self.is_navigating:
            if self.last_nav_failure_time is not None:
                elapsed = time.time() - self.last_nav_failure_time
                if elapsed < self.nav_cooldown_sec:
                    return
                else:
                    self.nav_retry_count = 0
                    self.last_nav_failure_time = None
            
            self.state = target_state
            self.go_to_point(target_point)
    
    def go_to_point(self, point):
        self.get_logger().info(f'导航到: ({point["x"]:.2f}, {point["y"]:.2f})')
        
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(point['x'])
        goal.pose.pose.position.y = float(point['y'])
        goal.pose.pose.position.z = 0.0
        
        yaw = float(point.get('yaw', 0.0))
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('Nav2 服务器未就绪')
            return
        
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        
        self.is_navigating = True
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)
    
    def goal_response_callback(self, future):
        self.goal_handle = future.result()
        if not self.goal_handle.accepted:
            self.get_logger().warn('目标被拒绝')
            self.is_navigating = False
            return
        
        self.get_logger().info('目标已接受，导航中...')
        result_future = self.goal_handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)
    
    def goal_result_callback(self, future):
        self.is_navigating = False
        self.goal_handle = None
        result = future.result()
        if result.status == 4:  # SUCCEEDED
            self.get_logger().info('到达目标点')
            self.nav_retry_count = 0
        elif result.status == 6:  # PREEMPTED
            pass
        else:
            self.get_logger().warn(f'导航结束，状态: {result.status}')
            self.nav_retry_count += 1
            if self.nav_retry_count >= self.max_nav_retries:
                self.get_logger().warn(f'导航连续失败，进入冷却期')
                self.last_nav_failure_time = time.time()


def main(args=None):
    rclpy.init(args=args)
    node = SentryNavigator()
    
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
