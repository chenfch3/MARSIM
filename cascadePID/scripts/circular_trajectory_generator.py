#!/usr/bin/env python3

import rospy
import math
import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_from_euler, euler_from_quaternion

class CircularTrajectoryGenerator:
    def __init__(self):
        rospy.init_node('circular_trajectory_generator')
        
        # 获取参数
        self.drone_id = rospy.get_param('~drone_id', '0')
        self.radius = rospy.get_param('~radius', 2)  # 圆半径(米)
        self.height = rospy.get_param('~height', 0)  # 飞行高度(米)
        self.speed = rospy.get_param('~speed', 0.5)   # 速度(米/秒)
        self.frequency = rospy.get_param('~frequency', 20)  # 发布频率(Hz)
        
        # 初始化变量
        self.angle = 0.0
        self.center_x = None
        self.center_y = None
        self.initial_height = None
        self.time_step = 1.0 / self.frequency
        self.angular_speed = self.speed / self.radius
        self.initial_position_received = False
        
        # 创建发布者和订阅者
        self.goal_pub = rospy.Publisher(f'/quad_{self.drone_id}/goal', PoseStamped, queue_size=10)
        self.odom_sub = rospy.Subscriber(f'/quad_{self.drone_id}/lidar_slam/odom', Odometry, self.odom_callback)
        
    def odom_callback(self, msg):
        if not self.initial_position_received:
            # 第一次收到位置信息时，设置为圆心
            self.center_x = msg.pose.pose.position.x
            self.center_y = msg.pose.pose.position.y
            self.initial_height = msg.pose.pose.position.z
            self.initial_position_received = True
            rospy.loginfo(f"Initial position set as center: ({self.center_x}, {self.center_y}, {self.initial_height})")
        
    def run(self):
        rate = rospy.Rate(self.frequency)
        
        # 等待直到获取初始位置
        while not rospy.is_shutdown() and not self.initial_position_received:
            rospy.loginfo("Waiting for initial position...")
            rate.sleep()
        
        rospy.loginfo("Starting circular trajectory generation...")
        
        while not rospy.is_shutdown():
            if self.center_x is None or self.center_y is None:
                rate.sleep()
                continue
            
            # 计算当前位置
            x = self.center_x + self.radius * math.cos(self.angle)
            y = self.center_y + self.radius * math.sin(self.angle)
            z = self.initial_height + self.height if self.initial_height is not None else self.height
            
            # 计算朝向(始终指向圆心)
            yaw = math.atan2(self.center_y - y, self.center_x - x)
            quat = quaternion_from_euler(0, 0, yaw)
            
            # 创建并发布目标位姿
            goal = PoseStamped()
            goal.header.stamp = rospy.Time.now()
            goal.header.frame_id = "world"
            goal.pose.position.x = x
            goal.pose.position.y = y
            goal.pose.position.z = z
            goal.pose.orientation.x = quat[0]
            goal.pose.orientation.y = quat[1]
            goal.pose.orientation.z = quat[2]
            goal.pose.orientation.w = quat[3]
            
            self.goal_pub.publish(goal)
            
            # 更新角度
            self.angle += self.angular_speed * self.time_step
            if self.angle > 2 * math.pi:
                self.angle -= 2 * math.pi
                
            rate.sleep()

if __name__ == '__main__':
    try:
        generator = CircularTrajectoryGenerator()
        generator.run()
    except rospy.ROSInterruptException:
        pass