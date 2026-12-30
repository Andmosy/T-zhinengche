#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import math
import time
import threading

import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class LidarAvoidanceNode:
    def __init__(self):
        rospy.init_node("lidar_avoidance")

        # 发布速度指令，订阅激光雷达数据
        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.scan_sub = rospy.Subscriber(
            "/scan", LaserScan, self.scan_callback, queue_size=1)

        # 运动参数
        self.max_linear = 0.18       # 最大前进速度 m/s
        self.min_linear = 0.05       # 减速时的最低速度
        self.turn_speed = 0.7        # 原地转向角速度 rad/s

        # 雷达扇区角度（弧度）
        self.front_half_angle = math.radians(30.0)   # 前方 ±30°
        self.side_min_angle = math.radians(35.0)     # 两侧 35°~100°
        self.side_max_angle = math.radians(100.0)

        # 距离阈值（米）
        self.start_turn_dist = 0.75  # 前方低于此值：停车转向
        self.resume_dist = 0.95      # 前方高于此值：结束转向
        self.slow_dist = 1.20        # 进入减速区
        self.sensor_timeout = 0.5    # 无有效雷达数据超过此时间就停车
        self.score_cap = 2.0         # 计算两侧畅通度时的距离上限

        # 状态：FORWARD 直行，TURN 原地转向
        self.state = "FORWARD"
        self.turn_dir = 1.0          # +1 左转，-1 右转

        self.front_min = float("inf")
        self.left_score = 0.0
        self.right_score = 0.0
        self.last_scan_time = None
        self.lock = threading.Lock()

        self.rate = rospy.Rate(10)
        rospy.on_shutdown(self.stop_robot)

    def scan_callback(self, msg):
        if msg.angle_increment == 0.0 or not msg.ranges:
            return

        front_vals = []
        left_vals = []
        right_vals = []
        usable = 0

        for i, raw in enumerate(msg.ranges):
            # 过滤异常数据
            if math.isnan(raw):
                continue
            if math.isinf(raw):
                if raw < 0:
                    continue
                dist = float("inf")      # 没有回波，视为该方向无遮挡
            else:
                if raw <= 0.0 or raw < msg.range_min:
                    continue
                dist = float("inf") if raw > msg.range_max else raw

            angle = msg.angle_min + i * msg.angle_increment
            usable += 1

            if abs(angle) <= self.front_half_angle:
                front_vals.append(dist)
            elif self.side_min_angle <= angle <= self.side_max_angle:
                left_vals.append(dist)
            elif -self.side_max_angle <= angle <= -self.side_min_angle:
                right_vals.append(dist)

        # 数据完全无效时不更新时间，控制循环会自动触发超时停车
        if usable == 0 or not front_vals:
            return

        with self.lock:
            self.front_min = min(front_vals)
            self.left_score = self.sector_score(left_vals)
            self.right_score = self.sector_score(right_vals)
            self.last_scan_time = time.monotonic()

    def sector_score(self, values):
        """用一侧的平均距离衡量畅通程度，inf 按上限计分。"""
        if not values:
            return 0.0
        total = 0.0
        for value in values:
            if math.isinf(value) or value > self.score_cap:
                total += self.score_cap
            else:
                total += value
        return total / len(values)

    def publish_cmd(self, linear_x, angular_z):
        cmd = Twist()
        cmd.linear.x = linear_x
        cmd.angular.z = angular_z
        self.cmd_pub.publish(cmd)

    def stop_robot(self):
        try:
            self.publish_cmd(0.0, 0.0)
        except Exception:
            pass

    def control_step(self):
        with self.lock:
            last_time = self.last_scan_time
            front = self.front_min
            left = self.left_score
            right = self.right_score

        # 雷达超时保护：没有新数据就停车，不使用旧数据继续行驶
        if last_time is None or time.monotonic() - last_time > self.sensor_timeout:
            self.publish_cmd(0.0, 0.0)
            return

        if self.state == "FORWARD":
            if front < self.start_turn_dist:
                # 前方有障碍：停车，选择较空旷的一侧原地转向
                self.state = "TURN"
                self.turn_dir = 1.0 if left >= right else -1.0
                self.publish_cmd(0.0, self.turn_dir * self.turn_speed)
                return

            # 加分项：根据前方距离动态调整速度
            if front >= self.slow_dist:
                linear = self.max_linear
            else:
                ratio = ((front - self.start_turn_dist) /
                         (self.slow_dist - self.start_turn_dist))
                ratio = max(0.0, min(1.0, ratio))
                linear = (self.min_linear +
                          (self.max_linear - self.min_linear) * ratio)

            self.publish_cmd(linear, 0.0)

        else:  # TURN
            if front >= self.resume_dist:
                # 前方恢复畅通，回到直行状态
                self.state = "FORWARD"
                self.publish_cmd(0.0, 0.0)
            else:
                self.publish_cmd(0.0, self.turn_dir * self.turn_speed)

    def run(self):
        while not rospy.is_shutdown():
            try:
                self.control_step()
                self.rate.sleep()
            except rospy.ROSInterruptException:
                break
        self.stop_robot()


if __name__ == "__main__":
    try:
        LidarAvoidanceNode().run()
    except rospy.ROSInterruptException:
        pass