#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import time
import rospy
from geometry_msgs.msg import Twist


def t_trajectory():
    # 初始化 ROS 节点，节点名为 t_shape
    # anonymous=True 表示自动给节点名加后缀，允许同时启动多个相同节点
    rospy.init_node("t_shape", anonymous=True)

    # 创建速度指令发布者，向 TurtleBot3 的 /cmd_vel 话题发布 Twist 消息
    # queue_size=10 表示最多缓存 10 条待发布消息
    pub = rospy.Publisher("/cmd_vel", Twist, queue_size=10)

    # 创建 Twist 消息对象，后续通过修改 linear 和 angular 控制机器人速度
    vel = Twist()

    # 设置循环频率为 10 Hz，即每次循环约等待 0.1 秒
    rate = rospy.Rate(10)

    # 1. 向前直行
    # 线速度 0.2 m/s，角速度为 0，循环 50 次约 5 秒
    # 理论路程约为 0.2 * 5 = 1.0 m
    vel.linear.x = 0.2
    vel.angular.z = 0.0
    for _ in range(50):
        pub.publish(vel)
        rate.sleep()

    # 停车并等待 0.5 秒，避免相邻动作直接衔接
    vel.linear.x = 0.0
    pub.publish(vel)
    time.sleep(0.5)

    # 2. 左转约 90 度
    # 角速度 0.5 rad/s，循环 30 次约 3 秒
    # 理论转角约为 0.5 * 3 = 1.5 rad，约等于 86 度
    vel.angular.z = 0.5
    for _ in range(30):
        pub.publish(vel)
        rate.sleep()

    # 停止旋转并等待 0.5 秒
    vel.angular.z = 0.0
    pub.publish(vel)
    time.sleep(0.5)

    # 3. 沿左转后的方向向前直行
    # 线速度 0.2 m/s，循环 40 次约 4 秒，理论路程约 0.8 m
    vel.linear.x = 0.2
    for _ in range(40):
        pub.publish(vel)
        rate.sleep()

    # 停车并等待 0.5 秒
    vel.linear.x = 0.0
    pub.publish(vel)
    time.sleep(0.5)

    # 4. 掉头
    # 角速度 0.5 rad/s，循环 60 次约 6 秒
    # 理论转角约为 0.5 * 6 = 3.0 rad，约等于 172 度
    vel.angular.z = 0.5
    for _ in range(60):
        pub.publish(vel)
        rate.sleep()

    # 停止旋转并等待 0.5 秒
    vel.angular.z = 0.0
    pub.publish(vel)
    time.sleep(0.5)

    # 5. 沿掉头后的方向返回
    # 线速度 0.2 m/s，循环 40 次约 4 秒，理论路程约 0.8 m
    vel.linear.x = 0.2
    for _ in range(40):
        pub.publish(vel)
        rate.sleep()

    # 最后停车
    vel.linear.x = 0.0
    pub.publish(vel)

    # 在终端输出完成提示
    rospy.loginfo("T 轨迹完成")


if __name__ == "__main__":
    try:
        t_trajectory()
    except rospy.ROSInterruptException:
        # 当收到 Ctrl+C 或节点被关闭时，rosdistro 会抛出该异常，直接忽略即可
        pass