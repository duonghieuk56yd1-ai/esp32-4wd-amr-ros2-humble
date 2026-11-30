#!/usr/bin/env python3
"""Bài 6 (tự thử 3, đáp án) — Lái rùa turtlesim chạy vòng tròn, phát /turtle1/cmd_vel 10 lần/giây.

Chạy turtlesim trước:  ros2 run turtlesim turtlesim_node
Rồi:                   python3 ve_tron.py
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist   # cùng loại phiếu với /cmd_vel của robot


class VeTron(Node):
    def __init__(self):
        super().__init__('ve_tron')
        self.loa = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.create_timer(0.1, self.moi_0_1_giay)   # 10 Hz: robot thật cũng cần lệnh liên tục

    def moi_0_1_giay(self):
        lenh = Twist()
        lenh.linear.x = 1.0      # đi tới 1 m/s
        lenh.angular.z = 1.0     # quay trái 1 rad/s -> bán kính vòng tròn = 1.0 / 1.0 = 1 m
        self.loa.publish(lenh)


def main():
    rclpy.init()
    node = VeTron()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C hoặc ROS bị tắt
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
