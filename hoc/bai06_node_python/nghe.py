#!/usr/bin/env python3
"""Bài 6 — Node "người nghe": in ra mọi câu nhận được trên topic /chao.

Chạy:  python3 nghe.py     Dừng: Ctrl+C
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String


class NguoiNghe(Node):
    def __init__(self):
        super().__init__('nguoi_nghe')
        # Đăng ký NGHE topic '/chao'. Mỗi khi có phiếu mới, ROS tự gọi self.khi_nhan(phieu)
        self.create_subscription(String, 'chao', self.khi_nhan, 10)
        self.get_logger().info('Dang nghe /chao ...')

    def khi_nhan(self, phieu):
        # Hàm này gọi là "callback": mình không tự gọi nó, ROS gọi khi có tin tới
        self.get_logger().info(f'Nghe duoc: "{phieu.data}"')


def main():
    rclpy.init()
    node = NguoiNghe()
    try:
        rclpy.spin(node)          # không có spin thì callback không bao giờ được gọi
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C hoặc ROS bị tắt
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
