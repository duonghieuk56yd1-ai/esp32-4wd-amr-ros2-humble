#!/usr/bin/env python3
"""Bài 6 — Node "người nói": mỗi giây phát một câu chào lên topic /chao.

Chạy:  python3 noi.py      Dừng: Ctrl+C
"""
import rclpy                          # thư viện ROS 2 cho Python
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String       # loại phiếu đơn giản nhất: chỉ có một ô chữ "data"


class NguoiNoi(Node):
    def __init__(self):
        super().__init__('nguoi_noi')                       # tên node, thấy trong `ros2 node list`
        # Đăng ký PHÁT lên topic '/chao', phiếu loại String, hàng đợi 10 phiếu
        self.loa = self.create_publisher(String, 'chao', 10)
        # Hẹn giờ: cứ 1.0 giây gọi hàm self.moi_giay một lần (giống millis() ở Bài 2)
        self.create_timer(1.0, self.moi_giay)
        self.dem = 0

    def moi_giay(self):
        self.dem += 1
        phieu = String()                                    # tạo một phiếu trống
        phieu.data = f'Xin chao lan thu {self.dem}'         # điền vào ô "data"
        self.loa.publish(phieu)                             # phát đi
        self.get_logger().info(f'Da phat: "{phieu.data}"')  # in ra terminal kèm giờ


def main():
    rclpy.init()                  # khởi động ROS 2 cho chương trình này
    node = NguoiNoi()
    try:
        rclpy.spin(node)          # "quay": chờ và chạy các hàm hẹn giờ / callback mãi mãi
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C hoặc ROS bị tắt
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
