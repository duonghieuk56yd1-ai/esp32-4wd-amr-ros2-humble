#!/usr/bin/env python3
"""Bài 4 — Chương trình chạy trên LAPTOP: nghe cổng UDP 9999 và in mọi gói nhận được.

Chạy:  python3 nhan_udp.py
Dừng:  Ctrl+C
"""
import socket

CONG = 9999

# Tạo "hộp thư" UDP (SOCK_DGRAM = UDP; TCP sẽ là SOCK_STREAM)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
# "0.0.0.0" = nhận trên mọi card mạng của laptop (Wi-Fi, dây...), cổng 9999
sock.bind(('0.0.0.0', CONG))
print(f'Dang nghe UDP cong {CONG}... (Ctrl+C de dung)')

try:
    while True:
        # Chờ tới khi có một gói; trả về nội dung (bytes) và địa chỉ người gửi
        du_lieu, (ip_gui, cong_gui) = sock.recvfrom(1500)
        print(f'[{ip_gui}:{cong_gui}] {len(du_lieu)} byte: '
              f'{du_lieu.decode("utf-8", errors="replace").strip()}')
except KeyboardInterrupt:
    print('\nDa dung.')
finally:
    sock.close()
