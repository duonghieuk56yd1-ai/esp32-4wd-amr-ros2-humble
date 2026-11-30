# Bài 8 — ESP32 nhận lệnh từ ROS 2 (bật/tắt LED)

## 1. Mục tiêu

Gõ một lệnh trên laptop là **LED trên ESP32 bật hoặc tắt**. Bạn hiểu **subscriber**, **callback**
và **executor** trên ESP32. Đây chính là cách robot nhận lệnh lái `/cmd_vel`.

## 2. Hiểu trước

Bài 7 là chiều **ESP32 → laptop** (publisher). Bài này là chiều ngược lại, **laptop → ESP32**
(subscriber):

```
 Laptop                                              ESP32
 ros2 topic pub /esp32/led ──► Agent ──UDP 8888──► subscriber ──► khi_nhan_lenh() ──► LED
       (Bool: true/false)                          (executor gọi callback)
```

**Ba thứ mới:**

| Thứ | Vai trò | Giống trong Python (Bài 6) |
|---|---|---|
| **Subscriber** | Đăng ký nghe topic `/esp32/led` | `create_subscription(...)` |
| **Callback** `khi_nhan_lenh()` | Hàm xử lý **một** phiếu vừa tới; bạn viết, nhưng không tự gọi | `khi_nhan(self, phieu)` |
| **Executor** | "Người trực tổng đài": kiểm tra có tin mới không, có thì gọi đúng callback | phần bên trong `rclpy.spin()` |

**Vì sao `rclc_executor_spin_some()` nằm trong `loop()`?** Python có `rclpy.spin()` chạy mãi. Trên
ESP32, `loop()` đã là vòng lặp mãi mãi, nên mỗi vòng chỉ cần quay executor **một lượt ngắn** (tối
đa 10 ms), rồi còn thời gian làm việc khác (Bài 2). Quên dòng này thì callback **không bao giờ**
được gọi.

**Phiếu `Bool`** chỉ có một ô `data` mang giá trị `true` hoặc `false`.

## 3. Làm

### 3.1. Tạo dự án

```bash
mkdir -p ~/hoc_esp32/bai08/src ~/hoc_esp32/bai08/include && cd ~/hoc_esp32/bai08
```

```bash
cp ~/hoc_esp32/bai07/platformio.ini .
```

```bash
cp ~/esp32-4wd-amr-ros2-humble/hoc/wifi_local.h include/
```

Gõ `src/main.cpp` theo [src/main.cpp](src/main.cpp). So với Bài 7: phần Wi-Fi và chờ Agent giống
hệt; phần mới là **subscriber, callback, executor**.

```bash
pio run
```

Lại mất 5–20 phút lần đầu, vì mỗi dự án có bản micro-ROS riêng trong thư mục `.pio`.

### 3.2. Chạy

**Terminal 1**: Agent (như Bài 7).

```bash
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

**Terminal 2**: nạp và xem log.

```bash
pio run -t upload && pio device monitor
```

Chờ dòng `Da vao ROS 2: ... dang nghe /esp32/led`.

**Terminal 3**: ra lệnh.

```bash
ros2 topic pub --once /esp32/led std_msgs/msg/Bool "{data: true}"
```

```bash
ros2 topic pub --once /esp32/led std_msgs/msg/Bool "{data: false}"
```

Gửi liên tục 2 lần mỗi giây (`-r 2`) để thấy ESP32 nhận đều đặn: bộ đếm `Lenh so ...` tăng mãi.
Dừng bằng `Ctrl+C`.

```bash
ros2 topic pub -r 2 /esp32/led std_msgs/msg/Bool "{data: true}"
```

## 4. Kết quả đúng

* Gửi `true`: LED sáng, terminal 2 in `Lenh so 1: LED BAT`.
* Gửi `false`: LED tắt, in `Lenh so 2: LED TAT`.
* `ros2 topic info /esp32/led` báo `Subscription count: 1` (chính là ESP32).

## 5. Nếu sai

| Hiện tượng | Nguyên nhân / cách sửa |
|---|---|
| Gửi lệnh mà ESP32 im lặng | ESP32 chưa vào ROS 2 (xem log terminal 2); sai tên topic (`/esp32/led`); quên `rclc_executor_spin_some` trong `loop()` |
| `ros2 topic pub` báo lỗi loại phiếu | Viết đúng `std_msgs/msg/Bool` và `"{data: true}"` (chữ thường, có dấu cách sau `:`) |
| Lệnh đầu tiên bị mất | `--once` gửi ngay khi vừa kết nối, có thể trước khi hai bên "bắt tay" xong: gửi lại lần nữa |
| Các lỗi Agent / Wi-Fi | Xem bảng ở Bài 7 |

## 6. Tự thử

1. Viết một node Python (Bài 6) phát `/esp32/led` xen kẽ `true` / `false` mỗi 0,5 giây, để LED
   nháy do **laptop** điều khiển.
2. **Chuẩn bị cho robot:** đổi sang nghe **`/cmd_vel`** (phiếu `geometry_msgs/msg/Twist`). LED sáng
   khi `linear.x > 0` (lệnh đi tới), tắt khi ngược lại. Rồi lái bằng bàn phím:
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard
   ```
   Nhấn `i` (đi tới) và `k` (dừng).
3. Callback chạy **bên trong** `rclc_executor_spin_some()`. Nếu trong callback có `delay(2000)`,
   chuyện gì xảy ra với các lệnh gửi liên tục?

<details>
<summary>Gợi ý đáp án</summary>

1. Như `noi.py`, đổi `String` thành `from std_msgs.msg import Bool`, topic `'/esp32/led'`, timer 0,5
   giây, và đảo `phieu.data = not phieu.data` mỗi lần.
2. Các chỗ cần đổi:
   ```cpp
   #include <geometry_msgs/msg/twist.h>
   geometry_msgs__msg__Twist phieu_nhan;
   void khi_nhan_lenh(const void* tin) {
     const geometry_msgs__msg__Twist* lenh = (const geometry_msgs__msg__Twist*)tin;
     digitalWrite(LED_PIN, lenh->linear.x > 0 ? HIGH : LOW);
     Serial.printf("cmd_vel: tien %.2f m/s, quay %.2f rad/s\n", lenh->linear.x, lenh->angular.z);
   }
   // trong setup():
   ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"
   ```
   Bạn vừa viết đúng phần **nhận lệnh lái** của robot.
3. ESP32 "đứng hình" 2 giây mỗi lệnh: các lệnh sau xếp hàng chờ hoặc bị bỏ, và ping tới Agent cũng
   trễ. **Callback phải làm thật nhanh rồi thoát.** Dự án robot chỉ chép lệnh vào biến chung trong
   callback; việc tính PID làm ở chỗ khác.
</details>

## 7. Liên hệ dự án

* `firmware_esp32/src/microros_task.cpp`: tìm `cmd_vel`. Dự án đăng ký subscriber
  `geometry_msgs/msg/Twist` trên `/cmd_vel`, và callback chỉ **lưu lệnh** cùng thời điểm nhận (để
  biết lệnh cũ hay mới). Đúng như đáp án tự thử 2 và 3.
* `firmware_esp32/src/control_task.cpp` đọc lệnh đã lưu, đổi `linear.x` / `angular.z` thành tốc độ
  từng bánh, rồi dùng PID điều khiển motor. Nếu quá 0,5 giây không có lệnh mới, xe tự dừng
  (`CMD_VEL_TIMEOUT_MS`).
