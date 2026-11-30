// Bài 7 — ESP32 gửi một con số đếm vào ROS 2 qua micro-ROS Agent.
//
// Trên laptop: topic /esp32/dem (std_msgs/msg/Int32), 1 lần mỗi giây.
#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>     // micro-ROS cho PlatformIO (transport Wi-Fi)

#include <rcl/rcl.h>                  // rcl  = thư viện lõi của ROS 2 (viết bằng C)
#include <rclc/rclc.h>                // rclc = các hàm tiện ích để dùng rcl dễ hơn
#include <rmw_microros/rmw_microros.h>  // rmw_uros_ping_agent: hỏi "Agent có đó không?"
#include <std_msgs/msg/int32.h>       // loại phiếu Int32: chỉ có một ô số nguyên "data"

#if __has_include("wifi_local.h")
#include "wifi_local.h"
#else
#error "Chua co wifi_local.h: vao thu muc hoc/ chay  cp wifi_local.h.example wifi_local.h  roi sua"
#endif

const int LED_PIN = 2;
const uint16_t CONG_AGENT = 8888;     // cổng micro-ROS Agent đang nghe trên laptop

// Các "đồ vật" của micro-ROS. Khai báo ngoài hàm để sống suốt chương trình.
rcl_allocator_t allocator;            // bộ cấp phát bộ nhớ
rclc_support_t support;               // phiên làm việc với Agent
rcl_node_t node;                      // node "esp32_bai7"
rcl_publisher_t publisher;            // cái loa phát lên /esp32/dem
std_msgs__msg__Int32 phieu;           // phiếu sẽ gửi

unsigned long lan_cuoi_gui = 0;
unsigned long lan_cuoi_ping = 0;
int so_lan_ping_hong = 0;

// Hàm micro-ROS trả về mã lỗi; khác RCL_RET_OK nghĩa là hỏng -> báo rồi khởi động lại ESP32.
void kiem_tra(rcl_ret_t ket_qua, const char* viec) {
  if (ket_qua != RCL_RET_OK) {
    Serial.printf("LOI khi %s (ma %d) -> khoi dong lai sau 2 giay\n", viec, (int)ket_qua);
    delay(2000);
    ESP.restart();
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  // ---- 1. Wi-Fi + địa chỉ Agent ----
  // Hàm này tự WiFi.begin() và CHỜ tới khi vào mạng (Bài 3), rồi ghi nhớ IP:cổng của Agent.
  IPAddress ip_agent;
  ip_agent.fromString(LAPTOP_IP);
  char ssid[] = WIFI_SSID;            // thư viện cần mảng char sửa được, không nhận chuỗi hằng
  char mat_khau[] = WIFI_PASSWORD;
  Serial.printf("Dang vao Wi-Fi %s ...\n", ssid);
  set_microros_wifi_transports(ssid, mat_khau, ip_agent, CONG_AGENT);
  Serial.print("Wi-Fi OK, IP ESP32: ");
  Serial.println(WiFi.localIP());

  // ---- 2. Chờ Agent: không có Agent thì ESP32 không vào được ROS 2 ----
  Serial.printf("Dang tim Agent tai %s:%u ", LAPTOP_IP, CONG_AGENT);
  while (rmw_uros_ping_agent(500, 1) != RMW_RET_OK) {   // chờ tối đa 500 ms, thử 1 lần
    Serial.print(".");
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));       // nháy chậm = đang chờ Agent
  }
  Serial.println(" thay roi!");

  // ---- 3. Tạo node và publisher: giống hệt noi.py ở Bài 6, nhưng viết bằng C ----
  allocator = rcl_get_default_allocator();
  kiem_tra(rclc_support_init(&support, 0, NULL, &allocator), "mo phien voi Agent");
  kiem_tra(rclc_node_init_default(&node, "esp32_bai7", "", &support), "tao node");
  kiem_tra(rclc_publisher_init_default(
               &publisher, &node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),   // loại phiếu: Int32
               "esp32/dem"),                                        // tên topic
           "tao publisher");

  phieu.data = 0;
  digitalWrite(LED_PIN, HIGH);        // sáng liên tục = đã vào ROS 2
  Serial.println("Da vao ROS 2: node /esp32_bai7, phat /esp32/dem moi giay");
}

void loop() {
  unsigned long bay_gio = millis();

  // ---- Mỗi giây phát một phiếu (millis, Bài 2) ----
  if (bay_gio - lan_cuoi_gui >= 1000) {
    lan_cuoi_gui = bay_gio;
    phieu.data = phieu.data + 1;
    rcl_ret_t kq = rcl_publish(&publisher, &phieu, NULL);
    Serial.printf("Phat /esp32/dem = %ld %s\n", (long)phieu.data, kq == RCL_RET_OK ? "" : "(LOI)");
  }

  // ---- Mỗi 2 giây hỏi thăm Agent; mất 3 lần liên tiếp -> khởi động lại để kết nối lại ----
  // (UDP không báo khi người nhận biến mất, Bài 4 - nên phải tự hỏi.)
  if (bay_gio - lan_cuoi_ping >= 2000) {
    lan_cuoi_ping = bay_gio;
    if (rmw_uros_ping_agent(200, 1) == RMW_RET_OK) {
      so_lan_ping_hong = 0;
    } else if (++so_lan_ping_hong >= 3) {
      Serial.println("Mat Agent -> khoi dong lai de ket noi lai");
      ESP.restart();
    }
  }
}
