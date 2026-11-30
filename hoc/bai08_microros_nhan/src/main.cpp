// Bài 8 — ESP32 nhận lệnh từ ROS 2: bật/tắt LED qua topic /esp32/led (std_msgs/msg/Bool).
#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>            // executor: "người trực tổng đài" gọi callback khi có tin
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/bool.h>        // loại phiếu Bool: một ô "data" đúng/sai

#if __has_include("wifi_local.h")
#include "wifi_local.h"
#else
#error "Chua co wifi_local.h: vao thu muc hoc/ chay  cp wifi_local.h.example wifi_local.h  roi sua"
#endif

const int LED_PIN = 2;
const uint16_t CONG_AGENT = 8888;

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_subscription_t subscriber;        // cái radio nghe /esp32/led
std_msgs__msg__Bool phieu_nhan;       // chỗ để micro-ROS chép phiếu vừa nhận vào
rclc_executor_t executor;

unsigned long lan_cuoi_ping = 0;
int so_lan_ping_hong = 0;
int so_lenh = 0;

void kiem_tra(rcl_ret_t ket_qua, const char* viec) {
  if (ket_qua != RCL_RET_OK) {
    Serial.printf("LOI khi %s (ma %d) -> khoi dong lai sau 2 giay\n", viec, (int)ket_qua);
    delay(2000);
    ESP.restart();
  }
}

// CALLBACK: mình không tự gọi hàm này. Executor gọi nó mỗi khi có phiếu mới trên /esp32/led
// (giống khi_nhan() trong nghe.py ở Bài 6).
void khi_nhan_lenh(const void* tin) {
  const std_msgs__msg__Bool* lenh = (const std_msgs__msg__Bool*)tin;
  so_lenh = so_lenh + 1;
  digitalWrite(LED_PIN, lenh->data ? HIGH : LOW);
  Serial.printf("Lenh so %d: LED %s\n", so_lenh, lenh->data ? "BAT" : "TAT");
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  // ---- 1. Wi-Fi + địa chỉ Agent (giống Bài 7) ----
  IPAddress ip_agent;
  ip_agent.fromString(LAPTOP_IP);
  char ssid[] = WIFI_SSID;
  char mat_khau[] = WIFI_PASSWORD;
  Serial.printf("Dang vao Wi-Fi %s ...\n", ssid);
  set_microros_wifi_transports(ssid, mat_khau, ip_agent, CONG_AGENT);
  Serial.print("Wi-Fi OK, IP ESP32: ");
  Serial.println(WiFi.localIP());

  // ---- 2. Chờ Agent ----
  Serial.printf("Dang tim Agent tai %s:%u ", LAPTOP_IP, CONG_AGENT);
  while (rmw_uros_ping_agent(500, 1) != RMW_RET_OK) {
    Serial.print(".");
  }
  Serial.println(" thay roi!");

  // ---- 3. Node + subscriber ----
  allocator = rcl_get_default_allocator();
  kiem_tra(rclc_support_init(&support, 0, NULL, &allocator), "mo phien voi Agent");
  kiem_tra(rclc_node_init_default(&node, "esp32_bai8", "", &support), "tao node");
  kiem_tra(rclc_subscription_init_default(
               &subscriber, &node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),   // loại phiếu: Bool
               "esp32/led"),                                       // tên topic
           "tao subscriber");

  // ---- 4. Executor: đăng ký "khi có tin trên subscriber -> gọi khi_nhan_lenh" ----
  // Số 1 = executor quản lý 1 thứ (1 subscriber). Thêm subscriber/timer thì tăng số này.
  kiem_tra(rclc_executor_init(&executor, &support.context, 1, &allocator), "tao executor");
  kiem_tra(rclc_executor_add_subscription(&executor, &subscriber, &phieu_nhan,
                                          &khi_nhan_lenh, ON_NEW_DATA),
           "gan callback");

  Serial.println("Da vao ROS 2: node /esp32_bai8, dang nghe /esp32/led");
}

void loop() {
  // "Quay" executor: xem có tin mới không, có thì gọi callback. Chờ tối đa 10 ms.
  // Giống rclpy.spin() ở Bài 6, nhưng chỉ quay MỘT lượt rồi trả lại cho loop().
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

  // Hỏi thăm Agent mỗi 2 giây (giống Bài 7)
  unsigned long bay_gio = millis();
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
