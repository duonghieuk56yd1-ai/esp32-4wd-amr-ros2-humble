// Bài 4 — ESP32 gửi tin nhắn qua Wi-Fi tới laptop bằng UDP.
#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>          // thư viện gửi/nhận gói UDP

#if __has_include("wifi_local.h")
#include "wifi_local.h"
#else
#error "Chua co wifi_local.h: vao thu muc hoc/ chay  cp wifi_local.h.example wifi_local.h  roi sua"
#endif

const int LED_PIN = 2;
const uint16_t CONG_LAPTOP = 9999;   // "số phòng" trên laptop mà chương trình nhận đang nghe

WiFiUDP udp;                  // đối tượng để gửi gói UDP
IPAddress ip_laptop;          // địa chỉ đích, chuyển từ chuỗi LAPTOP_IP
unsigned long lan_cuoi_gui = 0;
int so_tin = 0;

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  // Đổi chuỗi "192.168.1.100" thành địa chỉ IP; sai định dạng -> báo lỗi rồi dừng
  if (!ip_laptop.fromString(LAPTOP_IP)) {
    Serial.println("LAPTOP_IP sai dinh dang, sua lai wifi_local.h");
    while (true) delay(1000);
  }

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Dang ket noi Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {   // Bài 3 đã học: chờ tới khi vào mạng
    Serial.print(".");
    delay(300);
  }
  Serial.println();
  Serial.print("ESP32 co IP ");
  Serial.print(WiFi.localIP());
  Serial.print(" -> se gui toi laptop ");
  Serial.print(ip_laptop);
  Serial.print(":");
  Serial.println(CONG_LAPTOP);
  digitalWrite(LED_PIN, HIGH);
}

void loop() {
  unsigned long bay_gio = millis();
  if (bay_gio - lan_cuoi_gui < 1000) return;   // chưa đủ 1 giây thì thôi (Bài 2)
  lan_cuoi_gui = bay_gio;

  if (WiFi.status() != WL_CONNECTED) {
    Serial.println("Mat Wi-Fi, chua gui duoc");
    return;
  }

  so_tin = so_tin + 1;

  // Gửi 1 gói UDP = 3 bước: mở gói (địa chỉ + cổng đích) -> ghi nội dung -> gửi đi
  udp.beginPacket(ip_laptop, CONG_LAPTOP);
  udp.printf("Xin chao laptop! Tin so %d, ESP32 da chay %lu ms\n", so_tin, bay_gio);
  int ket_qua = udp.endPacket();   // 1 = đã đưa gói ra Wi-Fi; KHÔNG có nghĩa laptop đã nhận

  Serial.print("Gui tin so ");
  Serial.print(so_tin);
  Serial.println(ket_qua == 1 ? " -> da phat di" : " -> LOI khi gui");
}
