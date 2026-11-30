// Bài 3 — Đưa ESP32 vào mạng Wi-Fi, đọc địa chỉ IP và độ mạnh sóng.
#include <Arduino.h>
#include <WiFi.h>             // thư viện Wi-Fi có sẵn của ESP32

// Tên Wi-Fi, mật khẩu: để trong file riêng, không viết thẳng vào code
#if __has_include("wifi_local.h")
#include "wifi_local.h"
#else
#error "Chua co wifi_local.h: vao thu muc hoc/ chay  cp wifi_local.h.example wifi_local.h  roi sua"
#endif

const int LED_PIN = 2;

unsigned long lan_cuoi_nhay = 0;
unsigned long lan_cuoi_in = 0;
bool den_sang = false;
bool da_ket_noi = false;      // để biết lúc VỪA kết nối / VỪA mất kết nối

// Đổi mã trạng thái Wi-Fi sang chữ dễ hiểu
const char* ten_trang_thai(wl_status_t s) {
  switch (s) {
    case WL_CONNECTED:      return "DA KET NOI";
    case WL_NO_SSID_AVAIL:  return "KHONG THAY MANG (sai ten? mang 5 GHz?)";
    case WL_CONNECT_FAILED: return "KET NOI THAT BAI (sai mat khau?)";
    case WL_DISCONNECTED:   return "CHUA KET NOI";
    case WL_IDLE_STATUS:    return "DANG CHO";
    default:                return "DANG THU...";
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  WiFi.mode(WIFI_STA);        // STA = "station": ESP32 làm thiết bị kết nối VÀO router
  WiFi.setSleep(false);       // tắt tiết kiệm điện Wi-Fi: phản hồi nhanh hơn (robot cần điều này)
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);   // bắt đầu kết nối; hàm này KHÔNG chờ xong

  Serial.print("Dang ket noi Wi-Fi: ");
  Serial.println(WIFI_SSID);
}

void loop() {
  unsigned long bay_gio = millis();
  bool ket_noi = (WiFi.status() == WL_CONNECTED);

  // ---- LED: nháy nhanh khi chưa có Wi-Fi, sáng liên tục khi đã có ----
  if (ket_noi) {
    digitalWrite(LED_PIN, HIGH);
  } else if (bay_gio - lan_cuoi_nhay >= 100) {
    lan_cuoi_nhay = bay_gio;
    den_sang = !den_sang;
    digitalWrite(LED_PIN, den_sang ? HIGH : LOW);
  }

  // ---- Báo đúng lúc trạng thái THAY ĐỔI ----
  if (ket_noi && !da_ket_noi) {
    Serial.println();
    Serial.println("=== DA VAO MANG WI-FI ===");
    Serial.print("IP cua ESP32   : ");
    Serial.println(WiFi.localIP());        // địa chỉ router cấp cho ESP32
    Serial.print("IP cua router  : ");
    Serial.println(WiFi.gatewayIP());
    Serial.print("Dia chi MAC    : ");
    Serial.println(WiFi.macAddress());     // "số CMND" của card Wi-Fi, không đổi
  }
  if (!ket_noi && da_ket_noi) {
    Serial.println("=== MAT WI-FI: ESP32 tu ket noi lai ===");
  }
  da_ket_noi = ket_noi;

  // ---- Mỗi 2 giây in trạng thái + độ mạnh sóng ----
  if (bay_gio - lan_cuoi_in >= 2000) {
    lan_cuoi_in = bay_gio;
    Serial.print("Trang thai: ");
    Serial.print(ten_trang_thai(WiFi.status()));
    if (ket_noi) {
      Serial.print(" | RSSI: ");
      Serial.print(WiFi.RSSI());           // độ mạnh sóng (dBm), càng gần 0 càng mạnh
      Serial.print(" dBm");
    }
    Serial.println();
  }
}
