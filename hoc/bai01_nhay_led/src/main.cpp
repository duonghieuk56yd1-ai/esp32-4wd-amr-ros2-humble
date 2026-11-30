// Bài 1 — Nháy LED và in chữ ra máy tính qua Serial.
#include <Arduino.h>          // thư viện cơ bản: pinMode, digitalWrite, delay, Serial...

const int LED_PIN = 2;        // LED xanh trên board ESP32 DevKit nối với GPIO 2
int dem = 0;                  // biến đếm số lần nháy (nằm trong RAM, mất khi reset)

// setup() chạy MỘT LẦN khi ESP32 vừa bật hoặc vừa bấm nút EN.
void setup() {
  Serial.begin(115200);       // mở kênh nói chuyện qua cáp USB, tốc độ 115200 bit/giây
  pinMode(LED_PIN, OUTPUT);   // chân 2 là ngõ RA: ESP32 điều khiển mức điện áp của nó
  Serial.println("ESP32 da khoi dong!");
}

// loop() chạy LẶP LẠI MÃI MÃI sau setup().
void loop() {
  digitalWrite(LED_PIN, HIGH);  // mức 1 (3.3 V) -> đèn sáng
  delay(500);                   // đứng chờ 500 mili giây (không làm gì khác)
  digitalWrite(LED_PIN, LOW);   // mức 0 (0 V) -> đèn tắt
  delay(500);

  dem = dem + 1;
  Serial.print("Da nhay ");
  Serial.print(dem);
  Serial.println(" lan");       // println = in rồi xuống dòng
}
