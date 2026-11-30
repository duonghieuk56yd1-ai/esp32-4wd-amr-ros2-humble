// Bài 2 — Làm nhiều việc cùng lúc bằng millis() thay cho delay().
//
// Ba việc chạy "song song" trong cùng một loop():
//   Việc 1: nháy LED mỗi 500 ms
//   Việc 2: in thời gian đã chạy mỗi 2000 ms
//   Việc 3: đếm số lần nhấn nút BOOT, phản hồi NGAY khi nhấn
#include <Arduino.h>

const int LED_PIN = 2;        // LED xanh trên board
const int NUT_BOOT = 0;       // nút BOOT trên board nối GPIO 0; nhấn = mức LOW

// "Đồng hồ hẹn giờ" cho từng việc: thời điểm (ms) lần cuối việc đó được làm
unsigned long lan_cuoi_nhay = 0;
unsigned long lan_cuoi_in = 0;
unsigned long lan_cuoi_doi_nut = 0;

bool den_sang = false;
int nut_truoc = HIGH;         // trạng thái nút ở vòng loop() trước
int so_lan_nhan = 0;

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  // INPUT_PULLUP: bật điện trở kéo lên bên trong -> không nhấn = HIGH, nhấn (nối GND) = LOW
  pinMode(NUT_BOOT, INPUT_PULLUP);
  Serial.println("Bai 2: nhan nut BOOT tren board de dem");
}

void loop() {
  // millis() = số mili giây kể từ lúc ESP32 khởi động. Đọc MỘT lần đầu mỗi vòng.
  unsigned long bay_gio = millis();

  // ---- Việc 1: đã đủ 500 ms kể từ lần nháy trước chưa? ----
  if (bay_gio - lan_cuoi_nhay >= 500) {
    lan_cuoi_nhay = bay_gio;          // hẹn lại: lần sau tính từ bây giờ
    den_sang = !den_sang;             // đảo trạng thái: sáng -> tắt, tắt -> sáng
    digitalWrite(LED_PIN, den_sang ? HIGH : LOW);
  }

  // ---- Việc 2: đã đủ 2000 ms kể từ lần in trước chưa? ----
  if (bay_gio - lan_cuoi_in >= 2000) {
    lan_cuoi_in = bay_gio;
    Serial.print("Da chay ");
    Serial.print(bay_gio / 1000);
    Serial.println(" giay");
  }

  // ---- Việc 3: phát hiện đúng LÚC VỪA NHẤN nút ----
  int nut = digitalRead(NUT_BOOT);
  // Nút cơ học bị "dội": khi nhấn, tiếp điểm nảy vài lần trong vài ms.
  // Bỏ qua mọi thay đổi xảy ra trong vòng 30 ms sau lần đổi trước (chống dội).
  if (nut != nut_truoc && bay_gio - lan_cuoi_doi_nut >= 30) {
    lan_cuoi_doi_nut = bay_gio;
    if (nut == LOW) {                 // vừa chuyển HIGH -> LOW = vừa nhấn
      so_lan_nhan = so_lan_nhan + 1;
      Serial.print("Nhan nut lan thu ");
      Serial.println(so_lan_nhan);
    }
    nut_truoc = nut;
  }

  // Không có delay() nào: loop() chạy hàng chục nghìn lần mỗi giây,
  // mỗi lần chỉ kiểm tra "đến giờ chưa" rồi đi tiếp.
}
