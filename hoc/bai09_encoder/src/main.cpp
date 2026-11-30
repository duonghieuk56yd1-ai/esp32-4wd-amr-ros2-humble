// Bài 9 — Đếm xung encoder quadrature bằng NGẮT (interrupt).
//
// Nối dây (giả lập encoder bánh TRÁI của robot bằng 2 sợi dây):
//   kênh A = GPIO 18 (D18), kênh B = GPIO 19 (D19)
//   chạm chân xuống GND = mức 0; không chạm = mức 1 (nhờ điện trở kéo lên bên trong)
#include <Arduino.h>

const int CHAN_A = 18;
const int CHAN_B = 19;
const int TICK_MOI_VONG = 374 * 4;   // encoder JGA25-370: 374 xung/vòng bánh x 4 cạnh = 1496

// Bảng giải mã: chỉ số = trạng_thái_cũ * 4 + trạng_thái_mới, với trạng thái = A*2 + B (0..3).
//   +1 = quay tới, -1 = quay lui, 0 = không đổi, 2 = nhảy 2 bước (mất cạnh -> lỗi)
// Chiều tới: 00 -> 01 -> 11 -> 10 -> 00   (B đổi trước A)
const int8_t BANG[16] = {
  //  mới: 00  01  10  11
          0, +1, -1,  2,   // cũ 00
         -1,  0,  2, +1,   // cũ 01
         +1,  2,  0, -1,   // cũ 10
          2, -1, +1,  0,   // cũ 11
};

// "volatile": biến bị thay đổi trong hàm ngắt, bảo trình biên dịch luôn đọc lại từ RAM
volatile long dem = 0;          // số tick (có dấu: âm = quay lui)
volatile long so_loi = 0;       // số lần mất cạnh
volatile uint8_t trang_thai = 3;

// HÀM NGẮT: chạy NGAY khi chân A hoặc B đổi mức, chen ngang mọi việc đang làm trong loop().
// Phải thật ngắn. IRAM_ATTR = đặt hàm trong RAM nhanh để phản ứng kịp.
void IRAM_ATTR khi_chan_doi() {
  uint8_t moi = (digitalRead(CHAN_A) << 1) | digitalRead(CHAN_B);
  int8_t buoc = BANG[trang_thai * 4 + moi];
  if (buoc == 2) {
    so_loi++;
  } else {
    dem += buoc;
  }
  trang_thai = moi;
}

unsigned long lan_cuoi_in = 0;
long dem_lan_truoc = 0;
uint8_t ab_lan_truoc = 255;

void setup() {
  Serial.begin(115200);
  pinMode(CHAN_A, INPUT_PULLUP);   // không chạm = 1, chạm GND = 0 (như nút BOOT, Bài 2)
  pinMode(CHAN_B, INPUT_PULLUP);
  trang_thai = (digitalRead(CHAN_A) << 1) | digitalRead(CHAN_B);

  // Gắn hàm ngắt vào CẢ HAI chân, gọi mỗi khi chân ĐỔI mức (lên hoặc xuống) -> giải mã x4
  attachInterrupt(digitalPinToInterrupt(CHAN_A), khi_chan_doi, CHANGE);
  attachInterrupt(digitalPinToInterrupt(CHAN_B), khi_chan_doi, CHANGE);

  Serial.println("Bai 9: cham D19 (B) -> cham D18 (A) -> nha D19 -> nha D18 = +4 tick");
}

void loop() {
  unsigned long bay_gio = millis();

  // In ngay khi mức A/B thay đổi, để thấy từng bước 11 -> 10 -> 00 -> 01 -> 11
  uint8_t ab = (digitalRead(CHAN_A) << 1) | digitalRead(CHAN_B);
  if (ab != ab_lan_truoc) {
    ab_lan_truoc = ab;
    Serial.printf("A=%d B=%d | tick=%ld | loi=%ld\n", ab >> 1, ab & 1, dem, so_loi);
  }

  // Mỗi giây: nếu tick thay đổi thì đổi ra góc quay bánh và quãng đường
  if (bay_gio - lan_cuoi_in >= 1000) {
    lan_cuoi_in = bay_gio;
    long d = dem;                  // chép ra biến thường một lần (dem có thể đổi bất cứ lúc nào)
    if (d != dem_lan_truoc) {
      dem_lan_truoc = d;
      float goc_do = d * 360.0f / TICK_MOI_VONG;
      float quang_duong_mm = d * 2.0f * PI * 32.5f / TICK_MOI_VONG;   // bánh bán kính 32,5 mm
      Serial.printf("  => %ld tick = banh quay %.2f do = lan %.2f mm\n", d, goc_do, quang_duong_mm);
    }
  }
}
