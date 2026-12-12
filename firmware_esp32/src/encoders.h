// =============================================================================
//  encoders.h — Đọc encoder quadrature bằng ngắt ngoài GPIO (CHANGE trên cả
//  kênh A và B, giải mã x4 bằng bảng trạng thái -> lọc được nảy cạnh).
// =============================================================================
#pragma once

#include <stdint.h>

class QuadratureEncoder {
 public:
  // Cấu hình chân + gắn ngắt. Gọi từ task chạy trên core muốn xử lý ngắt.
  void begin(uint8_t pin_a, uint8_t pin_b, bool inverted);

  // Chỉ dùng kênh A (kênh B hỏng): đếm mọi cạnh của A, mỗi cạnh 2 tick, chiều
  // theo setDirection() (lấy từ dấu lệnh motor). Không dùng cờ đảo chiều.
  void beginSingleChannel(uint8_t pin_a);

  // Chiều quay hiện tại cho chế độ một kênh (+1 tiến / -1 lùi). Bỏ qua ở chế độ 2 kênh.
  void setDirection(int8_t dir) { dir_ = dir < 0 ? -1 : 1; }
  int8_t direction() const { return dir_; }
  bool singleChannel() const { return single_; }

  // Số tick tích luỹ (đã áp dụng đảo chiều). Tràn sau 2^31 tick — dùng hiệu
  // số không dấu khi tính delta.
  int32_t count() const;

  // Số lần nhảy 2 trạng thái (mất cạnh) — nên luôn bằng 0.
  uint32_t errorCount() const { return errors_; }

 private:
  static void isr(void* arg);
  static void isrSingle(void* arg);

  volatile int32_t count_ = 0;
  volatile uint32_t errors_ = 0;
  volatile uint8_t state_ = 0;
  uint8_t pin_a_ = 0;
  uint8_t pin_b_ = 0;
  bool inverted_ = false;
  bool single_ = false;
  volatile int8_t dir_ = 1;
};
