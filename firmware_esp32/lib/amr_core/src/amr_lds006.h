// =============================================================================
//  amr_lds006.h — Giải mã LiDAR LDS-006 (LiDAR của robot hút bụi Ecovacs Deebot)
//  và điều tốc motor quét của nó. Logic thuần, test được trên PC.
//
//  GIAO THỨC (UART 115200 8N1, theo tài liệu dịch ngược cộng đồng):
//   * ESP32 gửi chuỗi "startlds$" -> LiDAR bắt đầu gửi dữ liệu.
//   * Motor quét KHÔNG tự điều tốc: cấp điện qua MOSFET, ESP32 băm xung PWM và
//     giữ trường "speed" trong gói quanh giá trị đích (Lds006SpeedController).
//   * Mỗi gói 22 byte, 4 điểm đo cách nhau 1°, 90 gói = 1 vòng 360°:
//
//     byte   nội dung
//     0      0xFA (đầu gói)
//     1      chỉ số 0xA0..0xF9: góc điểm đầu = (chỉ số - 0xA0) * 4 độ
//            0xFB: motor quay sai tốc độ -> 4 điểm trong gói không dùng được
//     2-3    speed (uint16 little-endian) ≈ vòng/phút × 100 (đo thật: 29900 ở 5,0 vòng/s)
//     4+4j   khoảng cách điểm j (uint16 LE, mm), j = 0..3, góc = góc đầu + j
//     6+4j   cường độ phản xạ điểm j (uint16 LE)
//     20-21  checksum (uint16 LE) = tổng cộng các byte 0..19
//
//   * Khoảng cách 0, 0x7777, 0x8888, 0x9999 = không có phản hồi.
//   * Theo driver STM32 của Aluminum-z (Laser-Radar-LDS-006-Drive-Test): trường speed
//     ở vài gói đầu/cuối vòng (0xA0..0xA5, 0xF4..0xF9) kém tin cậy, chỉ lấy speed từ
//     gói 0xA6..0xF3 (và 0xFB) để điều tốc.
//   * Gửi riêng 1 byte '$' (0x24) khi motor CHƯA quay: LiDAR gửi gói "đứng yên"
//     4 byte 0x5A 0xA5 + khoảng cách mm (BIG-endian, ngược với gói quay), mỗi khi
//     khoảng cách đổi. Dùng để thử đường truyền mà chưa cần motor.
// =============================================================================
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace amr {

constexpr size_t kLds006FrameSize = 22;
constexpr uint8_t kLds006Header = 0xFA;
constexpr uint8_t kLds006FirstIndex = 0xA0;
constexpr uint8_t kLds006LastIndex = 0xF9;     // 0xA0 + 89
constexpr uint8_t kLds006SpeedErrorIndex = 0xFB;
constexpr uint8_t kLds006PointsPerFrame = 4;
constexpr uint8_t kLds006FramesPerRev = kLds006LastIndex - kLds006FirstIndex + 1;  // 90
constexpr uint32_t kLds006Baud = 115200;
constexpr char kLds006StartCommand[] = "startlds$";
constexpr char kLds006StopCommand[] = "stoplds$";

struct Lds006Frame {
  uint8_t index = 0;
  uint16_t speed = 0;
  uint16_t distance_mm[kLds006PointsPerFrame] = {0, 0, 0, 0};
  uint16_t reflectivity[kLds006PointsPerFrame] = {0, 0, 0, 0};

  // Motor quay sai tốc độ: gói chỉ có speed, không có điểm đo.
  bool speedError() const { return index == kLds006SpeedErrorIndex; }
  // Số thứ tự gói trong vòng quét, 0..89.
  uint8_t sector() const { return static_cast<uint8_t>(index - kLds006FirstIndex); }
  // Góc (độ, quy ước gốc của LiDAR) của điểm j trong gói.
  float angleDeg(uint8_t j) const {
    return static_cast<float>(sector()) * 4.0f + static_cast<float>(j);
  }
};

// Chỉ số hợp lệ ở byte 1: 0xA0..0xF9 hoặc 0xFB.
constexpr bool lds006IndexValid(uint8_t index) {
  return (index >= kLds006FirstIndex && index <= kLds006LastIndex) ||
         index == kLds006SpeedErrorIndex;
}

// Khoảng cách là một phép đo thật (không phải mã "không có phản hồi").
constexpr bool lds006DistanceValid(uint16_t mm) {
  return mm != 0 && mm != 0x7777 && mm != 0x8888 && mm != 0x9999;
}

// Gói có trường speed đáng tin để điều tốc (0xA6..0xF3, hoặc 0xFB báo sai tốc độ).
constexpr uint8_t kLds006SpeedSampleFirst = 0xA6;
constexpr uint8_t kLds006SpeedSampleLast = 0xF3;
constexpr bool lds006SpeedSampleTrusted(uint8_t index) {
  return (index >= kLds006SpeedSampleFirst && index <= kLds006SpeedSampleLast) ||
         index == kLds006SpeedErrorIndex;
}

// Tổng cộng 20 byte đầu (byte 0..19), lấy 16 bit thấp.
uint16_t lds006Checksum(const uint8_t* frame);

// Giải mã 1 gói đủ 22 byte. false nếu sai đầu gói, sai chỉ số hoặc sai checksum.
bool lds006DecodeFrame(const uint8_t* frame, Lds006Frame& out);

// Ghép gói từ luồng byte UART, tự bắt lại đầu gói khi lệch hoặc gặp gói hỏng.
class Lds006Parser {
 public:
  // Đưa vào 1 byte. Trả về true khi vừa nhận xong 1 gói hợp lệ (ghi vào out).
  bool push(uint8_t byte, Lds006Frame& out);
  void reset() { len_ = 0; }

  uint32_t framesOk() const { return frames_ok_; }
  uint32_t checksumErrors() const { return checksum_errors_; }

 private:
  // Bỏ byte đầu bộ đệm rồi dời phần còn lại tới 0xFA kế tiếp (nếu có).
  void resync();

  uint8_t buf_[kLds006FrameSize] = {};
  size_t len_ = 0;
  uint32_t frames_ok_ = 0;
  uint32_t checksum_errors_ = 0;
};

// Gói "đứng yên" 0x5A 0xA5 <mm cao> <mm thấp> (sau lệnh '$', motor chưa quay).
class Lds006StillParser {
 public:
  // true khi vừa nhận đủ 1 gói; mm = khoảng cách (mm).
  bool push(uint8_t byte, uint16_t& mm) {
    switch (state_) {
      case 0: state_ = byte == 0x5A ? 1 : 0; return false;
      case 1: state_ = byte == 0xA5 ? 2 : (byte == 0x5A ? 1 : 0); return false;
      case 2: high_ = byte; state_ = 3; return false;
      default:
        mm = static_cast<uint16_t>((static_cast<uint16_t>(high_) << 8) | byte);
        state_ = 0;
        return true;
    }
  }

 private:
  uint8_t state_ = 0;
  uint8_t high_ = 0;
};

// Phát hiện hết 1 vòng quét: số thứ tự gói giảm (89 -> 0) nghĩa là vừa sang vòng mới.
class Lds006RevolutionDetector {
 public:
  // Gọi với mỗi gói có điểm đo (không phải speedError). true = gói này mở đầu vòng mới.
  bool newRevolution(uint8_t sector) {
    const bool wrapped = have_last_ && sector < last_sector_;
    last_sector_ = sector;
    have_last_ = true;
    return wrapped;
  }
  void reset() { have_last_ = false; }

 private:
  uint8_t last_sector_ = 0;
  bool have_last_ = false;
};

struct Lds006SpeedConfig {
  // Đích cho trường speed. Cộng đồng đo được LiDAR chỉ gửi điểm đo khi speed
  // nằm khoảng 21500..23750; đặt giữa khoảng đó (~3,8 vòng/s). Máy thật đã thử vẫn gửi
  // điểm đo ở 29900 (5 vòng/s): nếu máy bạn cũng vậy, đích nào trong khoảng này đều được.
  float target = 22600.0f;
  float kp = 4e-6f;          // duty / đơn vị speed
  float ki = 2e-5f;          // duty / (đơn vị speed * s)
  float duty_min = 0.10f;
  float duty_max = 0.80f;
  float start_duty = 0.35f;  // duty khi chưa biết tốc độ (mới bật, hoặc mất dữ liệu)
};

// Bộ PI giữ tốc độ motor quét. Thành phần I chính là duty "nền", khởi đầu ở start_duty.
class Lds006SpeedController {
 public:
  explicit Lds006SpeedController(const Lds006SpeedConfig& config = Lds006SpeedConfig());

  // measured_speed: trường speed mới nhất; <= 0 hoặc NaN = chưa có/mất dữ liệu.
  // Trả về duty 0..1 cho PWM của MOSFET.
  float update(float measured_speed, float dt_s);
  void reset();
  float duty() const { return duty_; }
  const Lds006SpeedConfig& config() const { return config_; }

 private:
  Lds006SpeedConfig config_;
  float integral_;
  float duty_;
};

}  // namespace amr
