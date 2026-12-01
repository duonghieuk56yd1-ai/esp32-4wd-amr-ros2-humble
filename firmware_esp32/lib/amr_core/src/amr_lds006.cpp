#include "amr_lds006.h"

#include <math.h>
#include <string.h>

namespace amr {

namespace {

uint16_t readLe16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace

uint16_t lds006Checksum(const uint8_t* frame) {
  uint16_t sum = 0;
  for (size_t i = 0; i < kLds006FrameSize - 2; ++i) sum = static_cast<uint16_t>(sum + frame[i]);
  return sum;
}

bool lds006DecodeFrame(const uint8_t* frame, Lds006Frame& out) {
  if (frame == nullptr || frame[0] != kLds006Header || !lds006IndexValid(frame[1])) return false;
  if (lds006Checksum(frame) != readLe16(frame + 20)) return false;

  out.index = frame[1];
  out.speed = readLe16(frame + 2);
  for (uint8_t j = 0; j < kLds006PointsPerFrame; ++j) {
    out.distance_mm[j] = readLe16(frame + 4 + 4 * j);
    out.reflectivity[j] = readLe16(frame + 6 + 4 * j);
  }
  return true;
}

void Lds006Parser::resync() {
  size_t start = 1;
  while (start < len_ && buf_[start] != kLds006Header) ++start;
  len_ -= start;
  memmove(buf_, buf_ + start, len_);
}

bool Lds006Parser::push(uint8_t byte, Lds006Frame& out) {
  buf_[len_++] = byte;

  // Giữ bất biến: buf_[0] là 0xFA, buf_[1] (nếu có) là chỉ số hợp lệ.
  while (len_ > 0) {
    if (buf_[0] != kLds006Header) {
      resync();
      continue;
    }
    if (len_ >= 2 && !lds006IndexValid(buf_[1])) {
      resync();
      continue;
    }
    break;
  }

  if (len_ < kLds006FrameSize) return false;

  if (lds006DecodeFrame(buf_, out)) {
    ++frames_ok_;
    len_ = 0;
    return true;
  }
  ++checksum_errors_;
  resync();
  // Phần còn lại sau khi dời có thể đã là một gói hoàn chỉnh khác? Không thể: bộ
  // đệm còn < 22 byte. Các byte tiếp theo sẽ hoàn thiện nó.
  return false;
}

Lds006SpeedController::Lds006SpeedController(const Lds006SpeedConfig& config)
    : config_(config), integral_(config.start_duty), duty_(config.start_duty) {}

void Lds006SpeedController::reset() {
  integral_ = config_.start_duty;
  duty_ = config_.start_duty;
}

float Lds006SpeedController::update(float measured_speed, float dt_s) {
  if (!(measured_speed > 0.0f) || !(dt_s > 0.0f)) {
    // Chưa biết tốc độ: quay ở duty khởi động để LiDAR bắt đầu gửi dữ liệu.
    reset();
    return duty_;
  }
  const float error = config_.target - measured_speed;
  const float p = config_.kp * error;
  const float candidate = integral_ + config_.ki * error * dt_s;

  // Chống bão hoà tích phân: chỉ tích luỹ khi duty chưa chạm biên, hoặc khi sai
  // số đang kéo duty quay vào trong.
  const float unclamped = integral_ + p;
  const bool saturated_high = unclamped >= config_.duty_max && error > 0.0f;
  const bool saturated_low = unclamped <= config_.duty_min && error < 0.0f;
  if (!saturated_high && !saturated_low) {
    integral_ = clampf(candidate, config_.duty_min, config_.duty_max);
  }
  duty_ = clampf(integral_ + p, config_.duty_min, config_.duty_max);
  return duty_;
}

}  // namespace amr
