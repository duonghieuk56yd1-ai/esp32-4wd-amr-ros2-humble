// =============================================================================
//  amr_open_loop.h — Điều khiển bánh VÒNG HỞ (không encoder).
//
//  Dùng khi encoder chưa chạy (USE_WHEEL_ENCODERS 0): đổi vận tốc bánh muốn có
//  (rad/s) thẳng ra duty PWM theo mô hình tuyến tính có bù vùng chết:
//
//      |duty| = min_duty + (1 - min_duty) * |w| / full_speed      (kẹp <= max_duty)
//
//   * full_speed: tốc độ bánh (rad/s) khi duty = 1 lúc xe chạy trên sàn.
//   * min_duty  : duty nhỏ nhất làm bánh bắt đầu lăn (ma sát tĩnh + sụt áp L298N).
//  |w| rất nhỏ (< stop_speed) -> duty 0 (phanh), tránh motor ù mà không quay.
// =============================================================================
#pragma once

#include <cmath>

namespace amr {

struct OpenLoopModel {
  float full_speed = 10.0f;  // rad/s tại duty 1
  float min_duty = 0.3f;     // duty bắt đầu lăn
  float max_duty = 1.0f;     // kẹp đầu ra
  float stop_speed = 0.1f;   // |w| nhỏ hơn -> 0
};

// Vận tốc bánh muốn có (rad/s) -> duty trong [-max_duty, +max_duty].
inline float openLoopDuty(float target_rad_s, const OpenLoopModel& m) {
  if (!std::isfinite(target_rad_s) || !(m.full_speed > 0.0f)) return 0.0f;
  const float mag = std::fabs(target_rad_s);
  if (mag < m.stop_speed) return 0.0f;
  float duty = m.min_duty + (1.0f - m.min_duty) * mag / m.full_speed;
  if (duty > m.max_duty) duty = m.max_duty;
  return target_rad_s > 0.0f ? duty : -duty;
}

// Ngược lại: duty -> vận tốc bánh ước lượng (rad/s). Dùng cho odometry ước lượng.
inline float openLoopSpeed(float duty, const OpenLoopModel& m) {
  if (!std::isfinite(duty)) return 0.0f;
  const float mag = std::fabs(duty);
  if (mag <= m.min_duty || m.min_duty >= 1.0f) return 0.0f;
  const float speed = (mag - m.min_duty) / (1.0f - m.min_duty) * m.full_speed;
  return duty > 0.0f ? speed : -speed;
}

}  // namespace amr
