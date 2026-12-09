// =============================================================================
//  motor_driver.h — Driver L298N 2 kênh, GIỮ jumper ENA/ENB (EN luôn bật).
//  ESP32 băm xung PWM (LEDC) thẳng trên IN1..IN4:
//
//    IN1  IN2  | Kết quả (EN = H nhờ jumper)
//    PWM   L   | quay thuận, pha tắt của xung = phanh
//     L   PWM  | quay nghịch
//     L    L   | phanh (L298N không nhả trôi được khi EN luôn bật)
// =============================================================================
#pragma once

#include <stdint.h>

class MotorDriverL298N {
 public:
  enum Side : uint8_t { kLeft = 0, kRight = 1 };

  // Gắn PWM vào 4 chân IN, đưa về 0 (motor đứng yên). Gọi sớm nhất có thể.
  void begin();

  // duty -1..+1 (dương = bánh lăn tới sau khi áp dụng đảo chiều). 0 = phanh.
  void setDuty(Side side, float duty);

  // Dừng cả 2 motor (IN1 = IN2 = 0 -> phanh).
  void stop();

  float duty(Side side) const { return channels_[side].duty; }

 private:
  struct Channel {
    uint8_t ch_in1;  // kênh LEDC của chân IN1 (IN3)
    uint8_t ch_in2;  // kênh LEDC của chân IN2 (IN4)
    bool inverted;
    float duty;
  };

  Channel channels_[2] = {};
  uint32_t pwm_max_ = 0;
};
