#include "motor_driver.h"

#include <Arduino.h>
#include <cmath>

#include "pinout.h"
#include "robot_config.h"

static_assert(MOTOR_MAX_DUTY > 0.0f && MOTOR_MAX_DUTY <= 1.0f, "MOTOR_MAX_DUTY phải trong (0, 1]");
static_assert(MOTOR_PWM_FREQ_HZ * (1UL << MOTOR_PWM_RES_BITS) <= 80000000UL,
              "LEDC: tần số x 2^bit vượt 80 MHz");

namespace {

void attachPwm(uint8_t pin, uint8_t channel) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS, channel);
#else
  ledcSetup(channel, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
  ledcAttachPin(pin, channel);
#endif
}

void writeChannel(uint8_t channel, uint32_t value) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel(channel, value);
#else
  ledcWrite(channel, value);
#endif
}

}  // namespace

void MotorDriverL298N::begin() {
  channels_[kLeft] = {MOTOR_PWM_CH_L_IN1, MOTOR_PWM_CH_L_IN2, MOTOR_LEFT_INVERTED != 0, 0.0f};
  channels_[kRight] = {MOTOR_PWM_CH_R_IN1, MOTOR_PWM_CH_R_IN2, MOTOR_RIGHT_INVERTED != 0, 0.0f};
  pwm_max_ = (1UL << MOTOR_PWM_RES_BITS) - 1UL;

  attachPwm(PIN_MOTOR_L_IN1, MOTOR_PWM_CH_L_IN1);
  attachPwm(PIN_MOTOR_L_IN2, MOTOR_PWM_CH_L_IN2);
  attachPwm(PIN_MOTOR_R_IN1, MOTOR_PWM_CH_R_IN1);
  attachPwm(PIN_MOTOR_R_IN2, MOTOR_PWM_CH_R_IN2);
  stop();
}

void MotorDriverL298N::setDuty(Side side, float duty) {
  Channel& ch = channels_[side];
  if (!std::isfinite(duty)) duty = 0.0f;
  if (duty > MOTOR_MAX_DUTY) duty = MOTOR_MAX_DUTY;
  if (duty < -MOTOR_MAX_DUTY) duty = -MOTOR_MAX_DUTY;
  ch.duty = duty;

  const float hw = ch.inverted ? -duty : duty;
  uint32_t value = static_cast<uint32_t>(lroundf(fabsf(hw) * static_cast<float>(pwm_max_)));
  if (value > pwm_max_) value = pwm_max_;
  // duty = 0 -> 2 chân IN cùng LOW -> phanh
  writeChannel(ch.ch_in1, hw >= 0.0f ? value : 0);
  writeChannel(ch.ch_in2, hw >= 0.0f ? 0 : value);
}

void MotorDriverL298N::stop() {
  for (Channel& ch : channels_) {
    writeChannel(ch.ch_in1, 0);
    writeChannel(ch.ch_in2, 0);
    ch.duty = 0.0f;
  }
}
