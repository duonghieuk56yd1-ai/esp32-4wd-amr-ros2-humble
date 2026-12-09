#include "motor_driver.h"

#include <Arduino.h>
#include <cmath>

#include "pinout.h"
#include "robot_config.h"

static_assert(MOTOR_MAX_DUTY > 0.0f && MOTOR_MAX_DUTY <= 1.0f, "MOTOR_MAX_DUTY phải trong (0, 1]");
static_assert(MOTOR_PWM_FREQ_HZ * (1UL << MOTOR_PWM_RES_BITS) <= 80000000UL,
              "LEDC: tần số x 2^bit vượt 80 MHz");

#ifndef MOTOR_PWM_ON_IN_PINS
#define MOTOR_PWM_ON_IN_PINS 0
#endif

namespace {
void attachPwm(uint8_t pin, uint8_t channel) {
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

void MotorDriverTB6612::begin() {
  // STBY xuống LOW trước tiên để motor chắc chắn đứng yên
  pinMode(PIN_MOTOR_STBY, OUTPUT);
  digitalWrite(PIN_MOTOR_STBY, LOW);
  standby_ = true;

#if MOTOR_PWM_ON_IN_PINS
  constexpr uint8_t kLeftIn2Ch = MOTOR_PWM_CH_LEFT_IN2;
  constexpr uint8_t kRightIn2Ch = MOTOR_PWM_CH_RIGHT_IN2;
#else
  constexpr uint8_t kLeftIn2Ch = 0;  // không dùng
  constexpr uint8_t kRightIn2Ch = 0;
#endif
  channels_[kLeft] = {PIN_MOTOR_L_IN1, PIN_MOTOR_L_IN2, PIN_MOTOR_L_PWM, MOTOR_PWM_CH_LEFT,
                      kLeftIn2Ch, MOTOR_LEFT_INVERTED != 0, 0.0f};
  channels_[kRight] = {PIN_MOTOR_R_IN1, PIN_MOTOR_R_IN2, PIN_MOTOR_R_PWM, MOTOR_PWM_CH_RIGHT,
                       kRightIn2Ch, MOTOR_RIGHT_INVERTED != 0, 0.0f};
  pwm_max_ = (1UL << MOTOR_PWM_RES_BITS) - 1UL;

  for (Channel& ch : channels_) {
    pinMode(ch.in1, OUTPUT);
    pinMode(ch.in2, OUTPUT);
    digitalWrite(ch.in1, LOW);
    digitalWrite(ch.in2, LOW);
#if MOTOR_PWM_ON_IN_PINS
    // Băm xung thẳng trên IN1/IN2; chân PWM riêng (GPIO 25/16) bỏ trống.
    attachPwm(ch.in1, ch.ledc_channel);
    attachPwm(ch.in2, ch.ledc_channel_in2);
    writeChannel(ch.ledc_channel_in2, 0);
#else
    attachPwm(ch.pwm_pin, ch.ledc_channel);
#endif
    writePwm(ch, 0);
  }
}

void MotorDriverTB6612::writePwm(const Channel& ch, uint32_t value) {
  writeChannel(ch.ledc_channel, value);
}

void MotorDriverTB6612::setStandby(bool standby) {
  if (standby_ != standby) {
    digitalWrite(PIN_MOTOR_STBY, standby ? LOW : HIGH);
    standby_ = standby;
  }
}

void MotorDriverTB6612::setDuty(Side side, float duty) {
  Channel& ch = channels_[side];
  if (!std::isfinite(duty)) duty = 0.0f;
  if (duty > MOTOR_MAX_DUTY) duty = MOTOR_MAX_DUTY;
  if (duty < -MOTOR_MAX_DUTY) duty = -MOTOR_MAX_DUTY;
  ch.duty = duty;

  const float hw = ch.inverted ? -duty : duty;
  const uint32_t counts = static_cast<uint32_t>(lroundf(fabsf(hw) * static_cast<float>(pwm_max_)));
  const uint32_t value = counts > pwm_max_ ? pwm_max_ : counts;
#if MOTOR_PWM_ON_IN_PINS
  // duty = 0 -> 2 chân IN cùng LOW -> L298N phanh
  writeChannel(ch.ledc_channel, hw >= 0.0f ? value : 0);
  writeChannel(ch.ledc_channel_in2, hw >= 0.0f ? 0 : value);
#else
  // duty = 0 -> PWM = 0 -> TB6612 phanh ngắn mạch (giữ bánh đứng yên)
  digitalWrite(ch.in1, hw >= 0.0f ? HIGH : LOW);
  digitalWrite(ch.in2, hw >= 0.0f ? LOW : HIGH);
  writePwm(ch, value);
#endif
  setStandby(false);
}

void MotorDriverTB6612::brake() {
  for (Channel& ch : channels_) {
    writePwm(ch, 0);
#if MOTOR_PWM_ON_IN_PINS
    writeChannel(ch.ledc_channel_in2, 0);  // EN luôn H: IN1 = IN2 = L -> phanh
#else
    digitalWrite(ch.in1, HIGH);
    digitalWrite(ch.in2, HIGH);
#endif
    ch.duty = 0.0f;
  }
  setStandby(false);  // phanh cần STBY = HIGH
}

void MotorDriverTB6612::standby() {
  for (Channel& ch : channels_) {
    writePwm(ch, 0);
#if MOTOR_PWM_ON_IN_PINS
    // EN bị jumper giữ H nên không nhả trôi được: 2 chân IN cùng L = phanh.
    writeChannel(ch.ledc_channel_in2, 0);
#else
    digitalWrite(ch.in1, LOW);
    digitalWrite(ch.in2, LOW);
#endif
    ch.duty = 0.0f;
  }
  setStandby(true);
}
