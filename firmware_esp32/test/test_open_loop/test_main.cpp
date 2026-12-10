// Unit test: điều khiển bánh vòng hở (USE_WHEEL_ENCODERS 0).
// Chạy trên PC: pio test -e native -f test_open_loop
#include <unity.h>

#include <cmath>
#include <initializer_list>
#include <limits>

#include "amr_open_loop.h"

void setUp() {}
void tearDown() {}

namespace {

amr::OpenLoopModel model() {
  amr::OpenLoopModel m;
  m.full_speed = 10.0f;
  m.min_duty = 0.3f;
  m.max_duty = 1.0f;
  m.stop_speed = 0.1f;
  return m;
}

void test_zero_and_tiny_targets_brake() {
  const auto m = model();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, amr::openLoopDuty(0.0f, m));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, amr::openLoopDuty(0.05f, m));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, amr::openLoopDuty(-0.05f, m));
}

void test_linear_with_deadband() {
  const auto m = model();
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.3f + 0.7f * 0.5f, amr::openLoopDuty(5.0f, m));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, amr::openLoopDuty(10.0f, m));
  // Vừa qua ngưỡng dừng đã có ít nhất min_duty để bánh lăn được.
  TEST_ASSERT_TRUE(amr::openLoopDuty(0.2f, m) >= m.min_duty);
}

void test_symmetric_forward_reverse() {
  const auto m = model();
  for (float w : {0.5f, 2.73f, 7.0f}) {
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -amr::openLoopDuty(w, m), amr::openLoopDuty(-w, m));
  }
}

void test_clamped_to_max_duty() {
  auto m = model();
  m.max_duty = 0.8f;
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.8f, amr::openLoopDuty(50.0f, m));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.8f, amr::openLoopDuty(-50.0f, m));
}

void test_speed_is_inverse_of_duty() {
  const auto m = model();
  for (float w : {-8.0f, -2.73f, 0.5f, 1.82f, 6.0f}) {
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, w, amr::openLoopSpeed(amr::openLoopDuty(w, m), m));
  }
  TEST_ASSERT_EQUAL_FLOAT(0.0f, amr::openLoopSpeed(0.0f, m));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, amr::openLoopSpeed(0.2f, m));  // dưới min_duty: đứng yên
}

void test_invalid_inputs() {
  const auto m = model();
  const float nan = std::numeric_limits<float>::quiet_NaN();
  TEST_ASSERT_EQUAL_FLOAT(0.0f, amr::openLoopDuty(nan, m));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, amr::openLoopSpeed(nan, m));
  auto bad = m;
  bad.full_speed = 0.0f;
  TEST_ASSERT_EQUAL_FLOAT(0.0f, amr::openLoopDuty(3.0f, bad));
}

}  // namespace

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_zero_and_tiny_targets_brake);
  RUN_TEST(test_linear_with_deadband);
  RUN_TEST(test_symmetric_forward_reverse);
  RUN_TEST(test_clamped_to_max_duty);
  RUN_TEST(test_speed_is_inverse_of_duty);
  RUN_TEST(test_invalid_inputs);
  return UNITY_END();
}
