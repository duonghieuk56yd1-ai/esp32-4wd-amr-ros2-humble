// Unit test: giải mã gói LiDAR LDS-006 và bộ PI điều tốc motor quét.
// Chạy trên PC: pio test -e native -f test_lds006
#include <unity.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "amr_lds006.h"
#include "amr_scan_packet.h"

void setUp() {}
void tearDown() {}

namespace {

// Tạo 1 gói 22 byte đúng định dạng (checksum tự tính).
std::vector<uint8_t> makeFrame(uint8_t index, uint16_t speed, const uint16_t dist[4],
                               const uint16_t refl[4]) {
  std::vector<uint8_t> f(amr::kLds006FrameSize, 0);
  f[0] = 0xFA;
  f[1] = index;
  f[2] = static_cast<uint8_t>(speed & 0xFF);
  f[3] = static_cast<uint8_t>(speed >> 8);
  for (int j = 0; j < 4; ++j) {
    f[4 + 4 * j] = static_cast<uint8_t>(dist[j] & 0xFF);
    f[5 + 4 * j] = static_cast<uint8_t>(dist[j] >> 8);
    f[6 + 4 * j] = static_cast<uint8_t>(refl[j] & 0xFF);
    f[7 + 4 * j] = static_cast<uint8_t>(refl[j] >> 8);
  }
  uint16_t sum = 0;
  for (int i = 0; i < 20; ++i) sum = static_cast<uint16_t>(sum + f[i]);
  f[20] = static_cast<uint8_t>(sum & 0xFF);
  f[21] = static_cast<uint8_t>(sum >> 8);
  return f;
}

const uint16_t kDist[4] = {1000, 0x7777, 2500, 150};
const uint16_t kRefl[4] = {300, 0, 45, 1};

// Cho cả chuỗi byte qua parser, gom các gói nhận được.
std::vector<amr::Lds006Frame> feed(amr::Lds006Parser& parser, const std::vector<uint8_t>& bytes) {
  std::vector<amr::Lds006Frame> frames;
  amr::Lds006Frame f;
  for (uint8_t b : bytes) {
    if (parser.push(b, f)) frames.push_back(f);
  }
  return frames;
}

// Mô hình motor bậc 1: speed tiến tới gain*duty với hằng số thời gian tau.
float simulate(amr::Lds006SpeedController& c, float gain, float tau_s, float seconds) {
  const float dt = 0.05f;
  float speed = 0.0f;
  for (float t = 0.0f; t < seconds; t += dt) {
    // Dưới ~10000 LiDAR chưa gửi gói -> controller không biết tốc độ.
    const float measured = speed > 10000.0f ? speed : NAN;
    const float duty = c.update(measured, dt);
    speed += (gain * duty - speed) * (dt / tau_s);
  }
  return speed;
}

}  // namespace

void test_lds006_decode_known_frame() {
  // Gói ghi tay: góc đầu 8° (0xA2), speed 22600 (0x5848), điểm 0 = 1000 mm.
  const uint8_t raw[22] = {0xFA, 0xA2, 0x48, 0x58, 0xE8, 0x03, 0x2C, 0x01, 0x77, 0x77, 0x00,
                           0x00, 0xC4, 0x09, 0x2D, 0x00, 0x96, 0x00, 0x01, 0x00, 0x00, 0x00};
  uint8_t frame[22];
  memcpy(frame, raw, sizeof(raw));
  const uint16_t sum = amr::lds006Checksum(frame);
  frame[20] = static_cast<uint8_t>(sum & 0xFF);
  frame[21] = static_cast<uint8_t>(sum >> 8);
  TEST_ASSERT_EQUAL_UINT16(0x05D3, sum);  // tính độc lập bằng Python: sum(byte 0..19) & 0xFFFF

  amr::Lds006Frame f;
  TEST_ASSERT_TRUE(amr::lds006DecodeFrame(frame, f));
  TEST_ASSERT_EQUAL_UINT8(0xA2, f.index);
  TEST_ASSERT_EQUAL_UINT8(2, f.sector());
  TEST_ASSERT_EQUAL_UINT16(22600, f.speed);
  TEST_ASSERT_EQUAL_UINT16(1000, f.distance_mm[0]);
  TEST_ASSERT_EQUAL_UINT16(300, f.reflectivity[0]);
  TEST_ASSERT_EQUAL_UINT16(0x7777, f.distance_mm[1]);
  TEST_ASSERT_EQUAL_UINT16(2500, f.distance_mm[2]);
  TEST_ASSERT_EQUAL_UINT16(150, f.distance_mm[3]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 8.0f, f.angleDeg(0));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 11.0f, f.angleDeg(3));
  TEST_ASSERT_FALSE(f.speedError());
}

void test_lds006_rejects_bad_frames() {
  auto good = makeFrame(0xA0, 22000, kDist, kRefl);
  amr::Lds006Frame f;
  TEST_ASSERT_TRUE(amr::lds006DecodeFrame(good.data(), f));

  auto bad_sum = good;
  bad_sum[21] ^= 0x01;
  TEST_ASSERT_FALSE(amr::lds006DecodeFrame(bad_sum.data(), f));

  auto bad_header = good;
  bad_header[0] = 0xFB;
  TEST_ASSERT_FALSE(amr::lds006DecodeFrame(bad_header.data(), f));

  for (uint8_t idx : {uint8_t{0x9F}, uint8_t{0xFA}, uint8_t{0xFC}, uint8_t{0x00}}) {
    auto bad_index = makeFrame(idx, 22000, kDist, kRefl);  // checksum đúng, chỉ số sai
    TEST_ASSERT_FALSE(amr::lds006DecodeFrame(bad_index.data(), f));
  }
  auto speed_err = makeFrame(0xFB, 30000, kDist, kRefl);
  TEST_ASSERT_TRUE(amr::lds006DecodeFrame(speed_err.data(), f));
  TEST_ASSERT_TRUE(f.speedError());
  TEST_ASSERT_EQUAL_UINT16(30000, f.speed);
}

void test_lds006_distance_codes() {
  TEST_ASSERT_TRUE(amr::lds006DistanceValid(1));
  TEST_ASSERT_TRUE(amr::lds006DistanceValid(5000));
  TEST_ASSERT_FALSE(amr::lds006DistanceValid(0));
  TEST_ASSERT_FALSE(amr::lds006DistanceValid(0x7777));
  TEST_ASSERT_FALSE(amr::lds006DistanceValid(0x8888));
  TEST_ASSERT_FALSE(amr::lds006DistanceValid(0x9999));
}

void test_lds006_parser_resyncs_after_garbage_and_errors() {
  std::vector<uint8_t> stream = {0x00, 0xFA, 0x12, 0x55, 0xFA};  // rác, 0xFA giả
  auto a = makeFrame(0xA0, 22000, kDist, kRefl);
  auto b = makeFrame(0xA1, 22100, kDist, kRefl);
  auto broken = makeFrame(0xA2, 22200, kDist, kRefl);
  broken[10] ^= 0xFF;  // hỏng giữa gói -> sai checksum
  auto c = makeFrame(0xA3, 22300, kDist, kRefl);
  stream.insert(stream.end(), a.begin(), a.end());
  stream.insert(stream.end(), b.begin(), b.begin() + 7);  // b bị cắt cụt
  stream.insert(stream.end(), broken.begin(), broken.end());
  stream.insert(stream.end(), c.begin(), c.end());
  stream.insert(stream.end(), b.begin(), b.end());

  amr::Lds006Parser parser;
  const auto frames = feed(parser, stream);
  TEST_ASSERT_EQUAL(3, static_cast<int>(frames.size()));
  TEST_ASSERT_EQUAL_UINT8(0xA0, frames[0].index);
  TEST_ASSERT_EQUAL_UINT8(0xA3, frames[1].index);
  TEST_ASSERT_EQUAL_UINT16(22300, frames[1].speed);
  TEST_ASSERT_EQUAL_UINT8(0xA1, frames[2].index);
  TEST_ASSERT_TRUE(parser.checksumErrors() >= 1);
  TEST_ASSERT_EQUAL_UINT32(3, parser.framesOk());
}

void test_lds006_parser_finds_frame_inside_bad_frame() {
  // Gói thật bắt đầu ngay sau một byte 0xFA lạc: parser phải dời về 0xFA thứ hai.
  auto a = makeFrame(0xB0, 22600, kDist, kRefl);
  std::vector<uint8_t> stream = {0xFA, 0xA5, 0x01};
  stream.insert(stream.end(), a.begin(), a.end());
  amr::Lds006Parser parser;
  const auto frames = feed(parser, stream);
  TEST_ASSERT_EQUAL(1, static_cast<int>(frames.size()));
  TEST_ASSERT_EQUAL_UINT8(0xB0, frames[0].index);
}

void test_lds006_full_revolution_fills_scan() {
  amr::ScanAssemblerConfig cfg;
  cfg.bins = 360;
  cfg.range_min_m = 0.12f;
  cfg.range_max_m = 8.0f;
  cfg.clockwise = true;
  amr::ScanAssembler scan(cfg);
  amr::Lds006RevolutionDetector rev;
  amr::Lds006Parser parser;

  int revolutions = 0;
  const uint16_t dist[4] = {1500, 1500, 1500, 1500};
  std::vector<uint8_t> stream;
  for (int r = 0; r < 2; ++r) {
    for (int s = 0; s < amr::kLds006FramesPerRev; ++s) {
      auto f = makeFrame(static_cast<uint8_t>(0xA0 + s), 22600, dist, kRefl);
      stream.insert(stream.end(), f.begin(), f.end());
    }
  }
  auto first = makeFrame(0xA0, 22600, dist, kRefl);  // gói mở đầu vòng thứ 3
  stream.insert(stream.end(), first.begin(), first.end());

  amr::Lds006Frame f;
  uint16_t valid_at_wrap = 0;
  for (uint8_t b : stream) {
    if (!parser.push(b, f)) continue;
    if (rev.newRevolution(f.sector())) {
      ++revolutions;
      valid_at_wrap = scan.validCount();
      scan.clear();
    }
    for (uint8_t j = 0; j < 4; ++j) {
      if (amr::lds006DistanceValid(f.distance_mm[j])) {
        scan.addPoint(f.angleDeg(j), f.distance_mm[j], f.reflectivity[j]);
      }
    }
  }
  TEST_ASSERT_EQUAL(2, revolutions);
  TEST_ASSERT_EQUAL_UINT16(360, valid_at_wrap);  // 90 gói x 4 điểm = 360 tia, đủ mọi tia
}

void test_lds006_speed_controller_converges() {
  amr::Lds006SpeedController c;
  const float target = c.config().target;
  // Motor "chuẩn": duty ~0.30 cho speed ~22600 (gần số đo của cộng đồng).
  TEST_ASSERT_FLOAT_WITHIN(target * 0.01f, target, simulate(c, 76000.0f, 0.3f, 15.0f));
  // Motor yếu hơn (dây curoa nặng, pin yếu): cần duty cao hơn, vẫn phải bám.
  c.reset();
  TEST_ASSERT_FLOAT_WITHIN(target * 0.01f, target, simulate(c, 40000.0f, 0.5f, 20.0f));
  TEST_ASSERT_TRUE(c.duty() > 0.5f && c.duty() < 0.62f);
}

void test_lds006_speed_controller_limits_and_restart() {
  amr::Lds006SpeedController c;
  // Chưa có dữ liệu -> duty khởi động.
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, c.config().start_duty, c.update(NAN, 0.05f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, c.config().start_duty, c.update(0.0f, 0.05f));
  // Quá nhanh rất lâu -> duty giảm nhưng không thấp hơn duty_min.
  for (int i = 0; i < 2000; ++i) c.update(60000.0f, 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, c.config().duty_min, c.duty());
  // Quá chậm rất lâu -> không vượt duty_max, và không tích luỹ quá đà:
  for (int i = 0; i < 2000; ++i) c.update(1000.0f, 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, c.config().duty_max, c.duty());
  // ngay khi tốc độ vượt đích, duty phải giảm khỏi biên trên trong vài bước.
  for (int i = 0; i < 5; ++i) c.update(c.config().target + 3000.0f, 0.05f);
  TEST_ASSERT_TRUE(c.duty() < c.config().duty_max);
  // Mất dữ liệu -> về duty khởi động.
  c.update(NAN, 0.05f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, c.config().start_duty, c.duty());
}

void test_lds006_speed_sample_window() {
  TEST_ASSERT_FALSE(amr::lds006SpeedSampleTrusted(0xA0));
  TEST_ASSERT_FALSE(amr::lds006SpeedSampleTrusted(0xA5));
  TEST_ASSERT_TRUE(amr::lds006SpeedSampleTrusted(0xA6));
  TEST_ASSERT_TRUE(amr::lds006SpeedSampleTrusted(0xC8));
  TEST_ASSERT_TRUE(amr::lds006SpeedSampleTrusted(0xF3));
  TEST_ASSERT_FALSE(amr::lds006SpeedSampleTrusted(0xF4));
  TEST_ASSERT_FALSE(amr::lds006SpeedSampleTrusted(0xF9));
  TEST_ASSERT_TRUE(amr::lds006SpeedSampleTrusted(0xFB));
  TEST_ASSERT_FALSE(amr::lds006SpeedSampleTrusted(0xFA));
}

void test_lds006_still_parser() {
  amr::Lds006StillParser p;
  uint16_t mm = 0;
  // rác, rồi 0x5A 0x5A 0xA5 (0x5A lặp vẫn bắt đúng đầu gói), 0x01 0x2C = 300 mm big-endian
  const uint8_t bytes[] = {0x00, 0xA5, 0x5A, 0x5A, 0xA5, 0x01, 0x2C, 0x5A, 0xA5, 0x00, 0x96};
  std::vector<uint16_t> got;
  for (uint8_t b : bytes) {
    if (p.push(b, mm)) got.push_back(mm);
  }
  TEST_ASSERT_EQUAL_UINT32(2, got.size());
  TEST_ASSERT_EQUAL_UINT16(300, got[0]);
  TEST_ASSERT_EQUAL_UINT16(150, got[1]);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_lds006_decode_known_frame);
  RUN_TEST(test_lds006_rejects_bad_frames);
  RUN_TEST(test_lds006_distance_codes);
  RUN_TEST(test_lds006_parser_resyncs_after_garbage_and_errors);
  RUN_TEST(test_lds006_parser_finds_frame_inside_bad_frame);
  RUN_TEST(test_lds006_full_revolution_fills_scan);
  RUN_TEST(test_lds006_speed_controller_converges);
  RUN_TEST(test_lds006_speed_controller_limits_and_restart);
  RUN_TEST(test_lds006_speed_sample_window);
  RUN_TEST(test_lds006_still_parser);
  return UNITY_END();
}
