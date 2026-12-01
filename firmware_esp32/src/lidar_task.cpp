#include "lidar_task.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_timer.h>
#include <fcntl.h>
#include <lwip/sockets.h>

#include <cstring>

#include "amr_scan_packet.h"
#include "app_log.h"
#include "pinout.h"
#include "robot_config.h"
#include "shared_state.h"

// ---- Chọn driver LiDAR theo robot_config.h -------------------------------------------
#if (defined(LIDAR_YDLIDAR_X2) + defined(LIDAR_CAMSENSE_X1) + defined(LIDAR_LDS006)) > 1
#error "robot_config.h: chi duoc chon MOT loai LiDAR (LIDAR_LDS006, LIDAR_YDLIDAR_X2 hoac LIDAR_CAMSENSE_X1)"
#elif defined(LIDAR_LDS006)
#include "amr_lds006.h"  // driver riêng (thư viện LDS chưa hỗ trợ LDS-006)
#elif defined(LIDAR_YDLIDAR_X2)
#include <LDS_YDLIDAR_X2_X2L.h>
#elif defined(LIDAR_CAMSENSE_X1)
#include <LDS_CAMSENSE_X1.h>
#else
#error "robot_config.h: chua chon LiDAR (LIDAR_LDS006, LIDAR_YDLIDAR_X2 hoac LIDAR_CAMSENSE_X1)"
#endif

static_assert(LIDAR_SCAN_BINS >= 90 && LIDAR_SCAN_BINS <= amr::ScanAssembler::kMaxBins,
              "LIDAR_SCAN_BINS ngoai [90, 720]");
static_assert(amr::scanPacketSize(LIDAR_SCAN_BINS, LIDAR_SEND_INTENSITY != 0) <= amr::kMaxUdpPayload,
              "Goi LiDAR vuot 1472 byte (1 goi UDP): giam LIDAR_SCAN_BINS hoac tat LIDAR_SEND_INTENSITY");
static_assert(LIDAR_RANGE_MIN_M > 0.0f && LIDAR_RANGE_MAX_M > LIDAR_RANGE_MIN_M &&
                  LIDAR_RANGE_MAX_M <= 65.0f,
              "Gioi han khoang cach LiDAR khong hop le");

namespace lidar {
namespace {

#if defined(LIDAR_LDS006)
constexpr amr::LidarModel kModel = amr::LidarModel::kLds006;
#elif defined(LIDAR_YDLIDAR_X2)
LDS_YDLIDAR_X2_X2L g_lidar;  // YDLIDAR X2 / X2L / S2
constexpr amr::LidarModel kModel = amr::LidarModel::kYdlidarX2;
#else
LDS_CAMSENSE_X1 g_lidar;     // Camsense X1 / X2
constexpr amr::LidarModel kModel = amr::LidarModel::kCamsenseX1;
#endif

constexpr bool kSendIntensity = LIDAR_SEND_INTENSITY != 0;
constexpr size_t kPacketBytes = amr::scanPacketSize(LIDAR_SCAN_BINS, kSendIntensity);
constexpr size_t kUartRxBufferBytes = 2048;  // ~170 ms dữ liệu ở 115200 baud
constexpr uint32_t kTaskStackBytes = 6144;
constexpr float kMinScanTimeS = 0.05f;  // vòng quét ngắn bất thường (> 20 Hz) -> bỏ
constexpr float kMaxScanTimeS = 1.0f;   // vòng quét dài bất thường (mất dữ liệu) -> bỏ
constexpr uint32_t kNoDataMs = 2000;

amr::ScanAssemblerConfig makeConfig() {
  amr::ScanAssemblerConfig cfg;
  cfg.bins = LIDAR_SCAN_BINS;
  cfg.range_min_m = LIDAR_RANGE_MIN_M;
  cfg.range_max_m = LIDAR_RANGE_MAX_M;
  cfg.yaw_offset_deg = LIDAR_YAW_OFFSET_DEG;
  cfg.clockwise = LIDAR_ANGLE_CLOCKWISE != 0;
  return cfg;
}

amr::ScanAssembler g_scan(makeConfig());
uint8_t g_tx[kPacketBytes];

int g_sock = -1;
sockaddr_in g_dest{};
TaskHandle_t g_task = nullptr;

LidarStats g_stats;
uint32_t g_seq = 0;
int64_t g_scan_start_us = 0;
bool g_have_scan_start = false;
uint32_t g_points_total = 0;
uint32_t g_last_point_ms = 0;

// Đóng gói & gửi vòng quét vừa xong; `now_us` là lúc bắt đầu vòng mới.
void finishScan(int64_t now_us) {
  const int64_t start_us = g_scan_start_us;
  const bool had_start = g_have_scan_start;
  g_scan_start_us = now_us;
  g_have_scan_start = true;

  if (!had_start) {  // vòng đầu tiên bắt đầu giữa chừng -> thiếu tia, bỏ
    g_scan.clear();
    return;
  }
  const float scan_time_s = static_cast<float>(now_us - start_us) * 1e-6f;
  if (scan_time_s < kMinScanTimeS || scan_time_s > kMaxScanTimeS) {
    g_scan.clear();
    return;
  }

  amr::ScanMeta meta;
  meta.model = kModel;
  meta.seq = g_seq++;
  meta.stamp_ns = static_cast<uint64_t>(shared::toRosTimeNs(start_us, &meta.ros_time));
  meta.scan_time_s = scan_time_s;

  g_stats.scan_hz = 1.0f / scan_time_s;
  g_stats.last_valid = g_scan.validCount();

  const size_t len = amr::encodeScanPacket(g_scan, meta, kSendIntensity, g_tx, sizeof(g_tx));
  if (len > 0 && g_sock >= 0 && WiFi.isConnected()) {
    const int sent = sendto(g_sock, g_tx, len, 0, reinterpret_cast<const sockaddr*>(&g_dest),
                            sizeof(g_dest));
    if (sent == static_cast<int>(len)) {
      ++g_stats.scans_sent;
    } else {
      ++g_stats.send_errors;
    }
  }
  g_scan.clear();
}

#if defined(LIDAR_LDS006)
// ---- Driver LDS-006 -------------------------------------------------------------------
constexpr uint32_t kStartResendMs = 2000;      // chưa có gói nào -> gửi lại "startlds$"
constexpr uint32_t kMotorPeriodMs = 50;        // chu kỳ điều tốc motor quét
constexpr uint32_t kSpeedStaleMs = 300;        // speed cũ hơn -> coi như chưa biết
constexpr uint32_t kMotorPwmFreqHz = 20000;    // ngoài ngưỡng nghe
constexpr uint8_t kMotorPwmBits = 10;

amr::Lds006Parser g_parser;
amr::Lds006RevolutionDetector g_revolution;
amr::Lds006SpeedConfig makeSpeedConfig() {
  amr::Lds006SpeedConfig cfg;
  cfg.target = static_cast<float>(LDS006_TARGET_SPEED);
  return cfg;
}
amr::Lds006SpeedController g_speed(makeSpeedConfig());
uint32_t g_last_frame_ms = 0;          // gói hợp lệ gần nhất (kể cả gói báo sai tốc độ)
uint32_t g_frames_total = 0;
uint32_t g_speed_error_frames = 0;
uint16_t g_last_speed = 0;
uint32_t g_last_speed_ms = 0;          // lúc lấy g_last_speed (chỉ từ gói đáng tin)
uint32_t g_last_start_cmd_ms = 0;
constexpr bool kMotorControl = LDS006_MOTOR_CONTROL != 0 && PIN_LIDAR_MOTOR_PWM >= 0;

void lds006SendStart() {
  LIDAR_SERIAL.write(reinterpret_cast<const uint8_t*>(amr::kLds006StartCommand),
                     sizeof(amr::kLds006StartCommand) - 1);
  g_last_start_cmd_ms = millis();
}

void lds006MotorWrite(float duty) {
  if (!kMotorControl) return;
  const uint32_t max = (1u << kMotorPwmBits) - 1u;
  const uint32_t value = static_cast<uint32_t>(duty * static_cast<float>(max) + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel(LIDAR_PWM_CH, value);
#else
  ledcWrite(LIDAR_PWM_CH, value);
#endif
}

void lds006HandleFrame(const amr::Lds006Frame& f) {
  g_last_frame_ms = millis();
  // Speed ở vài gói đầu/cuối vòng kém tin cậy (driver STM32 Aluminum-z): bỏ qua khi điều tốc.
  if (amr::lds006SpeedSampleTrusted(f.index)) {
    g_last_speed = f.speed;
    g_last_speed_ms = g_last_frame_ms;
  }
  ++g_frames_total;
  if (f.speedError()) {  // motor quá nhanh/chậm: gói không có điểm đo
    ++g_speed_error_frames;
    return;
  }
  if (g_revolution.newRevolution(f.sector())) finishScan(esp_timer_get_time());
  for (uint8_t j = 0; j < amr::kLds006PointsPerFrame; ++j) {
    ++g_points_total;
    if (!amr::lds006DistanceValid(f.distance_mm[j])) continue;
    g_scan.addPoint(f.angleDeg(j), static_cast<float>(f.distance_mm[j]),
                    static_cast<float>(f.reflectivity[j]));
  }
  g_last_point_ms = g_last_frame_ms;
}

void driverInit() {
  LIDAR_SERIAL.begin(amr::kLds006Baud, SERIAL_8N1, PIN_LIDAR_RX, PIN_LIDAR_TX);
  if (kMotorControl) {
    // Đặt duty khởi động TRƯỚC: motor cần quay mới có dữ liệu.
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttachChannel(PIN_LIDAR_MOTOR_PWM, kMotorPwmFreqHz, kMotorPwmBits, LIDAR_PWM_CH);
#else
    ledcSetup(LIDAR_PWM_CH, kMotorPwmFreqHz, kMotorPwmBits);
    ledcAttachPin(PIN_LIDAR_MOTOR_PWM, LIDAR_PWM_CH);
#endif
    lds006MotorWrite(g_speed.duty());
  }
  lds006SendStart();
  APP_LOG("LIDAR", "LDS-006 @ %lu baud, gui \"%s\"; motor quet: %s",
          static_cast<unsigned long>(amr::kLds006Baud), amr::kLds006StartCommand,
          kMotorControl ? "ESP32 dieu toc qua MOSFET" : "tu cap dien (LDS006_MOTOR_CONTROL 0)");
  if (kMotorControl) {
    APP_LOG("LIDAR", "PWM motor GPIO%d %lu Hz, giu speed ~%d", PIN_LIDAR_MOTOR_PWM,
            static_cast<unsigned long>(kMotorPwmFreqHz), LDS006_TARGET_SPEED);
  }
}

void driverPoll() {
  uint8_t buf[256];
  int avail;
  while ((avail = LIDAR_SERIAL.available()) > 0) {
    const size_t want = static_cast<size_t>(avail) < sizeof(buf) ? static_cast<size_t>(avail) : sizeof(buf);
    const size_t n = LIDAR_SERIAL.read(buf, want);
    if (n == 0) break;
    amr::Lds006Frame frame;
    for (size_t i = 0; i < n; ++i) {
      if (g_parser.push(buf[i], frame)) lds006HandleFrame(frame);
    }
  }
  g_stats.decode_errors = g_parser.checksumErrors();

  const uint32_t now = millis();
  const bool have_frames = g_frames_total > 0 && now - g_last_frame_ms < kStartResendMs;
  if (!have_frames && now - g_last_start_cmd_ms >= kStartResendMs) lds006SendStart();

  static uint32_t last_motor_ms = 0;
  static uint32_t last_speed_warn_ms = 0;
  static uint32_t speed_err_at_warn = 0;
  if (now - last_motor_ms >= kMotorPeriodMs) {
    const float dt = static_cast<float>(now - last_motor_ms) * 1e-3f;
    last_motor_ms = now;
    const bool fresh = g_last_speed_ms != 0 && now - g_last_speed_ms < kSpeedStaleMs;
    if (kMotorControl) {
      lds006MotorWrite(g_speed.update(fresh ? static_cast<float>(g_last_speed) : NAN, dt));
    }
    g_stats.motor_speed = fresh ? g_last_speed : 0;
    g_stats.motor_duty = kMotorControl ? g_speed.duty() : -1.0f;
  }
  // Có gói nhưng toàn báo sai tốc độ trong 5 s -> nhắc người dùng (5 s/lần).
  if (now - last_speed_warn_ms >= 5000) {
    const uint32_t errs = g_speed_error_frames - speed_err_at_warn;
    if (errs > 100 && now - g_last_point_ms > 3000) {
      APP_LOG("LIDAR", "Motor quet sai toc do (speed=%u, dich %d): %s", g_last_speed,
              LDS006_TARGET_SPEED,
              kMotorControl ? "kiem tra MOSFET, nguon 5V motor" : "bat LDS006_MOTOR_CONTROL 1");
    }
    speed_err_at_warn = g_speed_error_frames;
    last_speed_warn_ms = now;
  }
}

const char* noDataHint() {
  if (g_frames_total > 0) {  // có gói nhưng toàn gói báo sai tốc độ
    return "co goi nhung motor quet sai toc do: xem lspd/lduty trong dong [STAT]";
  }
  return "kiem tra TX LiDAR -> GPIO13, GPIO12 -> RX LiDAR (thu dao 2 day), nguon 5V, motor co quay";
}

#else
// ---- Driver qua thư viện kaiaai/LDS (YDLIDAR X2, Camsense X1) ----------------------------
// Đọc UART theo khối thay vì từng byte (giảm chi phí khoá/driver mỗi byte).
uint8_t g_rx[256];
size_t g_rx_len = 0;
size_t g_rx_pos = 0;

// ---- Callback cho thư viện LDS -----------------------------------------------------
int serialRead() {
  if (g_rx_pos >= g_rx_len) {
    const int avail = LIDAR_SERIAL.available();
    if (avail <= 0) return -1;
    const size_t want = static_cast<size_t>(avail) < sizeof(g_rx) ? static_cast<size_t>(avail) : sizeof(g_rx);
    g_rx_len = LIDAR_SERIAL.read(g_rx, want);
    g_rx_pos = 0;
    if (g_rx_len == 0) return -1;
  }
  return g_rx[g_rx_pos++];
}

size_t serialWrite(const uint8_t* buffer, size_t length) {
  return LIDAR_SERIAL.write(buffer, length);
}

void motorPin(float value, LDS::lds_pin_t lds_pin) {
  const int pin = (lds_pin == LDS::LDS_MOTOR_EN_PIN) ? PIN_LIDAR_MOTOR_EN : PIN_LIDAR_MOTOR_PWM;
  if (pin < 0) return;  // chân không được nối

  if (value <= static_cast<float>(LDS::DIR_INPUT)) {  // cấu hình hướng chân
    if (value == static_cast<float>(LDS::DIR_OUTPUT_PWM)) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
      ledcAttachChannel(pin, LIDAR_PWM_FREQ_HZ, LIDAR_PWM_RES_BITS, LIDAR_PWM_CH);
#else
      ledcSetup(LIDAR_PWM_CH, LIDAR_PWM_FREQ_HZ, LIDAR_PWM_RES_BITS);
      ledcAttachPin(pin, LIDAR_PWM_CH);
#endif
    } else {
      pinMode(pin, value == static_cast<float>(LDS::DIR_INPUT) ? INPUT : OUTPUT);
    }
    return;
  }
  if (value < static_cast<float>(LDS::VALUE_PWM)) {  // mức logic cố định
    digitalWrite(pin, value == static_cast<float>(LDS::VALUE_HIGH) ? HIGH : LOW);
  } else {  // duty PWM 0..1
    const uint32_t duty = static_cast<uint32_t>(static_cast<float>((1u << LIDAR_PWM_RES_BITS) - 1u) * value);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcWriteChannel(LIDAR_PWM_CH, duty);
#else
    ledcWrite(LIDAR_PWM_CH, duty);
#endif
  }
}

void onInfo(LDS::info_t code, String info) {
  APP_LOG("LIDAR", "%s: %s", g_lidar.infoCodeToString(code).c_str(), info.c_str());
}

void onError(LDS::result_t, String) {
  ++g_stats.decode_errors;  // gói hỏng / sai checksum: chỉ đếm, không in tràn Serial
}

void onScanPoint(float angle_deg, float distance_mm, float quality, bool scan_completed) {
  // Thư viện LDS gắn cờ scan_completed vào điểm ĐẦU TIÊN của vòng mới.
  if (scan_completed) finishScan(esp_timer_get_time());
  g_scan.addPoint(angle_deg, distance_mm, quality);
  ++g_points_total;
  g_last_point_ms = millis();
}


void driverInit() {
  const uint32_t baud = g_lidar.getSerialBaudRate();
  LIDAR_SERIAL.begin(baud, SERIAL_8N1, PIN_LIDAR_RX, PIN_LIDAR_TX);

  g_lidar.setScanPointCallback(onScanPoint);
  g_lidar.setSerialReadCallback(serialRead);
  g_lidar.setSerialWriteCallback(serialWrite);
  g_lidar.setMotorPinCallback(motorPin);
  g_lidar.setInfoCallback(onInfo);
  g_lidar.setErrorCallback(onError);
  g_lidar.init();
  const LDS::result_t result = g_lidar.start();
  APP_LOG("LIDAR", "%s @ %lu baud, start(): %s", g_lidar.getModelName(),
          static_cast<unsigned long>(baud), g_lidar.resultCodeToString(result).c_str());
}

void driverPoll() {
  g_lidar.loop();  // đọc hết dữ liệu UART đang có, gọi onScanPoint cho từng điểm
}

const char* noDataHint() { return "kiem tra TX LiDAR -> GPIO13, nguon 5V, chon dung model"; }

#endif

void lidarTask(void*) {
  LIDAR_SERIAL.setRxBufferSize(kUartRxBufferBytes);  // phải gọi trước begin()
  driverInit();

  g_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (g_sock >= 0) {
    fcntl(g_sock, F_SETFL, O_NONBLOCK);  // không bao giờ chặn task LiDAR
  }
  APP_LOG("LIDAR", "%d tia/vong -> UDP %s:%u (%u byte/goi)%s", LIDAR_SCAN_BINS,
          IPAddress(g_dest.sin_addr.s_addr).toString().c_str(),
          static_cast<unsigned>(ntohs(g_dest.sin_port)), static_cast<unsigned>(kPacketBytes),
          g_sock >= 0 ? "" : " [LOI tao socket]");

  const uint32_t started_ms = millis();
  uint32_t last_stats_ms = 0;
  bool warned_no_data = false;
  for (;;) {
    driverPoll();

    const uint32_t now = millis();
    if (now - last_stats_ms >= 200) {
      last_stats_ms = now;
      const bool receiving = g_points_total > 0 && (now - g_last_point_ms) < kNoDataMs;
      if (g_stats.receiving && !receiving) {
        APP_LOG("LIDAR", "Mat du lieu LiDAR > %lu ms", static_cast<unsigned long>(kNoDataMs));
      }
      if (!receiving && !warned_no_data && g_points_total == 0 && now - started_ms > 3000) {
        APP_LOG("LIDAR", "Chua nhan duoc du lieu: %s", noDataHint());
        warned_no_data = true;
      }
      g_stats.receiving = receiving;
      shared::setLidarStats(g_stats);
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

}  // namespace

void start(const IPAddress& dest_ip, uint16_t dest_port) {
  memset(&g_dest, 0, sizeof(g_dest));
  g_dest.sin_family = AF_INET;
  g_dest.sin_port = htons(dest_port);
  g_dest.sin_addr.s_addr = static_cast<uint32_t>(dest_ip);

  xTaskCreatePinnedToCore(lidarTask, "lidar", kTaskStackBytes, nullptr, LIDAR_TASK_PRIORITY,
                          &g_task, LIDAR_TASK_CORE);
}

unsigned stackHighWaterMark() {
  return g_task != nullptr ? static_cast<unsigned>(uxTaskGetStackHighWaterMark(g_task)) : 0u;
}

}  // namespace lidar
