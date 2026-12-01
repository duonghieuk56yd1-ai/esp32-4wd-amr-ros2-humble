// =============================================================================
//  lds006_test.cpp — Chương trình THỬ RIÊNG LiDAR LDS-006 trên ESP32.
//  Không Wi-Fi, không micro-ROS: chỉ ESP32 + LiDAR + MOSFET, xem kết quả trên Serial.
//
//  Chuyển từ driver STM32F407 của Aluminum-z (Laser-Radar-LDS-006-Drive-Test):
//    STM32                                  ESP32 (file này)
//    UART2 PA2/PA3, ngắt từng byte       -> Serial2 GPIO13 (RX) / GPIO14 (TX), đọc trong loop()
//    TIM9 PWM 10 kHz chân PE5 -> MOSFET  -> LEDC 20 kHz chân GPIO15 -> MOSFET
//    pid.c (P+I+D mỗi gói, đích 21500)   -> amr::Lds006SpeedController (PI theo thời gian,
//                                           đích LDS006_TARGET_SPEED trong robot_config.h)
//    chỉ lấy speed gói 0xA6..0xF3, 0xFB  -> amr::lds006SpeedSampleTrusted() (giữ nguyên ý)
//    frameData[90] -> distance[360]      -> g_dist[360], g_refl[360]
//    vẽ điểm lên LCD 800x480             -> in số liệu tóm tắt lên Serial, lệnh 'd' in đủ 360 tia
//    lệnh khởi động 0x24 ('$')           -> mặc định gửi "startlds$" (cũng kết thúc bằng '$');
//                                           lệnh '$' gửi riêng 0x24 như bản STM32
//  Khác bản STM32: có kiểm tra checksum (bản STM32 và bản Arduino lds.txt đều bỏ qua).
//
//  Nạp:     pio run -e lds006_test -t upload
//  Xem:     pio device monitor          (115200)
//  Gõ phím trong cửa sổ monitor (không cần Enter):
//    a  bật/tắt tự điều tốc (PI)        +/-  tăng/giảm duty 0.05 (chuyển sang tay)
//    0  dừng motor                       s    gửi "startlds$"     $  gửi riêng '$' (0x24)
//    x  gửi "stoplds$"                   d    in 360 tia: goc,mm,phan_xa
//    h  in hex 64 byte thô kế tiếp       ?    in lại hướng dẫn
//    w  đảo vai trò 2 chân RX/TX bằng phần mềm (khỏi phải đổi dây)
//  Chưa nhận được byte nào: cứ 3 s chương trình TỰ đảo RX/TX một lần và gửi lại
//  "startlds$", tới khi có dữ liệu thì in ra dây nào là TX của LiDAR.
//  Quay về firmware chính: pio run -t upload
// =============================================================================
#include <Arduino.h>

#include "amr_lds006.h"
#include "pinout.h"
#include "robot_config.h"

#ifndef LDS006_TARGET_SPEED
#define LDS006_TARGET_SPEED 22600
#endif
#ifndef LDS006_MOTOR_CONTROL
#define LDS006_MOTOR_CONTROL 1
#endif

namespace {

constexpr uint32_t kPwmFreqHz = 20000;
constexpr uint8_t kPwmBits = 10;
constexpr uint32_t kMotorPeriodMs = 50;
constexpr uint32_t kSpeedStaleMs = 300;
constexpr uint32_t kPrintPeriodMs = 1000;
constexpr int kBins = 360;
// LDS006_MOTOR_CONTROL 0 (robot_config.h): motor cấp điện thẳng, chưa có MOSFET.
constexpr bool kHasMotorPin = PIN_LIDAR_MOTOR_PWM >= 0 && LDS006_MOTOR_CONTROL != 0;
// Đo thật (LDS-006 của người dùng, 2026-12): speed 29900 khi quay 5,0 vòng/s, nghĩa là
// speed ≈ vòng/phút × 100, và vẫn gửi điểm đo bình thường (không có gói FB). Khoảng
// 21500..23750 của cộng đồng chỉ đúng với máy của họ, nên không dùng để phán "sai tốc".
// Dấu hiệu đúng: tỉ lệ gói FB (sai tốc độ) trong giây vừa rồi.

amr::Lds006Parser g_parser;
amr::Lds006StillParser g_still;
amr::Lds006SpeedConfig makeConfig() {
  amr::Lds006SpeedConfig cfg;
  cfg.target = static_cast<float>(LDS006_TARGET_SPEED);
  return cfg;
}
amr::Lds006SpeedController g_pi(makeConfig());

bool g_auto = true;           // true: PI tự giữ tốc độ; false: duty đặt tay
float g_manual_duty = 0.0f;
float g_duty = 0.0f;

constexpr uint32_t kAutoSwapMs = 3000;  // chưa có byte nào -> tự đảo RX/TX sau mỗi 3 s
int g_rx_pin = PIN_LIDAR_RX;  // chân ESP32 đang NGHE (nối TX của LiDAR)
int g_tx_pin = PIN_LIDAR_TX;  // chân ESP32 đang GỬI (nối RX của LiDAR)
uint32_t g_last_swap_ms = 0;
bool g_found_reported = false;

uint16_t g_dist[kBins] = {};  // mm, 0 = không đo được
uint16_t g_refl[kBins] = {};

uint32_t g_bytes = 0;
uint32_t g_frames = 0;
uint32_t g_speed_err_frames = 0;
uint32_t g_revs = 0;
uint32_t g_rev_start_ms = 0;
float g_rev_hz = 0.0f;
uint16_t g_speed = 0;
uint32_t g_speed_ms = 0;
uint8_t g_last_index = 0;
uint32_t g_still_packets = 0;
uint16_t g_still_mm = 0;
int g_hex_left = 0;

void motorWrite(float duty) {
  g_duty = duty;
  if (!kHasMotorPin) return;
  const uint32_t max = (1u << kPwmBits) - 1u;
  const uint32_t value = static_cast<uint32_t>(duty * static_cast<float>(max) + 0.5f);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWriteChannel(LIDAR_PWM_CH, value);
#else
  ledcWrite(LIDAR_PWM_CH, value);
#endif
}

void sendText(const char* s) {
  LIDAR_SERIAL.write(reinterpret_cast<const uint8_t*>(s), strlen(s));
  Serial.printf(">> da gui \"%s\" toi LiDAR\n", s);
}

void openUart() {
  LIDAR_SERIAL.end();
  LIDAR_SERIAL.begin(amr::kLds006Baud, SERIAL_8N1, g_rx_pin, g_tx_pin);
}

// Đảo vai trò 2 chân data bằng phần mềm, như đổi chỗ 2 dây xanh.
void swapPins() {
  const int t = g_rx_pin;
  g_rx_pin = g_tx_pin;
  g_tx_pin = t;
  openUart();
  g_parser.reset();
  g_last_swap_ms = millis();
  Serial.printf(">> dao chan: ESP32 nghe GPIO%d, gui GPIO%d\n", g_rx_pin, g_tx_pin);
  LIDAR_SERIAL.write(reinterpret_cast<const uint8_t*>(amr::kLds006StartCommand),
                     sizeof(amr::kLds006StartCommand) - 1);
}

void printHelp() {
  Serial.println();
  Serial.println("=== Thu LiDAR LDS-006 (ban chuyen tu driver STM32) ===");
  Serial.printf("UART2: ESP32 RX=GPIO%d <- TX LiDAR, ESP32 TX=GPIO%d -> RX LiDAR, 115200\n",
                g_rx_pin, g_tx_pin);
  if (kHasMotorPin) {
    Serial.printf("Motor: PWM %lu Hz GPIO%d -> G MOSFET, dich speed %d\n",
                  static_cast<unsigned long>(kPwmFreqHz), PIN_LIDAR_MOTOR_PWM, LDS006_TARGET_SPEED);
  } else {
    Serial.println("Motor: ESP32 KHONG dieu khien (LDS006_MOTOR_CONTROL 0 hoac PIN = -1). "
                   "Cap dien thang cho motor, xem speed: cham/vua/nhanh");
  }
  Serial.println("Phim: a=tu dieu toc on/off  +/-=duty tay  0=dung motor");
  Serial.println("      s=gui startlds$  $=gui 0x24  x=gui stoplds$");
  Serial.println("      d=in 360 tia  h=in hex 64 byte tho  w=dao chan RX/TX  ?=huong dan");
  Serial.println("Chua co byte nao thi cu 3 s tu dao chan RX/TX mot lan (khoi doi day).");
  Serial.println();
}

// Một gói 22 byte hợp lệ (giống laserUnit_uartRxCallBack của bản STM32).
void handleFrame(const amr::Lds006Frame& f) {
  ++g_frames;
  if (amr::lds006SpeedSampleTrusted(f.index)) {
    g_speed = f.speed;
    g_speed_ms = millis();
  }
  if (f.speedError()) {
    ++g_speed_err_frames;
    return;
  }
  // Hết vòng: chỉ số gói giảm (0xF9 -> 0xA0).
  if (g_frames > 1 && f.index < g_last_index) {
    const uint32_t now = millis();
    if (g_revs > 0 && now > g_rev_start_ms) g_rev_hz = 1000.0f / static_cast<float>(now - g_rev_start_ms);
    g_rev_start_ms = now;
    ++g_revs;
  }
  g_last_index = f.index;
  for (uint8_t j = 0; j < amr::kLds006PointsPerFrame; ++j) {
    const int a = static_cast<int>(f.angleDeg(j)) % kBins;
    const bool ok = amr::lds006DistanceValid(f.distance_mm[j]);
    g_dist[a] = ok ? f.distance_mm[j] : 0;
    g_refl[a] = ok ? f.reflectivity[j] : 0;
  }
}

void readLidar() {
  amr::Lds006Frame frame;
  uint16_t still_mm = 0;
  while (LIDAR_SERIAL.available() > 0) {
    const int c = LIDAR_SERIAL.read();
    if (c < 0) break;
    const uint8_t b = static_cast<uint8_t>(c);
    ++g_bytes;
    if (g_hex_left > 0) {
      Serial.printf("%02X%c", b, (--g_hex_left % 16 == 0) ? '\n' : ' ');
    }
    if (g_parser.push(b, frame)) handleFrame(frame);
    if (g_still.push(b, still_mm)) {
      ++g_still_packets;
      g_still_mm = still_mm;
    }
  }
}

void dumpScan() {
  Serial.println("goc,mm,phan_xa");
  for (int a = 0; a < kBins; ++a) Serial.printf("%d,%u,%u\n", a, g_dist[a], g_refl[a]);
  Serial.println("--- het ---");
}

void handleKey(int c) {
  switch (c) {
    case 'a':
      g_auto = !g_auto;
      if (g_auto) g_pi.reset();
      g_manual_duty = g_duty;
      Serial.printf(">> tu dieu toc: %s\n", g_auto ? "BAT" : "TAT (duty tay)");
      break;
    case '+':
    case '-':
      g_auto = false;
      g_manual_duty = constrain(g_duty + (c == '+' ? 0.05f : -0.05f), 0.0f, 1.0f);
      motorWrite(g_manual_duty);
      Serial.printf(">> duty tay = %.2f\n", g_manual_duty);
      break;
    case '0':
      g_auto = false;
      g_manual_duty = 0.0f;
      motorWrite(0.0f);
      Serial.println(">> dung motor (duty 0). Bam 'a' de tu dieu toc lai");
      break;
    case 's': sendText(amr::kLds006StartCommand); break;
    case '$': sendText("$"); break;
    case 'x': sendText(amr::kLds006StopCommand); break;
    case 'd': dumpScan(); break;
    case 'h':
      g_hex_left = 64;
      Serial.println(">> 64 byte tho tiep theo (goi dung bat dau bang FA):");
      break;
    case 'w': swapPins(); break;
    case '?': printHelp(); break;
    default: break;
  }
}

void printStatus() {
  static uint32_t last_bytes = 0;
  static uint32_t last_frames = 0;
  const uint32_t new_bytes = g_bytes - last_bytes;
  const uint32_t new_frames = g_frames - last_frames;
  static uint32_t last_speed_err = 0;
  const uint32_t new_speed_err = g_speed_err_frames - last_speed_err;
  last_bytes = g_bytes;
  last_frames = g_frames;
  last_speed_err = g_speed_err_frames;

  if (new_bytes == 0) {
    Serial.printf("[TEST] KHONG nhan duoc byte nao (dang nghe GPIO%d, gui GPIO%d; tu dao chan moi 3 s). "
                  "Kiem tra: do 4 day -> VIN, den 4 day -> GND ESP32, day cam chat\n",
                  g_rx_pin, g_tx_pin);
    return;
  }
  if (new_frames == 0) {
    if (g_still_packets > 0) {
      Serial.printf("[TEST] Che do DUNG YEN (0x5A 0xA5): khoang cach truoc mat %u mm. "
                    "Duong truyen OK. Cho motor quay ('a' hoac '+') de quet\n",
                    g_still_mm);
    } else {
      Serial.printf("[TEST] Nhan %lu byte/s nhung khong ra goi 22 byte (loi checksum %lu). "
                    "Bam 'h' xem byte tho\n",
                    static_cast<unsigned long>(new_bytes),
                    static_cast<unsigned long>(g_parser.checksumErrors()));
    }
    return;
  }

  int valid = 0;
  int near_a = -1;
  for (int a = 0; a < kBins; ++a) {
    if (g_dist[a] == 0) continue;
    ++valid;
    if (near_a < 0 || g_dist[a] < g_dist[near_a]) near_a = a;
  }
  const bool fresh = g_speed_ms != 0 && millis() - g_speed_ms < kSpeedStaleMs;
  const uint16_t spd = fresh ? g_speed : 0;
  // Hơn 1/10 số gói trong giây vừa rồi là gói FB -> LiDAR từ chối tốc độ này.
  const char* speed_word = spd == 0 ? "?" : (new_speed_err * 10 > new_frames ? "SAI_TOC" : "OK");
  char motor[32];
  if (kHasMotorPin) {
    snprintf(motor, sizeof(motor), "duty=%.2f %s", g_duty, g_auto ? "tu" : "tay");
  } else {
    snprintf(motor, sizeof(motor), "motor tu cap dien");
  }
  Serial.printf("[TEST] speed=%u (~%u vong/phut) %s %s | goi=%lu/s sai_toc=%lu loi_cs=%lu | "
                "vong=%lu %.1fHz | diem=%d/360",
                spd, static_cast<unsigned>((spd + 50) / 100), speed_word, motor,
                static_cast<unsigned long>(new_frames),
                static_cast<unsigned long>(g_speed_err_frames),
                static_cast<unsigned long>(g_parser.checksumErrors()),
                static_cast<unsigned long>(g_revs), g_rev_hz, valid);
  if (valid > 0) {
    Serial.printf(" | 0:%u 90:%u 180:%u 270:%u | gan nhat %u mm @%d", g_dist[0], g_dist[90],
                  g_dist[180], g_dist[270], g_dist[near_a], near_a);
  }
  Serial.println();
}

}  // namespace

void setup() {
  Serial.begin(115200);
  delay(300);
  LIDAR_SERIAL.begin(amr::kLds006Baud, SERIAL_8N1, g_rx_pin, g_tx_pin);
  g_last_swap_ms = millis();
  if (kHasMotorPin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttachChannel(PIN_LIDAR_MOTOR_PWM, kPwmFreqHz, kPwmBits, LIDAR_PWM_CH);
#else
    ledcSetup(LIDAR_PWM_CH, kPwmFreqHz, kPwmBits);
    ledcAttachPin(PIN_LIDAR_MOTOR_PWM, LIDAR_PWM_CH);
#endif
  }
  // Như bản STM32: cho motor quay ngay (duty khởi động), rồi gửi lệnh bắt đầu.
  motorWrite(g_pi.duty());
  printHelp();
  sendText(amr::kLds006StartCommand);
}

void loop() {
  readLidar();
  while (Serial.available() > 0) handleKey(Serial.read());

  const uint32_t now = millis();
  static uint32_t last_motor_ms = 0;
  if (now - last_motor_ms >= kMotorPeriodMs) {
    const float dt = static_cast<float>(now - last_motor_ms) * 1e-3f;
    last_motor_ms = now;
    if (g_auto) {
      const bool fresh = g_speed_ms != 0 && now - g_speed_ms < kSpeedStaleMs;
      motorWrite(g_pi.update(fresh ? static_cast<float>(g_speed) : NAN, dt));
    } else {
      motorWrite(g_manual_duty);
    }
  }
  // Chưa từng nhận byte nào: tự đảo RX/TX rồi gửi lại lệnh (như đổi chỗ 2 dây xanh).
  if (g_bytes == 0 && now - g_last_swap_ms >= kAutoSwapMs) swapPins();
  if (g_bytes > 0 && !g_found_reported) {
    g_found_reported = true;
    Serial.printf(">> CO DU LIEU! Day o GPIO%d la TX cua LiDAR, day o GPIO%d la RX.%s\n", g_rx_pin,
                  g_tx_pin,
                  g_rx_pin == PIN_LIDAR_RX ? "" : " (nguoc voi pinout.h: doi cho 2 day xanh truoc khi nap firmware chinh)");
  }
  static uint32_t last_print_ms = 0;
  if (now - last_print_ms >= kPrintPeriodMs) {
    last_print_ms = now;
    printStatus();
  }
  delay(1);
}
