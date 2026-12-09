// =============================================================================
//  pinout.h — Sơ đồ chân ESP32-WROOM-32 (board esp32dev / DevKit V1)
// -----------------------------------------------------------------------------
//  Nguyên tắc chọn chân:
//   * Không dùng GPIO 6–11 (flash SPI), 1/3 (UART0 nạp code/USB), 0 (strapping:
//     chế độ boot).
//   * KHÔNG nối gì vào GPIO 12: chân strapping (điện áp flash). LDS-006 kéo nó lên
//     CAO lúc bật nguồn (cả dây TX lẫn RX) -> ESP32 không khởi động, log lặp
//     "assert failed: do_core_init ... (flash_ret == ESP_OK)". Đã thử thật, xem Buổi 05 mục 6.
//   * Encoder chỉ dùng chân có pull-up nội và KHÔNG dùng GPIO 36/39 (lỗi phần
//     cứng ESP32: ngắt giả khi Wi-Fi/ADC hoạt động).
//   * GPIO 21/22 để dành cho I2C (ví dụ IMU sau này).
//   * TB6612FNG: 32,33,25,26,27 cùng một hàng header; PWMB ở GPIO 16, STBY ở GPIO 17
//     vì GPIO 13/14 dành cho LiDAR.
//
//  Cấp nguồn encoder bằng 3.3 V (ESP32 KHÔNG chịu được tín hiệu 5 V).
//  Nối chung GND giữa ESP32, TB6612FNG, nguồn motor và LiDAR.
// =============================================================================
#pragma once

// ---------------------------------------------------------------------------
//  Driver động cơ TB6612FNG (kênh A = bánh TRÁI, kênh B = bánh PHẢI)
// ---------------------------------------------------------------------------
#define PIN_MOTOR_STBY      17   // STBY: LOW = standby (cả 2 motor nhả trôi)

#define PIN_MOTOR_L_IN1     32   // AIN1
#define PIN_MOTOR_L_IN2     33   // AIN2
#define PIN_MOTOR_L_PWM     25   // PWMA

#define PIN_MOTOR_R_IN1     26   // BIN1
#define PIN_MOTOR_R_IN2     27   // BIN2
#define PIN_MOTOR_R_PWM     16   // PWMB

// PWM phần cứng LEDC: 20 kHz (ngoài ngưỡng nghe, TB6612 hỗ trợ tới 100 kHz)
#define MOTOR_PWM_FREQ_HZ   20000
#define MOTOR_PWM_RES_BITS  10   // 0..1023
#define MOTOR_PWM_CH_LEFT   0    // kênh 0,1 dùng chung timer 0
#define MOTOR_PWM_CH_RIGHT  1

// Kiểu nối driver:
//  0 = TB6612FNG, hoặc L298N đã RÚT jumper ENA/ENB: IN1..IN4 chọn chiều,
//      PWMA/ENA = GPIO 25 và PWMB/ENB = GPIO 16 băm xung (6 dây).
//  1 = L298N GIỮ NGUYÊN jumper ENA/ENB (EN luôn bật): chỉ 4 dây IN1..IN4
//      (32, 33, 26, 27); ESP32 băm xung thẳng trên chân IN. GPIO 25/16/17
//      bỏ trống. Không có chế độ nhả trôi: duty 0 = phanh (2 chân IN cùng LOW).
#define MOTOR_PWM_ON_IN_PINS 1
#define MOTOR_PWM_CH_LEFT_IN2   4  // kênh 4,5 -> timer 2 (kênh 2 = timer 1 của LiDAR)
#define MOTOR_PWM_CH_RIGHT_IN2  5

// ---------------------------------------------------------------------------
//  Encoder quadrature (ngắt ngoài CHANGE trên cả 2 kênh A/B -> giải mã x4)
// ---------------------------------------------------------------------------
#define PIN_ENC_L_A         18
#define PIN_ENC_L_B         19
#define PIN_ENC_R_A         23
#define PIN_ENC_R_B         4

// ---------------------------------------------------------------------------
//  LiDAR trên Serial2 (UART2)
// ---------------------------------------------------------------------------
#define LIDAR_SERIAL        Serial2
// UART2 của ESP32 gán được vào chân bất kỳ (GPIO matrix), không bắt buộc 16/17.
#define PIN_LIDAR_RX        13   // ESP32 NGHE  <- chân TX của LiDAR
#define PIN_LIDAR_TX        14   // ESP32 GỬI   -> chân RX của LiDAR (KHÔNG dùng 12: xem đầu file)

// Chân điều khiển motor quét của LiDAR (tuỳ chọn, -1 = không nối):
//  * YDLIDAR X2/X2L: chân M_SCTR. Thư viện LDS để chân này ở chế độ INPUT
//    (thả nổi) khi chạy -> LiDAR quay tốc độ mặc định; không nối cũng được.
//  * Camsense X1: không dùng.
//  * LDS-006: nối vào cực G (gate) của MOSFET kênh N logic-level (AO3400,
//    IRLZ44N...) đóng cắt dây âm của motor quét. Cần điện trở 10k từ G xuống GND.
#define PIN_LIDAR_MOTOR_PWM 15
#define PIN_LIDAR_MOTOR_EN  -1
#define LIDAR_PWM_CH        2    // kênh 2 -> timer 1 (khác timer của motor)
#define LIDAR_PWM_FREQ_HZ   10000
#define LIDAR_PWM_RES_BITS  11

// ---------------------------------------------------------------------------
//  LED trạng thái (LED xanh trên board DevKit), -1 = tắt
//    nháy nhanh : đang kết nối Wi-Fi
//    nháy chậm  : có Wi-Fi, đang chờ micro-ROS agent
//    sáng liên tục: đã kết nối agent
//    nháy kép   : failsafe / lỗi động cơ
// ---------------------------------------------------------------------------
#define PIN_STATUS_LED      2
