// =============================================================================
//  pinout.h — Sơ đồ chân ESP32 DevKit V1 30 chân (board esp32dev) cho xe:
//    * Driver động cơ L298N, GIỮ NGUYÊN 3 jumper (+12V/5V-EN, ENA, ENB):
//      chỉ 4 dây IN1..IN4, ESP32 băm xung thẳng trên chân IN.
//    * LiDAR LDS-006 loại 4 dây (motor quét nối sẵn bên trong, tự quay).
//    * 2 động cơ GA37 có encoder (2 kênh A/B), cấp 3,3 V.
// -----------------------------------------------------------------------------
//  Nguyên tắc chọn chân:
//   * Không dùng GPIO 6–11 (flash SPI), 1/3 (UART0 nạp code/USB), 0 (strapping).
//   * KHÔNG nối gì vào GPIO 12: chân strapping (điện áp flash). LDS-006 kéo nó lên
//     CAO lúc bật nguồn -> ESP32 không khởi động (Buổi 09 mục 6).
//   * Encoder chỉ dùng chân có pull-up nội và KHÔNG dùng GPIO 36/39 (ngắt giả
//     khi Wi-Fi/ADC hoạt động).
//   * GPIO 21/22 để dành cho I2C (ví dụ IMU sau này).
//   * GPIO 16, 17, 23, 25 để trống.
//
//  Nối chung GND giữa ESP32, L298N, buck, LiDAR và encoder.
// =============================================================================
#pragma once

// ---------------------------------------------------------------------------
//  Driver động cơ L298N (OUT1/OUT2 = bánh TRÁI, OUT3/OUT4 = bánh PHẢI)
//    IN1 = PWM, IN2 = 0  -> quay thuận    IN1 = 0, IN2 = PWM -> quay nghịch
//    IN1 = IN2 = 0       -> phanh (jumper giữ EN luôn bật nên không nhả trôi)
// ---------------------------------------------------------------------------
#define PIN_MOTOR_L_IN1     32
#define PIN_MOTOR_L_IN2     33
#define PIN_MOTOR_R_IN1     26   // IN3
#define PIN_MOTOR_R_IN2     27   // IN4

// PWM phần cứng LEDC: mỗi chân IN một kênh. Kênh 0/1 dùng timer 0, kênh 4/5 timer 2.
#define MOTOR_PWM_FREQ_HZ   20000
#define MOTOR_PWM_RES_BITS  10   // 0..1023
#define MOTOR_PWM_CH_L_IN1  0
#define MOTOR_PWM_CH_R_IN1  1
#define MOTOR_PWM_CH_L_IN2  4
#define MOTOR_PWM_CH_R_IN2  5

// ---------------------------------------------------------------------------
//  Encoder quadrature (ngắt ngoài CHANGE trên cả 2 kênh A/B -> giải mã x4)
//  Dây: vàng = A, cam = B, xanh dương = VCC 3,3 V, đen = GND
// ---------------------------------------------------------------------------
#define PIN_ENC_L_A         18
#define PIN_ENC_L_B         19
#define PIN_ENC_R_A         15   // chân strapping: kéo cao lúc khởi động chỉ làm in thêm log boot, vô hại
#define PIN_ENC_R_B         4

// ---------------------------------------------------------------------------
//  LiDAR LDS-006 trên Serial2 (UART2), mỗi dây data qua điện trở 1 kΩ
//  Dây: đỏ = 5 V (buck), đen = GND, xanh lá = TX LiDAR, xanh dương = RX LiDAR
// ---------------------------------------------------------------------------
#define LIDAR_SERIAL        Serial2
#define PIN_LIDAR_RX        13   // ESP32 NGHE  <- chân TX của LiDAR (xanh lá)
#define PIN_LIDAR_TX        14   // ESP32 GỬI   -> chân RX của LiDAR (xanh dương)

// ---------------------------------------------------------------------------
//  LED trạng thái (LED xanh trên board DevKit), -1 = tắt
//    nháy nhanh : đang kết nối Wi-Fi
//    nháy chậm  : có Wi-Fi, đang chờ micro-ROS agent
//    sáng liên tục: đã kết nối agent
//    nháy kép   : failsafe / lỗi động cơ
// ---------------------------------------------------------------------------
#define PIN_STATUS_LED      2
