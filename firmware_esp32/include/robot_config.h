// =============================================================================
//  robot_config.h — Thông số robot 2WD vi sai (2 bánh chủ động + 1 bánh mắt
//  trâu): cơ khí, PID, failsafe, ROS 2 và LiDAR LDS-006.
//  Phần cứng: L298N giữ jumper ENA/ENB, LiDAR LDS-006 4 dây, motor GA37 có encoder.
// =============================================================================
#pragma once

// ===========================================================================
//  1. CƠ KHÍ & ENCODER
// ===========================================================================
#define WHEEL_RADIUS_M          0.055f    // bán kính bánh chủ động (m): bánh hồng Ø110 (đo lại bằng thước)
#define WHEEL_SEPARATION_M      0.200f    // khoảng cách tâm 2 bánh chủ động (m), đo trên xe thật 09/12

// Số xung/vòng của MỘT kênh encoder, đo tại trục bánh xe
// (JGA25-370: 11 xung/vòng motor x hộp số 1:34 = 374).
#define ENCODER_PPR             374
// Firmware giải mã x4 (ngắt CHANGE trên cả kênh A và B): 374 x 4 = 1496 tick/vòng.
#define ENCODER_TICKS_PER_REV   (ENCODER_PPR * 4)

// Đảo chiều (0/1). Quy ước sau khi đảo: gửi lệnh tiến thì CẢ HAI bánh lăn về
// phía trước và encoder của cả hai đếm DƯƠNG (/joint_states position tăng).
// Hai motor lắp đối xứng gương nên thường phải đảo một bên.
#define MOTOR_LEFT_INVERTED     0
#define MOTOR_RIGHT_INVERTED    1
#define ENCODER_LEFT_INVERTED   0
#define ENCODER_RIGHT_INVERTED  1

// Encoder chỉ còn 1 kênh chạy (chip Hall kênh B hỏng). 1 = chỉ đếm kênh A
// (chân PIN_ENC_*_A), mỗi cạnh tính 2 tick nên ENCODER_TICKS_PER_REV giữ nguyên;
// chiều quay lấy theo dấu lệnh motor (lệnh tiến -> đếm dương), nên cờ
// ENCODER_*_INVERTED của bánh đó không còn tác dụng. Bánh bị đẩy ngược bằng tay
// lúc không có lệnh sẽ đếm sai chiều.
#define ENCODER_LEFT_SINGLE_CHANNEL   0
#define ENCODER_RIGHT_SINGLE_CHANNEL  1   // bánh phải: chip Hall kênh B (chân hàn 6) hỏng

// ===========================================================================
//  1b. CHẾ ĐỘ KHÔNG ENCODER (tạm thời, khi encoder chưa chạy)
//  1 = bình thường: PID vận tốc + odometry từ encoder.
//  0 = VÒNG HỞ: duty PWM tính thẳng từ /cmd_vel theo mô hình dưới đây,
//      KHÔNG đoán vị trí: /odom và TF odom -> base_footprint đứng yên ở gốc.
//      Chạy SLAM với encoders:=false để slam_toolbox tự tìm vị trí xe hoàn
//      toàn bằng so khớp LiDAR.
//      Không có phát hiện kẹt bánh (cần encoder). Encoder vẫn được đọc và in
//      ra [STAT] (tick, pin) để tiếp tục dò lỗi.
// ===========================================================================
#define USE_WHEEL_ENCODERS      0
// Tốc độ bánh (rad/s) khi duty = 1, xe chạy trên sàn. Chỉnh (Phụ lục E, A.4):
// teleop 0.10 m/s trong 10 s (đúng ra 1 m), đo quãng đường thật d (m) rồi đặt
// giá trị mới = giá trị cũ x d.
#define OPENLOOP_FULL_SPEED_RAD_S  10.0f
// Duty nhỏ nhất để bánh bắt đầu lăn trên sàn (thử tăng dần tới khi xe nhích).
#define OPENLOOP_MIN_DUTY          0.30f

// ===========================================================================
//  2. GIỚI HẠN VẬN TỐC
// ===========================================================================
// Tốc độ bánh tối đa khi có tải (rad/s). JGA25-370 1:34 @12V không tải ~190 rpm
// (~20 rad/s); để dư địa cho PID nên đặt ~75–80 % giá trị đo được.
#define MAX_WHEEL_SPEED_RAD_S   15.0f
#define MAX_LINEAR_VEL_MPS      0.40f     // kẹp /cmd_vel linear.x (m/s)
#define MAX_ANGULAR_VEL_RAD_S   3.0f      // kẹp /cmd_vel angular.z (rad/s)

// ===========================================================================
//  3. PID VẬN TỐC BÁNH (mỗi bánh một bộ, chạy ở CONTROL_LOOP_HZ)
//     Sai số tính bằng rad/s, đầu ra là duty PWM chuẩn hoá -1.0 … +1.0.
//     Kinh nghiệm chỉnh: tăng KP tới khi bám nhanh nhưng chưa rung, rồi tăng KI
//     để triệt sai số xác lập; KD thường để 0 vì vận tốc đo từ encoder nhiễu.
// ===========================================================================
#define PID_KP                  0.05f
#define PID_KI                  0.60f
#define PID_KD                  0.0f
#define PID_INTEGRAL_LIMIT      0.80f     // anti-windup: |thành phần I| <= giá trị này (duty)
#define PID_D_FILTER_TAU_S      0.02f     // hằng số thời gian lọc thông thấp thành phần D
#define MOTOR_MAX_DUTY          1.0f      // giảm (vd 0.6) nếu điện áp nguồn > định mức motor
#define WHEEL_VEL_FILTER_ALPHA  0.5f      // lọc EMA vận tốc đo, 1.0 = không lọc

// ===========================================================================
//  4. VÒNG ĐIỀU KHIỂN & FAILSAFE
// ===========================================================================
#define CONTROL_LOOP_HZ         50        // PID + odometry (task Core 1)
#define ODOM_PUBLISH_HZ         30        // /odom, /joint_states, /tf

// Mất kết nối Wi-Fi / micro-ROS agent quá thời gian này -> NGẮT động cơ ngay,
// chỉ chạy lại khi có kết nối và nhận được /cmd_vel MỚI.
#define FAILSAFE_TIMEOUT_MS     500
// Không nhận /cmd_vel mới quá thời gian này -> vận tốc đặt về 0 (dừng mềm).
// Giống cmd_vel_timeout của diff_drive_controller. Đặt 0 để tắt.
#define CMD_VEL_TIMEOUT_MS      500
// Khi failsafe / dừng: L298N luôn PHANH (IN1 = IN2 = 0) vì jumper giữ EN luôn bật.
// Bảo vệ động cơ: ngắt khi duty bão hoà mà bánh quay NGƯỢC chiều (sai chiều
// motor/encoder) hoặc gần như KHÔNG quay (kẹt bánh / tuột dây encoder).
// Lỗi được xoá khi nhận /cmd_vel = 0.
#define DRIVE_FAULT_DETECTION   1

// ===========================================================================
//  5. ROS 2 / micro-ROS
// ===========================================================================
#define ROS_NODE_NAME           "esp32_base"
#define ROS_NAMESPACE           ""
#define ROS_DOMAIN_ID           0         // phải trùng ROS_DOMAIN_ID trên Laptop

#define TOPIC_CMD_VEL           "cmd_vel"
#define TOPIC_ODOM              "odom"
#define TOPIC_JOINT_STATES      "joint_states"
#define TOPIC_TF                "tf"

#define ODOM_FRAME_ID           "odom"
#define BASE_FRAME_ID           "base_footprint"
#define LEFT_WHEEL_JOINT_NAME   "left_wheel_joint"   // phải trùng tên joint trong URDF
#define RIGHT_WHEEL_JOINT_NAME  "right_wheel_joint"

// 1 = firmware broadcast TF odom -> base_footprint (30 Hz).
// Đặt 0 nếu dùng robot_localization (EKF) để phát TF này.
#define PUBLISH_ODOM_TF         1

// Phương sai (đường chéo ma trận covariance) gửi kèm /odom.
#define ODOM_COV_POSE_XY        1e-3
#define ODOM_COV_POSE_YAW       1e-2
#define ODOM_COV_TWIST_VX       1e-3      // dùng cho cả vy (robot vi sai: vy ~ 0)
#define ODOM_COV_TWIST_WZ       1e-2
#define ODOM_COV_UNUSED         1e3       // z, roll, pitch, vz, wx, wy (không đo)

// Đồng bộ đồng hồ với agent để đóng dấu thời gian ROS cho /odom, /tf và LiDAR.
#define TIME_SYNC_PERIOD_MS     10000

// ===========================================================================
//  6. LIDAR LDS-006 -> UDP (Laptop lắng nghe cổng này, IP = AGENT_IP trong secrets.h)
// ===========================================================================
#define LIDAR_UDP_PORT          8889
#define LIDAR_SCAN_BINS         360       // số tia/vòng (360 = 1°/tia). Tối đa 476
#define LIDAR_SEND_INTENSITY    1         // 1 = gửi kèm cường độ (uint8) mỗi tia
#define LIDAR_YAW_OFFSET_DEG    0.0f      // bù góc lắp LiDAR (độ, ngược chiều kim đồng hồ là dương)

#define LIDAR_RANGE_MIN_M       0.12f
#define LIDAR_RANGE_MAX_M       8.0f
// Góc LDS-006 tăng theo chiều kim đồng hồ (nhìn từ trên xuống) -> firmware đổi sang
// ngược chiều kim đồng hồ theo chuẩn ROS (REP-103). Scan trong RViz lật gương thì đổi.
#define LIDAR_ANGLE_CLOCKWISE   1
// Motor quét nối sẵn bên trong LiDAR 4 dây: có điện là tự quay, ESP32 không điều tốc.

// ===========================================================================
//  7. FreeRTOS & gỡ lỗi (nâng cao)
// ===========================================================================
#define CONTROL_TASK_CORE       1         // PID, odometry, failsafe
#define CONTROL_TASK_PRIORITY   10
#define MICROROS_TASK_CORE      1         // micro-ROS: /cmd_vel, /odom, /joint_states, /tf
#define MICROROS_TASK_PRIORITY  5
#define LIDAR_TASK_CORE         0         // LiDAR -> UDP (cùng core với Wi-Fi stack)
#define LIDAR_TASK_PRIORITY     4

#define WIFI_HOSTNAME           "esp32-amr"
#define SERIAL_BAUD             115200
#define STATUS_PRINT_PERIOD_MS  1000      // in trạng thái ra Serial, 0 = tắt
