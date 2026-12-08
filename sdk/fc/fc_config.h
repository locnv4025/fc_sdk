/* =====================================================================
 *  fc_config.h — thông số build-time của core
 *
 *  Mọi macro đều bọc #ifndef: muốn đổi cho một board cụ thể thì
 *    - định nghĩa trước bằng -D trong build system, hoặc
 *    - tạo fc_config_user.h và build với -DFC_CONFIG_USER
 *  thay vì sửa file này.
 *
 *  Gain PID KHÔNG nằm ở đây — chúng là tham số runtime (sửa được qua
 *  telemetry), xem core/params.c.
 * =====================================================================
 */
#ifndef FC_CONFIG_H
#define FC_CONFIG_H

#ifdef FC_CONFIG_USER
#include "fc_config_user.h"
#endif

/* Thuộc tính cho hàm FC chạy trong ISR (rc_ppm_on_edge). ESP-IDF cài
 * ISR với ESP_INTR_FLAG_IRAM thì định nghĩa = IRAM_ATTR. */
#ifndef FC_ISR_FUNC
#define FC_ISR_FUNC
#endif

/* ---------------- nhịp vòng lặp ---------------- */

/* Tần số gọi fc_step(). 500 Hz cho Nyquist 250 Hz — đủ để notch bắt
 * được rung motor cỡ 150-230 Hz (A2212 2200KV trên 3S). 250 Hz vẫn
 * chạy được nhưng phải hạ DLPF gyro xuống 41 Hz để chống alias. */
#ifndef FC_LOOP_HZ
#define FC_LOOP_HZ              500
#endif
#define FC_DT_S                 (1.0f / (float)FC_LOOP_HZ)
#define FC_LOOP_PERIOD_US       (1000000UL / FC_LOOP_HZ)

/* ---------------- IMU ICM-20602 ---------------- */

/* DLPF_CFG ghi vào thanh ghi CONFIG (0x1A). Theo bảng CONFIG trong
 * datasheet ICM-20602 (kiểm tra lại đúng revision):
 *   2 -> gyro BW ~92 Hz, trễ ~3.9 ms
 *   3 -> gyro BW ~41 Hz, trễ ~5.9 ms
 *   5 -> gyro BW ~10 Hz, trễ ~17.9 ms  (giá trị của V1 — quá chậm)
 * Mặc định chọn theo nhịp vòng lặp để không alias. */
#ifndef FC_ICM_GYRO_DLPF_CFG
#  if FC_LOOP_HZ >= 500
#    define FC_ICM_GYRO_DLPF_CFG  2
#  else
#    define FC_ICM_GYRO_DLPF_CFG  3
#  endif
#endif

/* A_DLPF_CFG ghi vào ACCEL_CONFIG2 (0x1D). 5 -> ~10 Hz, đủ cho góc. */
#ifndef FC_ICM_ACCEL_DLPF_CFG
#define FC_ICM_ACCEL_DLPF_CFG   5
#endif

/* Offset gia tốc kế (g), lấy từ tools/accel_offset_calibration. */
#ifndef FC_ACC_OFFSET_X_G
#define FC_ACC_OFFSET_X_G       (0.0093f)
#endif
#ifndef FC_ACC_OFFSET_Y_G
#define FC_ACC_OFFSET_Y_G       (0.0319f)
#endif
#ifndef FC_ACC_OFFSET_Z_G
#define FC_ACC_OFFSET_Z_G       (-0.0126f)
#endif

/* Hướng lắp IMU: nhân dấu từng trục (gyro + accel cùng lúc). */
#ifndef FC_IMU_SIGN_X
#define FC_IMU_SIGN_X           (1.0f)
#endif
#ifndef FC_IMU_SIGN_Y
#define FC_IMU_SIGN_Y           (1.0f)
#endif
#ifndef FC_IMU_SIGN_Z
#define FC_IMU_SIGN_Z           (1.0f)
#endif

/* Số lần đọc IMU lỗi liên tiếp trước khi vào FAULT (disarm). */
#ifndef FC_IMU_FAIL_LIMIT
#define FC_IMU_FAIL_LIMIT       20
#endif

/* ---------------- lọc gyro ---------------- */

/* LPF biquad Butterworth sau DLPF phần cứng. 0 = tắt. */
#ifndef FC_GYRO_LPF_HZ
#define FC_GYRO_LPF_HZ          100.0f
#endif

/* Notch tĩnh. Đo tần số bằng lệnh VIBE trước khi bật. */
#ifndef FC_GYRO_NOTCH_ENABLE
#define FC_GYRO_NOTCH_ENABLE    0
#endif
#ifndef FC_GYRO_NOTCH_HZ
#define FC_GYRO_NOTCH_HZ        180.0f
#endif
#ifndef FC_GYRO_NOTCH_BW_HZ
#define FC_GYRO_NOTCH_BW_HZ     40.0f
#endif

/* LPF PT1 cho D-term của mọi PID. */
#ifndef FC_DTERM_LPF_HZ
#define FC_DTERM_LPF_HZ         60.0f
#endif

/* ---------------- Kalman 1D góc (roll/pitch) ---------------- */

#ifndef FC_KF_GYRO_SD_DPS
#define FC_KF_GYRO_SD_DPS       4.0f    /* nhiễu quá trình */
#endif
#ifndef FC_KF_ACC_SD_DEG
#define FC_KF_ACC_SD_DEG        3.0f    /* nhiễu đo góc từ accel */
#endif

/* ---------------- EKF độ cao ---------------- */

#ifndef FC_EKF_ACC_VAR
#define FC_EKF_ACC_VAR          (30.0f * 30.0f)   /* (cm/s^2)^2 */
#endif
#ifndef FC_EKF_BARO_VAR
#define FC_EKF_BARO_VAR         (30.0f * 30.0f)   /* cm^2 */
#endif
#ifndef FC_EKF_BIAS_VAR
#define FC_EKF_BIAS_VAR         (0.3f * 0.3f)
#endif
#ifndef FC_EKF_BIAS_LIMIT
#define FC_EKF_BIAS_LIMIT       60.0f             /* cm/s^2 */
#endif

/* Số mẫu baro MỚI lấy trung bình làm mốc 0 cm (50 mẫu ở 50 Hz = 1 s). */
#ifndef FC_BARO_REF_SAMPLES
#define FC_BARO_REF_SAMPLES     50
#endif
/* Sau khi calib gyro xong mà quá thời gian này chưa có đủ mẫu baro
 * mới (baro trả lời SPI nhưng không báo drdy) -> bỏ baro, vẫn cho arm. */
#ifndef FC_BARO_REF_TIMEOUT_MS
#define FC_BARO_REF_TIMEOUT_MS  3000
#endif
#ifndef FC_BARO_SEA_LEVEL_HPA
#define FC_BARO_SEA_LEVEL_HPA   1013.25f
#endif

/* ---------------- hiệu chuẩn gyro lúc khởi động ---------------- */

#ifndef FC_GYRO_CAL_TIME_MS
#define FC_GYRO_CAL_TIME_MS     2000
#endif
/* Nếu (max - min) một trục vượt ngưỡng này trong lúc calib -> drone bị
 * động, bắt đầu lại. */
#ifndef FC_GYRO_CAL_MOTION_DPS
#define FC_GYRO_CAL_MOTION_DPS  3.0f
#endif

/* ---------------- receiver ---------------- */

#ifndef FC_RC_PPM_SYNC_US
#define FC_RC_PPM_SYNC_US       3000
#endif
#ifndef FC_RC_PPM_MIN_US
#define FC_RC_PPM_MIN_US        800
#endif
#ifndef FC_RC_PPM_MAX_US
#define FC_RC_PPM_MAX_US        2200
#endif
#ifndef FC_RC_TIMEOUT_MS
#define FC_RC_TIMEOUT_MS        100
#endif

/* Phát hiện failsafe của receiver: FS-iA6B (và nhiều RX khác) VẪN phát
 * PPM khi mất sóng. Cài failsafe trên tay cầm để ga ra < giá trị này
 * (ví dụ 900 µs) — FC coi đó là mất link. 0 = tắt kiểm tra. */
#ifndef FC_RC_FS_THROTTLE_US
#define FC_RC_FS_THROTTLE_US    950
#endif

/* Ánh xạ kênh (index 0-based trong frame PPM). */
#ifndef FC_RC_CH_ROLL
#define FC_RC_CH_ROLL           0
#endif
#ifndef FC_RC_CH_PITCH
#define FC_RC_CH_PITCH          1
#endif
#ifndef FC_RC_CH_THROTTLE
#define FC_RC_CH_THROTTLE       2
#endif
#ifndef FC_RC_CH_YAW
#define FC_RC_CH_YAW            3
#endif
#ifndef FC_RC_CH_ALTHOLD
#define FC_RC_CH_ALTHOLD        4
#endif
/* Kênh công tắc arm. -1 = không có công tắc, arm bằng cần
 * (ga thấp + yaw phải hết 1 s; ga thấp + yaw trái hết 1 s để disarm). */
#ifndef FC_RC_CH_ARM
#define FC_RC_CH_ARM            5
#endif
#ifndef FC_RC_SWITCH_ON_US
#define FC_RC_SWITCH_ON_US      1500
#endif

/* ---------------- nguồn điều khiển: PPM và/hoặc UART (rc_link) -------- */

#define FC_RC_SRC_NONE          0
#define FC_RC_SRC_PPM           1
#define FC_RC_SRC_UART          2

/* Nguồn ưu tiên. Board không có phần cứng cho nguồn này (rc_uart = NULL
 * hoặc không cắm PPM) thì tự dùng nguồn còn lại. */
#ifndef FC_RC_PRIMARY
#define FC_RC_PRIMARY           FC_RC_SRC_UART
#endif
/* 1: nguồn ưu tiên mất link -> chuyển sang nguồn kia nếu nó đang sống.
 * 0: chỉ dùng nguồn ưu tiên, mất là FAILSAFE. */
#ifndef FC_RC_FALLBACK
#define FC_RC_FALLBACK          1
#endif
/* Tần số FC gửi RCL_MSG_STATUS về bộ điều khiển. 0 = không gửi. */
#ifndef FC_RCL_STATUS_HZ
#define FC_RCL_STATUS_HZ        20
#endif

/* ---------------- cần điều khiển ---------------- */

#ifndef FC_STICK_DEADBAND
#define FC_STICK_DEADBAND       0.03f     /* 0..1 hành trình */
#endif
#ifndef FC_STICK_EXPO
#define FC_STICK_EXPO           0.50f
#endif
#ifndef FC_MAX_ANGLE_DEG
#define FC_MAX_ANGLE_DEG        55.0f     /* góc khi hết cần */
#endif
#ifndef FC_MAX_TILT_DEG
#define FC_MAX_TILT_DEG         60.0f     /* kẹp cứng setpoint */
#endif
#ifndef FC_YAW_RATE_MAX_DPS
#define FC_YAW_RATE_MAX_DPS     75.0f     /* V1: 0.15 dps/µs * 500 µs */
#endif
#ifndef FC_ALT_STICK_RATE_CMS
#define FC_ALT_STICK_RATE_CMS   100.0f    /* tốc độ dời setpoint khi hết cần */
#endif

/* ---------------- ga / motor ---------------- */

#ifndef FC_MOTOR_OFF_US
#define FC_MOTOR_OFF_US         1000
#endif
#ifndef FC_MOTOR_IDLE_US
#define FC_MOTOR_IDLE_US        1180
#endif
#ifndef FC_MOTOR_MAX_US
#define FC_MOTOR_MAX_US         2000
#endif
#ifndef FC_THROTTLE_MAX_US
#define FC_THROTTLE_MAX_US      1800      /* chừa headroom cho điều khiển */
#endif
/* Dưới mức này (không bật alt hold) = "đang ở mặt đất": motor idle,
 * xoá tích phân. */
#ifndef FC_THROTTLE_LOW_US
#define FC_THROTTLE_LOW_US      1050
#endif

/* ---------------- arm / an toàn ---------------- */

#ifndef FC_ARM_MAX_TILT_DEG
#define FC_ARM_MAX_TILT_DEG     25.0f
#endif
#ifndef FC_ARM_STICK_HOLD_MS
#define FC_ARM_STICK_HOLD_MS    1000
#endif
#ifndef FC_CRASH_TILT_DEG
#define FC_CRASH_TILT_DEG       80.0f
#endif
#ifndef FC_CRASH_TIME_MS
#define FC_CRASH_TIME_MS        500
#endif

/* Failsafe khi đang bay mà mất link:
 *  - giữ ngang (angle = 0, yaw rate = 0)
 *  - có baro: hạ với vận tốc FC_FS_DESCENT_CMS qua vòng velocity
 *  - không baro: ga = FC_FS_THROTTLE_US (0 = dùng ước lượng hover)
 *  - sau FC_FS_DISARM_MS thì disarm
 *  - link trở lại liên tục FC_FS_RECOVER_MS thì trả quyền cho phi công */
#ifndef FC_FS_DESCENT_CMS
#define FC_FS_DESCENT_CMS       50.0f
#endif
#ifndef FC_FS_THROTTLE_US
#define FC_FS_THROTTLE_US       0
#endif
#ifndef FC_FS_DISARM_MS
#define FC_FS_DISARM_MS         10000
#endif
#ifndef FC_FS_RECOVER_MS
#define FC_FS_RECOVER_MS        300
#endif

/* ---------------- giữ độ cao ---------------- */

#ifndef FC_ALT_VEL_MAX_CMS
#define FC_ALT_VEL_MAX_CMS      100.0f
#endif
/* Setpoint không được chạy trước độ cao thực quá khoảng này. */
#ifndef FC_ALT_SP_LEAD_CM
#define FC_ALT_SP_LEAD_CM       150.0f
#endif
/* Tần số cắt của bộ lọc ước lượng ga hover (dùng cho failsafe). */
#ifndef FC_HOVER_EST_HZ
#define FC_HOVER_EST_HZ         0.3f
#endif

/* ---------------- pin ---------------- */

#ifndef FC_VBAT_DIVIDER
#define FC_VBAT_DIVIDER         11.0f     /* V_pin * hệ số = V_pin_LiPo */
#endif
#ifndef FC_VBAT_LOW_MV
#define FC_VBAT_LOW_MV          10500     /* 3S x 3.5 V */
#endif
#ifndef FC_VBAT_RATE_HZ
#define FC_VBAT_RATE_HZ         10
#endif

/* ---------------- telemetry ---------------- */

#ifndef FC_TLM_RATE_HZ
#define FC_TLM_RATE_HZ          20
#endif
#ifndef FC_TLM_STATUS_RATE_HZ
#define FC_TLM_STATUS_RATE_HZ   2
#endif

/* ---------------- phân tích rung ---------------- */

#ifndef FC_VIBE_ENABLE
#define FC_VIBE_ENABLE          1
#endif
#ifndef FC_VIBE_SAMPLES
#define FC_VIBE_SAMPLES         1024      /* int16 -> 2 KB RAM */
#endif
#ifndef FC_VIBE_FMIN_HZ
#define FC_VIBE_FMIN_HZ         20
#endif
#ifndef FC_VIBE_FSTEP_HZ
#define FC_VIBE_FSTEP_HZ        2
#endif

#endif /* FC_CONFIG_H */
