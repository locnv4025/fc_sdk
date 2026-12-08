/*
 * esc_dshot.h — giao thức DShot cho ESC (BLHeli_S, Bluejay, BLHeli_32,
 * AM32). Chỉ gọi sm_hal_dshot, không phụ thuộc MCU.
 *
 * Khung 16 bit: [giá trị 11 bit][telemetry 1 bit][CRC 4 bit], MSB trước.
 *   0        : dừng motor. ESC cần nhận 0 liên tục ~1-2 s để arm.
 *   1..47    : lệnh đặc biệt, CHỈ gửi khi motor đang dừng.
 *   48..2047 : ga (2000 bước). Không cần calib dải ga như PWM.
 */
#ifndef SDK_DRIVERS_ESC_DSHOT_H_
#define SDK_DRIVERS_ESC_DSHOT_H_
#include "sm_types.h"
#include "sm_hal_dshot.h"

#define ESC_DSHOT_MOTORS        4u
#define ESC_DSHOT_THR_MIN       48u
#define ESC_DSHOT_THR_MAX       2047u

typedef enum {
    ESC_DSHOT_CMD_MOTOR_STOP            = 0,
    ESC_DSHOT_CMD_BEEP1                 = 1,
    ESC_DSHOT_CMD_BEEP2                 = 2,
    ESC_DSHOT_CMD_BEEP3                 = 3,
    ESC_DSHOT_CMD_BEEP4                 = 4,
    ESC_DSHOT_CMD_BEEP5                 = 5,
    ESC_DSHOT_CMD_ESC_INFO              = 6,
    ESC_DSHOT_CMD_SPIN_DIRECTION_1      = 7,
    ESC_DSHOT_CMD_SPIN_DIRECTION_2      = 8,
    ESC_DSHOT_CMD_3D_MODE_OFF           = 9,
    ESC_DSHOT_CMD_3D_MODE_ON            = 10,
    ESC_DSHOT_CMD_SAVE_SETTINGS         = 12,
    ESC_DSHOT_CMD_SPIN_DIRECTION_NORMAL = 20,
    ESC_DSHOT_CMD_SPIN_DIRECTION_REVERSED = 21
} esc_dshot_cmd_t;

/* Đóng gói 1 khung. _value > 2047 bị kẹp. */
uint16_t esc_dshot_frame(uint16_t _value, bool _telemetry);

/* Ánh xạ độ rộng xung kiểu PWM sang giá trị DShot, để lõi FC giữ nguyên
 * đơn vị µs:  _us <= _off_us -> 0 (dừng),
 *             _off_us < _us  -> 48..2047 tuyến tính tới _max_us. */
uint16_t esc_dshot_from_us(uint16_t _us, uint16_t _off_us, uint16_t _max_us);

/* Ghi ga cho 4 motor. _index[i] = index kênh (từ sm_hal_dshot_add_channel)
 * của motor i. */
int32_t esc_dshot_write_us(sm_hal_dshot_t *_dshot, const uint8_t _index[ESC_DSHOT_MOTORS],
                           const uint16_t _us[ESC_DSHOT_MOTORS],
                           uint16_t _off_us, uint16_t _max_us);

/* Gửi 1 khung lệnh (bit telemetry = 1) cho motor có bit trong _motor_mask
 * (bit i = motor i), motor còn lại nhận 0. Chỉ gọi khi đã disarm.
 * Lệnh 7..21 phải gửi liên tiếp >= 6 lần mới có tác dụng; đổi chiều
 * quay xong gửi tiếp SAVE_SETTINGS (cũng >= 6 lần). */
int32_t esc_dshot_command(sm_hal_dshot_t *_dshot, const uint8_t _index[ESC_DSHOT_MOTORS],
                          uint8_t _motor_mask, esc_dshot_cmd_t _cmd);

#endif /* SDK_DRIVERS_ESC_DSHOT_H_ */
