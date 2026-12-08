/* =====================================================================
 *  fc.h — API cấp ứng dụng của flight controller.
 *
 *  Ứng dụng (examples/<platform>) làm 4 việc:
 *    1. Tạo các object sm_hal (spi, pwm, uart, adc, io, timer, capture)
 *       và điền vào fc_board_t.
 *    2. fc_init(&board)   — init cảm biến, motor ra FC_MOTOR_OFF_US.
 *    3. Đăng ký rc_ppm_on_edge làm callback của sm_hal_capture (cạnh lên),
 *       đăng ký callback timer FC_LOOP_HZ để đánh thức vòng lặp.
 *    4. Mỗi tick timer: fc_step()   (từ main loop hoặc task, KHÔNG từ ISR)
 * =====================================================================
 */
#ifndef FC_FC_H
#define FC_FC_H

#include "sm_types.h"
#include "sm_hal_spi.h"
#include "sm_hal_pwm.h"
#include "sm_hal_dshot.h"
#include "sm_hal_uart.h"
#include "sm_hal_adc.h"
#include "sm_hal_io.h"
#include "fc_config.h"
#include "rc_ppm.h"

typedef struct {
    sm_hal_spi_t  *imu_spi;          /* bắt buộc: ICM-20602 */
    sm_hal_spi_t  *baro_spi;         /* NULL = không có baro, tắt alt hold */
    sm_hal_pwm_t  *motor_pwm[4];     /* M1..M4, có thể dùng chung object */
    uint8_t        motor_index[4];   /* index trả từ sm_hal_pwm_add_channel, hoặc
                                        sm_hal_dshot_add_channel khi dùng DShot */
    sm_hal_dshot_t *motor_dshot;     /* != NULL: ESC chạy DShot, motor_pwm bỏ qua.
                                        Lõi FC vẫn tính bằng µs, ánh xạ
                                        FC_MOTOR_OFF_US..FC_MOTOR_MAX_US -> 0, 48..2047 */
    sm_hal_uart_t *tlm_uart;         /* NULL = không telemetry */
    sm_hal_uart_t *rc_uart;          /* NULL = không điều khiển qua UART;
                                        được phép trùng tlm_uart */
    sm_hal_adc_t  *vbat_adc;         /* NULL = không đo pin */
    uint8_t        vbat_index;
    sm_hal_io_t   *led_green;        /* NULL được */
    sm_hal_io_t   *led_red;          /* NULL được */
} fc_board_t;

typedef enum {
    FC_STATE_FAULT = 0,      /* IMU lỗi: motor tắt, chờ reset */
    FC_STATE_CALIBRATING,    /* hiệu chuẩn gyro + mốc baro, giữ yên */
    FC_STATE_DISARMED,
    FC_STATE_ARMED,
    FC_STATE_FAILSAFE        /* mất link khi đang bay: tự hạ */
} fc_state_t;

/* Lý do không cho arm (bitmask, gửi trong dòng status). */
enum {
    FC_ARMBLOCK_NO_LINK     = 1u << 0,
    FC_ARMBLOCK_THROTTLE    = 1u << 1,
    FC_ARMBLOCK_ALTHOLD_SW  = 1u << 2,
    FC_ARMBLOCK_TILT        = 1u << 3,
    FC_ARMBLOCK_NOT_READY   = 1u << 4,   /* đang calib / fault */
    FC_ARMBLOCK_SWITCH_EDGE = 1u << 5,   /* công tắc arm đang bật từ trước */
    FC_ARMBLOCK_BUSY        = 1u << 6    /* đang phân tích rung */
};

typedef struct {
    fc_state_t state;
    uint32_t   arm_block;
    bool       rc_link;
    uint8_t    rc_source;             /* FC_RC_SRC_NONE / PPM / UART */
    bool       baro_ok;
    bool       althold;
    bool       vbat_low;
    float      roll_deg, pitch_deg, yaw_deg;
    float      rate_dps[3];
    float      alt_cm, vel_cms, acc_bias;
    float      vbat_v;
    float      throttle_us;           /* ga trước mixer */
    float      hover_us;              /* ước lượng ga hover */
    uint16_t   motor_us[4];
    uint32_t   exec_max_us;           /* thời gian fc_step dài nhất */
    uint32_t   period_max_us;         /* khoảng giữa 2 lần gọi dài nhất */
    uint32_t   overruns;              /* số lần gọi trễ > 1.5 chu kỳ */
    uint32_t   imu_errors;
    uint32_t   rcl_frames;            /* khung rc_link hợp lệ đã nhận */
    uint32_t   rcl_errors;            /* CRC/độ dài/nội dung sai */
} fc_status_t;

int32_t            fc_init(const fc_board_t *board);
void               fc_step(void);
fc_state_t         fc_get_state(void);
const fc_status_t *fc_get_status(void);
/* Xoá các bộ đếm max/overrun (gửi kèm lệnh STATUS,RESET). */
void               fc_reset_stats(void);

#endif /* FC_FC_H */
