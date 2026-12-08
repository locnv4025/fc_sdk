/* =====================================================================
 *  rc_ctrl.h — phía BỘ ĐIỀU KHIỂN của đường điều khiển UART (rc_link).
 *
 *  Chạy trên MCU thứ hai (tay cầm tự làm, ESP32, STM32...) có cùng
 *  sm_hal của fc_sdk. Đọc cần (ADC) + công tắc (GPIO), gửi RCL_MSG_RC
 *  sang FC, nhận RCL_MSG_STATUS về.
 *
 *  Nối dây (chéo):  TX bộ điều khiển -> RX FC,  RX bộ điều khiển <- TX FC,
 *  chung GND. Cùng baud hai đầu (mặc định ví dụ 115200). Có thể chèn
 *  module radio UART trong suốt (HC-12, LoRa E32, BLE UART...) ở giữa.
 *
 *  Dùng:
 *      rc_ctrl_cfg_t cfg = { .uart = u, .adc = a, ... };
 *      rc_ctrl_init(&cfg);
 *      mỗi 20 ms (50 Hz): rc_ctrl_step();
 * =====================================================================
 */
#ifndef CTRL_RC_CTRL_H
#define CTRL_RC_CTRL_H

#include "sm_types.h"
#include "sm_hal_uart.h"
#include "sm_hal_adc.h"
#include "sm_hal_io.h"
#include "rc_link.h"

/* Thứ tự kênh phải khớp FC_RC_CH_* của FC (mặc định):
 * 0 roll, 1 pitch, 2 throttle, 3 yaw, 4 alt hold, 5 arm, 6-7 tự do. */
#define RC_CTRL_STICKS     4
#define RC_CTRL_SWITCHES   4      /* kênh 4..7 */

typedef struct {
    sm_hal_uart_t *uart;                       /* bắt buộc */

    /* Cần analog. adc = NULL -> không đọc ADC, cấp giá trị bằng
     * rc_ctrl_set_channel() (ví dụ lấy từ gamepad USB, PC...). */
    sm_hal_adc_t  *adc;
    uint8_t        adc_index[RC_CTRL_STICKS];  /* index trả từ sm_hal_adc_add_channel */
    int32_t        stick_min_mv[RC_CTRL_STICKS];
    int32_t        stick_max_mv[RC_CTRL_STICKS];
    bool           stick_invert[RC_CTRL_STICKS];

    /* Công tắc cho kênh 4..7. NULL = kênh đó luôn 1000 µs.
     * Mức 1 (SET) -> 2000 µs. Gợi ý: sw[1] = công tắc ARM (kênh 5). */
    sm_hal_io_t   *sw[RC_CTRL_SWITCHES];
} rc_ctrl_cfg_t;

int32_t rc_ctrl_init(const rc_ctrl_cfg_t *cfg);

/* Ghi đè một kênh (µs, 1000..2000). Dùng khi không có ADC/công tắc. */
void    rc_ctrl_set_channel(uint8_t ch, uint16_t us);

/* Gọi đều ~50 Hz: đọc đầu vào, gửi 1 khung RC, xử lý khung đến. */
void    rc_ctrl_step(void);

/* Trạng thái FC mới nhất. Trả false nếu chưa nhận được lần nào.
 * *age_ms = thời gian từ khung cuối (> 200 ms coi như mất liên lạc). */
bool    rc_ctrl_fc_status(rcl_status_t *out, uint32_t *age_ms);

/* Giá trị kênh đang gửi (để hiển thị/debug). */
uint16_t rc_ctrl_channel(uint8_t ch);

#endif /* CTRL_RC_CTRL_H */
