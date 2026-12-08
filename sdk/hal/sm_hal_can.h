/*
 * sm_hal_can.h — CAN 2.0 (classic, tối đa 8 byte), form giống ev-sdk.
 *
 * Gửi: không chặn, SM_ERR_BUSY khi hết mailbox/FIFO TX.
 * Nhận: hai cách, dùng một hoặc cả hai:
 *   - callback rx (chạy trong ISR) — platform phải được gọi từ ngắt RX
 *     (STM32: sm_hal_stm32_can_rx_fifo0, xem sm_hal_stm32.h);
 *   - sm_hal_can_read (task) — lấy từ hàng đợi ISR nếu ngắt đã nối,
 *     ngược lại đọc thẳng FIFO phần cứng (polling).
 *
 * _channel tuỳ platform:
 *   STM32 : CAN_HandleTypeDef* (bxCAN: F405/F446...) hoặc
 *           FDCAN_HandleTypeDef* (G4, chạy chế độ classic). F401/F411
 *           không có CAN: init trả NULL.
 *   RA4M2 : can_instance_t* (r_can)
 *   ESP32 : chưa hỗ trợ (init trả NULL)
 *   host  : NULL
 */
#ifndef SDK_HAL_SM_HAL_CAN_H_
#define SDK_HAL_SM_HAL_CAN_H_
#include "sm_types.h"

typedef void sm_hal_can_t;

typedef struct {
    uint32_t id;            /* 11 bit (std) hoặc 29 bit (ext) */
    bool     ext;
    bool     rtr;
    uint8_t  length;        /* 0..8 */
    uint8_t  data[8];
} sm_hal_can_msg_t;

typedef enum {
    SM_HAL_CAN_STATE_STOPPED = 0,
    SM_HAL_CAN_STATE_ACTIVE,        /* error active */
    SM_HAL_CAN_STATE_WARNING,       /* TEC/REC >= 96 */
    SM_HAL_CAN_STATE_PASSIVE,       /* TEC/REC >= 128 */
    SM_HAL_CAN_STATE_BUS_OFF
} sm_hal_can_state_t;

/* Callback chạy trong ISR: chỉ copy / đẩy queue / notify task. */
typedef void (*sm_hal_can_rx_cb_fn_t)(sm_hal_can_t* _can, const sm_hal_can_msg_t* _msg, void* _arg);
typedef void (*sm_hal_can_tx_cb_fn_t)(sm_hal_can_t* _can, const sm_hal_can_msg_t* _msg, void* _arg);

/* _bitrate = 0: giữ bitrate cấu hình sẵn (CubeMX / FSP). */
sm_hal_can_t* sm_hal_can_init(void* _channel, uint32_t _bitrate);
int32_t sm_hal_can_deinit(sm_hal_can_t* _this);

/* Đổi bitrate khi đang đóng. STM32: giữ số time quanta của CubeMX, chỉ
 * tính lại prescaler — SM_ERR_PARAM nếu không chia hết. RA4M2: bitrate
 * cố định theo FSP, khác giá trị đó -> SM_ERR_UNSUPPORTED. */
int32_t sm_hal_can_set_bit_rate(sm_hal_can_t* _this, uint32_t _bitrate);

/* Bộ lọc nhận: (id & mask) == (_id & mask). Gọi trước open. Mặc định
 * (không gọi) nhận mọi khung. */
int32_t sm_hal_can_set_filter(sm_hal_can_t* _this, uint32_t _id, uint32_t _mask, bool _ext);

/* Tối đa SM_HAL_CAN_CB_MAX callback mỗi loại (platform định nghĩa). */
int32_t sm_hal_can_set_rx_cb(sm_hal_can_t* _this, sm_hal_can_rx_cb_fn_t _cb, void* _arg);
int32_t sm_hal_can_set_tx_cb(sm_hal_can_t* _this, sm_hal_can_tx_cb_fn_t _cb, void* _arg);

int32_t sm_hal_can_open(sm_hal_can_t* _this);
int32_t sm_hal_can_close(sm_hal_can_t* _this);

int32_t sm_hal_can_write(sm_hal_can_t* _this, const sm_hal_can_msg_t* _msg);
/* Trả 1 nếu có khung, 0 nếu không, <0 nếu lỗi. */
int32_t sm_hal_can_read(sm_hal_can_t* _this, sm_hal_can_msg_t* _msg);

sm_hal_can_state_t sm_hal_can_get_state(sm_hal_can_t* _this);
/* Thoát bus-off (khi phần cứng không tự phục hồi). */
int32_t sm_hal_can_recover(sm_hal_can_t* _this);

/* Platform gọi từ ngắt (giữ tên theo ev-sdk). Người dùng thường không
 * gọi trực tiếp. */
int32_t sm_hal_can_rx_irq(sm_hal_can_t* _this, const sm_hal_can_msg_t* _msg);
int32_t sm_hal_can_tx_irq(sm_hal_can_t* _this, const sm_hal_can_msg_t* _msg);

#endif /* SDK_HAL_SM_HAL_CAN_H_ */
