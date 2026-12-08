/*
 * sm_hal_uart.h — UART có ring buffer TX/RX.
 *
 * Tên hàm giống loc_sdk. KHÁC loc_sdk về ngữ nghĩa:
 *   - write: KHÔNG chặn, chép vào ring TX, trả số byte đã nhận
 *     (loc_sdk: gọi thẳng HAL_UART_Transmit_IT với buffer của caller,
 *     buffer phải sống tới khi gửi xong).
 *   - read : KHÔNG chặn, lấy từ ring RX, trả số byte đã đọc
 *     (loc_sdk: arm HAL_UART_Receive_IT).
 *   - rx_irq/tx_irq: platform STM32 cần người dùng gọi từ callback HAL
 *     (xem platforms/stm32/README). ESP32/RA4M2 tự xử lý.
 *
 * _uart_handle tuỳ platform:
 *   STM32 : UART_HandleTypeDef*
 *   ESP32 : (void*)(uintptr_t)uart_port_t, chân cấu hình bằng
 *           sm_hal_uart_esp32_set_pins() trước start
 *   RA4M2 : uart_instance_t* (r_sci_uart)
 */
#ifndef SDK_HAL_SM_HAL_UART_H_
#define SDK_HAL_SM_HAL_UART_H_
#include "sm_types.h"

typedef void sm_hal_uart_t;
typedef void (*sm_hal_uart_rx_irq_fn_t)(uint8_t, void*);
typedef void (*sm_hal_uart_tx_irq_fn_t)(void*);

sm_hal_uart_t* sm_hal_uart_init(void* _uart_handle, uint32_t _baud,
                                uint8_t _stop_bit, uint8_t _data_bit);
int32_t sm_hal_uart_deinit(sm_hal_uart_t* _this);

int32_t sm_hal_uart_start(sm_hal_uart_t* _this);
int32_t sm_hal_uart_stop(sm_hal_uart_t* _this);

int32_t sm_hal_uart_write(sm_hal_uart_t* _this, const uint8_t* _data, uint32_t _len);
int32_t sm_hal_uart_read(sm_hal_uart_t* _this, uint8_t* _data, uint32_t _len);
int32_t sm_hal_uart_tx_free(sm_hal_uart_t* _this);

/* Callback tuỳ chọn (gọi trong ISR): mỗi byte nhận / mỗi lần TX xong. */
int32_t sm_hal_uart_set_rx_cb(sm_hal_uart_t* _this, sm_hal_uart_rx_irq_fn_t _cb, void* _arg);
int32_t sm_hal_uart_set_tx_cb(sm_hal_uart_t* _this, sm_hal_uart_tx_irq_fn_t _cb, void* _arg);

/* Gọi từ ISR/callback HAL của platform (STM32). */
void sm_hal_uart_rx_irq(sm_hal_uart_t* _this);
void sm_hal_uart_tx_irq(sm_hal_uart_t* _this);

int32_t sm_hal_uart_set_baud_rate(sm_hal_uart_t* _this, uint32_t _baud);

#endif /* SDK_HAL_SM_HAL_UART_H_ */
