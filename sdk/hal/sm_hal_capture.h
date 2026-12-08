/*
 * sm_hal_capture.h — bắt thời điểm cạnh xung (mới, không có trong loc_sdk).
 * Dùng cho PPM/PWM receiver.
 *
 * Callback chạy trong ISR, nhận timestamp µs 32-bit đơn điệu (cùng
 * nguồn hoặc cùng tốc độ với sm_hal_system_get_us). Platform tự mở rộng
 * counter 16-bit và quy đổi tick -> µs.
 *
 * _handle / _channel tuỳ platform:
 *   STM32 : TIM_HandleTypeDef* + TIM_CHANNEL_x (Input Capture, timer
 *           đếm 1 MHz; 16 hoặc 32 bit đều được)
 *   ESP32 : NULL + gpio_num_t (GPIO ISR + esp_timer, jitter vài µs)
 *   RA4M2 : timer_instance_t* (r_gpt, capture A/B) + 0 = A, 1 = B
 */
#ifndef SDK_HAL_SM_HAL_CAPTURE_H_
#define SDK_HAL_SM_HAL_CAPTURE_H_
#include "sm_types.h"

typedef enum {
    SM_HAL_CAPTURE_RISING = 0,
    SM_HAL_CAPTURE_FALLING,
    SM_HAL_CAPTURE_BOTH
} sm_hal_capture_edge_t;

typedef void sm_hal_capture_t;
typedef void (*sm_hal_capture_cb_fn_t)(uint32_t _timestamp_us, void* _arg);

sm_hal_capture_t* sm_hal_capture_init(void* _handle, uint32_t _channel,
                                      sm_hal_capture_edge_t _edge);
int32_t sm_hal_capture_deinit(sm_hal_capture_t* _this);
int32_t sm_hal_capture_set_callback(sm_hal_capture_t* _this,
                                    sm_hal_capture_cb_fn_t _cb, void* _arg);
int32_t sm_hal_capture_start(sm_hal_capture_t* _this);
int32_t sm_hal_capture_stop(sm_hal_capture_t* _this);

/* STM32: gọi từ HAL_TIM_IC_CaptureCallback. Platform khác tự gọi. */
void sm_hal_capture_irq(sm_hal_capture_t* _this);

#endif /* SDK_HAL_SM_HAL_CAPTURE_H_ */
