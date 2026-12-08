/*
 * sm_hal_timer.h — timer ngắt định kỳ. API giống loc_sdk, thêm
 * sm_hal_timer_set_frequency (ESP32/RA4M2 cần đặt chu kỳ lúc chạy).
 *
 * _time_handle tuỳ platform:
 *   STM32 : TIM_HandleTypeDef* (CubeMX đặt chu kỳ; _irq_type = TIMx_IRQn)
 *   ESP32 : NULL (SDK tạo gptimer), _irq_type bỏ qua
 *   RA4M2 : timer_instance_t* (r_gpt/r_agt periodic), _irq_type bỏ qua
 *
 * Callback chạy trong ISR: chỉ đặt cờ / notify task.
 */
#ifndef SDK_HAL_SM_HAL_TIMER_H_
#define SDK_HAL_SM_HAL_TIMER_H_
#include "sm_types.h"

typedef void sm_hal_timer_t;
typedef void (*sm_hal_timer_cb_fn_t)(void*);

sm_hal_timer_t* sm_hal_timer_init(void* _time_handle, int32_t _irq_type, uint8_t _priority);
int32_t sm_hal_timer_deinit(sm_hal_timer_t* _this);

/* Đặt tần số ngắt (Hz). STM32: tính lại ARR theo _cnt_clock_hz đã
 * truyền ở sm_hal_timer_set_cnt_clock (nếu không gọi thì giữ CubeMX). */
int32_t sm_hal_timer_set_frequency(sm_hal_timer_t* _this, uint32_t _frequency);
int32_t sm_hal_timer_set_cnt_clock(sm_hal_timer_t* _this, uint32_t _cnt_clock_hz);

int32_t sm_hal_timer_start(sm_hal_timer_t* _this);
int32_t sm_hal_timer_stop(sm_hal_timer_t* _this);

/* STM32: gọi từ HAL_TIM_PeriodElapsedCallback. Platform khác tự gọi. */
void sm_hal_timer_irq(sm_hal_timer_t* _this);
int32_t sm_hal_timer_set_callback(sm_hal_timer_t* _this, sm_hal_timer_cb_fn_t _cb, void* _arg);

#endif /* SDK_HAL_SM_HAL_TIMER_H_ */
