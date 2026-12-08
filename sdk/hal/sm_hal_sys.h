/*
 * sm_hal_sys.h — thời gian hệ thống (mới, không có trong loc_sdk).
 *
 * sm_hal_sys_get_us(): bộ đếm µs 32-bit chạy tự do, tràn sau ~71.6
 * phút, PHẢI liên tục qua điểm tràn. Người dùng luôn trừ theo uint32.
 */
#ifndef SDK_HAL_SM_HAL_SYS_H_
#define SDK_HAL_SM_HAL_SYS_H_
#include "sm_types.h"

/*
 * _tick_handle tuỳ platform:
 *   STM32 : TIM_HandleTypeDef* của timer 32-bit chạy 1 MHz (TIM2/TIM5),
 *           hoặc NULL để dùng DWT->CYCCNT (chỉ Cortex-M3/M4/M7/M33).
 *   ESP32 : NULL (dùng esp_timer).
 *   RA4M2 : timer_instance_t* của một GPT32 chạy tự do.
 *   host  : NULL.
 */
int32_t  sm_hal_sys_init(void *_tick_handle);
uint32_t sm_hal_sys_get_us(void);
uint32_t sm_hal_sys_get_ms(void);
void     sm_hal_sys_delay_ms(uint32_t _ms);
void     sm_hal_sys_delay_us(uint32_t _us);

#endif /* SDK_HAL_SM_HAL_SYS_H_ */
