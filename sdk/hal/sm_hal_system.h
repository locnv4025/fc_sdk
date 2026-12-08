/*
 * sm_hal_system.h — thời gian hệ thống, reset, nguyên nhân reset.
 *
 * sm_hal_system_get_us(): bộ đếm µs 32-bit chạy tự do, tràn sau ~71.6
 * phút, PHẢI liên tục qua điểm tràn. Người dùng luôn trừ theo uint32.
 */
#ifndef SDK_HAL_SM_HAL_SYSTEM_H_
#define SDK_HAL_SM_HAL_SYSTEM_H_
#include "sm_types.h"

typedef enum {
    SM_HAL_RESET_UNKNOWN = 0,
    SM_HAL_RESET_POWER_ON,      /* POR / BOR */
    SM_HAL_RESET_PIN,           /* chân NRST */
    SM_HAL_RESET_SOFTWARE,      /* sm_hal_system_reset / NVIC_SystemReset */
    SM_HAL_RESET_WATCHDOG,      /* IWDG / WWDG / task WDT */
    SM_HAL_RESET_FAULT,         /* panic / HardFault tự reset (ESP32) */
    SM_HAL_RESET_LOW_POWER,
    SM_HAL_RESET_BROWNOUT
} sm_hal_reset_cause_t;

/*
 * _tick_handle tuỳ platform:
 *   STM32 : TIM_HandleTypeDef* của timer 32-bit chạy 1 MHz (TIM2/TIM5),
 *           hoặc NULL để dùng DWT->CYCCNT (chỉ Cortex-M3/M4/M7/M33).
 *   ESP32 : NULL (dùng esp_timer).
 *   RA4M2 : timer_instance_t* của một GPT32 chạy tự do.
 *   host  : NULL.
 * Init cũng chốt nguyên nhân reset (đọc 1 lần rồi xoá cờ phần cứng).
 */
int32_t  sm_hal_system_init(void *_tick_handle);
uint32_t sm_hal_system_get_us(void);
uint32_t sm_hal_system_get_ms(void);

/* Reset mềm toàn chip, không return. */
void     sm_hal_system_reset(void);

/* Nguyên nhân lần reset gần nhất (chốt ở sm_hal_system_init).
 * Gặp SM_HAL_RESET_WATCHDOG khi đang bay: firmware đã treo — ghi log,
 * KHÔNG tự arm lại. */
sm_hal_reset_cause_t sm_hal_system_get_reset_cause(void);

#endif /* SDK_HAL_SM_HAL_SYSTEM_H_ */
