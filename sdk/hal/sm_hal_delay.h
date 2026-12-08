/*
 * sm_hal_delay.h — delay chặn (busy-wait hoặc nhường RTOS tuỳ platform).
 *
 * delay_us dựa trên sm_hal_system_get_us: phải gọi sm_hal_system_init
 * trước. Không gọi trong ISR, không dùng trong vòng điều khiển.
 */
#ifndef SDK_HAL_SM_HAL_DELAY_H_
#define SDK_HAL_SM_HAL_DELAY_H_
#include "sm_types.h"

void sm_hal_delay_ms(uint32_t _ms);
void sm_hal_delay_us(uint32_t _us);

#endif /* SDK_HAL_SM_HAL_DELAY_H_ */
