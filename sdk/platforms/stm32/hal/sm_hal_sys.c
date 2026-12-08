/*
 * sm_hal_sys.c — STM32: bộ đếm µs.
 *
 * Ưu tiên timer 32-bit chạy 1 MHz (TIM2 có trên cả F4 và G4; F4 còn
 * TIM5). Có thể dùng CHUNG timer đó cho input capture PPM.
 * Không có timer rảnh: truyền NULL để dùng DWT->CYCCNT, mở rộng bằng
 * phần mềm (phải gọi sm_hal_sys_get_us ít nhất mỗi 2^32/fCPU giây,
 * ~51 s ở 84 MHz — fc_step gọi mỗi vòng nên luôn thoả).
 */
#include "sm_hal_sys.h"
#include "sm_hal_stm32.h"

static TIM_HandleTypeDef *s_tim;
#if defined(DWT)
static uint32_t s_cyc_per_us;
static uint32_t s_cyc_last;
static uint32_t s_cyc_frac;
static uint32_t s_us;
#endif

int32_t sm_hal_sys_init(void *_tick_handle)
{
    s_tim = (TIM_HandleTypeDef *)_tick_handle;
    if (s_tim) {
        if (!IS_TIM_32B_COUNTER_INSTANCE(s_tim->Instance)) {
            s_tim = NULL;
            return SM_ERR_PARAM;          /* cần timer 32-bit */
        }
        if (HAL_TIM_Base_Start(s_tim) != HAL_OK) {
            return SM_ERR;
        }
        return SM_OK;
    }
#if defined(DWT) && defined(CoreDebug)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_cyc_per_us = SystemCoreClock / 1000000u;
    s_cyc_last = DWT->CYCCNT;
    s_cyc_frac = 0;
    s_us = 0;
    return SM_OK;
#else
    return SM_ERR_UNSUPPORTED;
#endif
}

uint32_t sm_hal_sys_get_us(void)
{
    if (s_tim) {
        return s_tim->Instance->CNT;
    }
#if defined(DWT)
    const uint32_t pm = sm_hal_stm32_irq_save();
    const uint32_t cyc = DWT->CYCCNT;
    s_cyc_frac += cyc - s_cyc_last;
    s_cyc_last = cyc;
    s_us += s_cyc_frac / s_cyc_per_us;
    s_cyc_frac %= s_cyc_per_us;
    const uint32_t us = s_us;
    sm_hal_stm32_irq_restore(pm);
    return us;
#else
    return HAL_GetTick() * 1000u;
#endif
}

uint32_t sm_hal_sys_get_ms(void)
{
    return HAL_GetTick();
}

void sm_hal_sys_delay_ms(uint32_t _ms)
{
    HAL_Delay(_ms);
}

void sm_hal_sys_delay_us(uint32_t _us)
{
    const uint32_t t0 = sm_hal_sys_get_us();
    while ((uint32_t)(sm_hal_sys_get_us() - t0) < _us) {
    }
}
