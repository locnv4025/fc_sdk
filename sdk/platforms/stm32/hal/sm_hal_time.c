/*
 * sm_hal_time.c — STM32 timer ngắt định kỳ.
 *
 * CubeMX: TIMx (TIM6/TIM7 trên G4, TIM9/10/11 hoặc TIM3/4 trên F401),
 * bật global interrupt. Chu kỳ đặt trong CubeMX, hoặc gọi
 * sm_hal_timer_set_cnt_clock + sm_hal_timer_set_frequency.
 * Gắn HAL_TIM_PeriodElapsedCallback -> sm_hal_stm32_tim_period_elapsed.
 */
#include "sm_hal_time.h"
#include "sm_hal_stm32.h"

typedef struct {
    TIM_HandleTypeDef *m_tim;
    IRQn_Type m_irq;
    uint8_t m_priority;
    uint32_t m_cnt_clock;
    sm_hal_timer_cb_fn_t m_cb;
    void *m_arg;
} sm_time_impl_t;

SM_POOL_DEFINE(sm_time_impl_t, tmr, SM_HAL_TIMER_MAX)

#define _impl(x)    ((sm_time_impl_t*)(x))

sm_hal_timer_t* sm_hal_timer_init(void* _time_handle, int32_t _irq_type, uint8_t _priority)
{
    if (!_time_handle) return NULL;
    sm_time_impl_t *p = tmr_alloc();
    if (!p) return NULL;
    p->m_tim = (TIM_HandleTypeDef *)_time_handle;
    p->m_irq = (IRQn_Type)_irq_type;
    p->m_priority = _priority;
    return p;
}

int32_t sm_hal_timer_deinit(sm_hal_timer_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_hal_timer_stop(_this);
    tmr_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_timer_set_cnt_clock(sm_hal_timer_t* _this, uint32_t _cnt_clock_hz)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_cnt_clock = _cnt_clock_hz;
    return SM_OK;
}

int32_t sm_hal_timer_set_frequency(sm_hal_timer_t* _this, uint32_t _frequency)
{
    if (!_this || _frequency == 0u) return SM_ERR_PARAM;
    sm_time_impl_t *p = _impl(_this);
    if (p->m_cnt_clock == 0u) return SM_ERR_UNSUPPORTED;    /* giữ cấu hình CubeMX */
    const uint32_t arr = p->m_cnt_clock / _frequency;
    if (arr < 2u) return SM_ERR_PARAM;
    if (!IS_TIM_32B_COUNTER_INSTANCE(p->m_tim->Instance) && arr > 0x10000u) return SM_ERR_PARAM;
    __HAL_TIM_SET_AUTORELOAD(p->m_tim, arr - 1u);
    return SM_OK;
}

int32_t sm_hal_timer_start(sm_hal_timer_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_time_impl_t *p = _impl(_this);
    HAL_NVIC_SetPriority(p->m_irq, p->m_priority, 0);
    HAL_NVIC_EnableIRQ(p->m_irq);
    return (HAL_TIM_Base_Start_IT(p->m_tim) == HAL_OK) ? SM_OK : SM_ERR;
}

int32_t sm_hal_timer_stop(sm_hal_timer_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    HAL_TIM_Base_Stop_IT(_impl(_this)->m_tim);
    return SM_OK;
}

void sm_hal_timer_irq(sm_hal_timer_t* _this)
{
    if (_this && _impl(_this)->m_cb) {
        _impl(_this)->m_cb(_impl(_this)->m_arg);
    }
}

int32_t sm_hal_timer_set_callback(sm_hal_timer_t* _this, sm_hal_timer_cb_fn_t _cb, void* _arg)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_cb = _cb;
    _impl(_this)->m_arg = _arg;
    return SM_OK;
}

void sm_hal_stm32_tim_period_elapsed(TIM_HandleTypeDef *htim)
{
    for (size_t i = 0; i < SM_HAL_TIMER_MAX; i++) {
        if (tmr_used[i] && tmr_pool[i].m_tim == htim) {
            sm_hal_timer_irq(&tmr_pool[i]);
        }
    }
}
