/*
 * sm_hal_pwm.c — STM32 PWM (edge-aligned, PWM mode 1).
 *
 * CubeMX: TIMx Channel y = PWM Generation, PSC sao cho tần số đếm =
 * _cnt_clock_hz (khuyên 1 MHz cho ESC: 1 tick = 1 µs).
 */
#include "sm_hal_pwm.h"
#include "sm_hal_stm32.h"

#define MAX_PWM_CHANNEL 4

typedef struct {
    TIM_HandleTypeDef *m_tim;
    uint32_t m_cnt_clock;
    float m_max_duty;
    float m_min_duty;
    uint32_t m_channel[MAX_PWM_CHANNEL];
    uint8_t m_n;
} sm_pwm_impl_t;

SM_POOL_DEFINE(sm_pwm_impl_t, pwm, SM_HAL_PWM_MAX)

#define _impl(x)    ((sm_pwm_impl_t*)(x))

sm_hal_pwm_t* sm_hal_pwm_init(void* _pwm_handle, uint32_t _cnt_clock_hz,
                              float _max_duty, float _min_duty)
{
    if (!_pwm_handle || _cnt_clock_hz == 0u) return NULL;
    sm_pwm_impl_t *p = pwm_alloc();
    if (!p) return NULL;
    p->m_tim = (TIM_HandleTypeDef *)_pwm_handle;
    p->m_cnt_clock = _cnt_clock_hz;
    p->m_max_duty = _max_duty;
    p->m_min_duty = _min_duty;
    return p;
}

int32_t sm_hal_pwm_deinit(sm_hal_pwm_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_hal_pwm_stop(_this);
    pwm_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_pwm_add_channel(sm_hal_pwm_t* _this, uint32_t _channel)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    if (p->m_n >= MAX_PWM_CHANNEL) return SM_ERR_NO_MEM;
    p->m_channel[p->m_n] = _channel;
    __HAL_TIM_SET_COMPARE(p->m_tim, _channel, 0u);
    return p->m_n++;
}

int32_t sm_hal_pwm_start(sm_hal_pwm_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    for (uint8_t i = 0; i < p->m_n; i++) {
        if (HAL_TIM_PWM_Start(p->m_tim, p->m_channel[i]) != HAL_OK) return SM_ERR;
    }
    return SM_OK;
}

int32_t sm_hal_pwm_stop(sm_hal_pwm_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    for (uint8_t i = 0; i < p->m_n; i++) {
        HAL_TIM_PWM_Stop(p->m_tim, p->m_channel[i]);
    }
    return SM_OK;
}

int32_t sm_hal_pwm_set_frequency(sm_hal_pwm_t* _this, uint32_t _frequency)
{
    if (!_this || _frequency == 0u) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    const uint32_t arr = p->m_cnt_clock / _frequency;
    if (arr < 2u) return SM_ERR_PARAM;
    if (!IS_TIM_32B_COUNTER_INSTANCE(p->m_tim->Instance) && arr > 0x10000u) return SM_ERR_PARAM;
    __HAL_TIM_SET_AUTORELOAD(p->m_tim, arr - 1u);
    return SM_OK;
}

int32_t sm_hal_pwm_set_deadtime(sm_hal_pwm_t* _this, uint32_t _deadtime_ns)
{
    if (!_this) return SM_ERR_PARAM;
    TIM_TypeDef *tim = _impl(_this)->m_tim->Instance;
    if (!IS_TIM_BREAK_INSTANCE(tim)) return SM_ERR_UNSUPPORTED;

    /* DTG theo RM (tDTS = 1/f_timer_kernel, CKD = 1). Dùng clock kernel
     * xấp xỉ bằng SystemCoreClock — kiểm tra lại nếu APB prescaler != 1. */
    uint32_t t = (uint32_t)(((uint64_t)_deadtime_ns * SystemCoreClock) / 1000000000ULL);
    uint32_t dtg;
    if (t < 128u)        dtg = t;
    else if (t < 256u)   dtg = 0x80u | ((t / 2u) - 64u);
    else if (t < 512u)   dtg = 0xC0u | ((t / 8u) - 32u);
    else if (t < 1008u)  dtg = 0xE0u | ((t / 16u) - 32u);
    else                 dtg = 0xFFu;
    MODIFY_REG(tim->BDTR, TIM_BDTR_DTG, dtg & TIM_BDTR_DTG);
    return SM_OK;
}

int32_t sm_hal_pwm_set_duty(sm_hal_pwm_t* _this, uint8_t _index, float _duty)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    if (_index >= p->m_n) return SM_ERR_PARAM;
    const float d = SAT(_duty, p->m_max_duty, p->m_min_duty);
    const uint32_t period = __HAL_TIM_GET_AUTORELOAD(p->m_tim) + 1u;
    __HAL_TIM_SET_COMPARE(p->m_tim, p->m_channel[_index], (uint32_t)(d * (float)period));
    return SM_OK;
}

int32_t sm_hal_pwm_set_pulse_us(sm_hal_pwm_t* _this, uint8_t _index, uint32_t _pulse_us)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    if (_index >= p->m_n) return SM_ERR_PARAM;
    const uint32_t ccr = (uint32_t)(((uint64_t)_pulse_us * p->m_cnt_clock) / 1000000u);
    __HAL_TIM_SET_COMPARE(p->m_tim, p->m_channel[_index], ccr);
    return SM_OK;
}
