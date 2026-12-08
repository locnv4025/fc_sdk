/*
 * sm_hal_pwm.c — RA4M2 PWM qua r_gpt (mỗi GPT có 2 chân GTIOCA/GTIOCB).
 * 4 ESC = 2 kênh GPT -> 2 object sm_hal_pwm, mỗi object 2 kênh.
 * FSP Configurator: Mode = PWM, bật output GTIOCA/GTIOCB, chọn source
 * divider sao cho period 4 ms vừa thanh ghi (GPT16: <= 65535 count).
 */
#include "sm_hal_pwm.h"
#include "sm_hal_ra.h"

#define MAX_PWM_CHANNEL 2

typedef struct {
    timer_instance_t const *m_tmr;
    uint32_t m_clk_hz;
    uint32_t m_period;
    float m_max_duty;
    float m_min_duty;
    uint32_t m_pin[MAX_PWM_CHANNEL];
    uint8_t m_n;
} sm_pwm_impl_t;

SM_POOL_DEFINE(sm_pwm_impl_t, pwm, SM_HAL_PWM_MAX)

#define _impl(x)    ((sm_pwm_impl_t*)(x))

sm_hal_pwm_t* sm_hal_pwm_init(void* _pwm_handle, uint32_t _cnt_clock_hz,
                              float _max_duty, float _min_duty)
{
    (void)_cnt_clock_hz;
    if (!_pwm_handle) return NULL;
    sm_pwm_impl_t *p = pwm_alloc();
    if (!p) return NULL;
    p->m_tmr = (timer_instance_t const *)_pwm_handle;
    p->m_max_duty = _max_duty;
    p->m_min_duty = _min_duty;
    if (sm_hal_ra_timer_open(p->m_tmr) != SM_OK) {
        pwm_free(p);
        return NULL;
    }
    timer_info_t info;
    p->m_tmr->p_api->infoGet(p->m_tmr->p_ctrl, &info);
    p->m_clk_hz = info.clock_frequency;
    p->m_period = info.period_counts;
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
    p->m_pin[p->m_n] = _channel;
    p->m_tmr->p_api->dutyCycleSet(p->m_tmr->p_ctrl, 0u, _channel);
    return p->m_n++;
}

int32_t sm_hal_pwm_start(sm_hal_pwm_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    return (_impl(_this)->m_tmr->p_api->start(_impl(_this)->m_tmr->p_ctrl) == FSP_SUCCESS)
           ? SM_OK : SM_ERR;
}

int32_t sm_hal_pwm_stop(sm_hal_pwm_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_tmr->p_api->stop(_impl(_this)->m_tmr->p_ctrl);
    return SM_OK;
}

int32_t sm_hal_pwm_set_frequency(sm_hal_pwm_t* _this, uint32_t _frequency)
{
    if (!_this || _frequency == 0u) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    const uint32_t counts = p->m_clk_hz / _frequency;
    if (p->m_tmr->p_api->periodSet(p->m_tmr->p_ctrl, counts) != FSP_SUCCESS) return SM_ERR;
    p->m_period = counts;
    return SM_OK;
}

int32_t sm_hal_pwm_set_deadtime(sm_hal_pwm_t* _this, uint32_t _deadtime_ns)
{
    (void)_this; (void)_deadtime_ns;
    return SM_ERR_UNSUPPORTED;          /* dùng r_gpt_three_phase cho motor */
}

int32_t sm_hal_pwm_set_duty(sm_hal_pwm_t* _this, uint8_t _index, float _duty)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    if (_index >= p->m_n) return SM_ERR_PARAM;
    const float d = SAT(_duty, p->m_max_duty, p->m_min_duty);
    const uint32_t counts = (uint32_t)(d * (float)p->m_period);
    return (p->m_tmr->p_api->dutyCycleSet(p->m_tmr->p_ctrl, counts, p->m_pin[_index]) == FSP_SUCCESS)
           ? SM_OK : SM_ERR;
}

int32_t sm_hal_pwm_set_pulse_us(sm_hal_pwm_t* _this, uint8_t _index, uint32_t _pulse_us)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    if (_index >= p->m_n) return SM_ERR_PARAM;
    uint32_t counts = (uint32_t)(((uint64_t)_pulse_us * p->m_clk_hz) / 1000000u);
    if (counts > p->m_period) counts = p->m_period;
    return (p->m_tmr->p_api->dutyCycleSet(p->m_tmr->p_ctrl, counts, p->m_pin[_index]) == FSP_SUCCESS)
           ? SM_OK : SM_ERR;
}
