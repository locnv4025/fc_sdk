/*
 * sm_hal_pwm.c — ESP32 PWM bằng LEDC (S3 và C3).
 *
 * Thứ tự gọi: sm_hal_pwm_init -> sm_hal_pwm_set_frequency (cấu hình
 * timer LEDC) -> sm_hal_pwm_add_channel... Kênh xuất duty 0 cho tới khi
 * set_pulse_us/set_duty.
 */
#include "sm_hal_pwm.h"
#include "sm_hal_esp32.h"

#define MAX_PWM_CHANNEL 4

typedef struct {
    sm_hal_pwm_esp32_cfg_t m_cfg;
    uint32_t m_freq;
    float m_max_duty;
    float m_min_duty;
    ledc_channel_t m_ch[MAX_PWM_CHANNEL];
    uint8_t m_n;
    bool m_timer_ok;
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
    p->m_cfg = *(const sm_hal_pwm_esp32_cfg_t *)_pwm_handle;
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

int32_t sm_hal_pwm_set_frequency(sm_hal_pwm_t* _this, uint32_t _frequency)
{
    if (!_this || _frequency == 0u) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    const ledc_timer_config_t t = {
        .speed_mode = p->m_cfg.speed_mode,
        .duty_resolution = p->m_cfg.resolution,
        .timer_num = p->m_cfg.timer,
        .freq_hz = _frequency,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    if (ledc_timer_config(&t) != ESP_OK) return SM_ERR;
    p->m_freq = _frequency;
    p->m_timer_ok = true;
    return SM_OK;
}

int32_t sm_hal_pwm_add_channel(sm_hal_pwm_t* _this, uint32_t _channel)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    if (!p->m_timer_ok) return SM_ERR;          /* gọi set_frequency trước */
    if (p->m_n >= MAX_PWM_CHANNEL) return SM_ERR_NO_MEM;
    const ledc_channel_config_t c = {
        .gpio_num = (int)(_channel & 0xFFu),
        .speed_mode = p->m_cfg.speed_mode,
        .channel = (ledc_channel_t)(_channel >> 8),
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = p->m_cfg.timer,
        .duty = 0,
        .hpoint = 0,
    };
    if (ledc_channel_config(&c) != ESP_OK) return SM_ERR;
    p->m_ch[p->m_n] = c.channel;
    return p->m_n++;
}

int32_t sm_hal_pwm_start(sm_hal_pwm_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    return (ledc_timer_resume(_impl(_this)->m_cfg.speed_mode, _impl(_this)->m_cfg.timer) == ESP_OK)
           ? SM_OK : SM_ERR;
}

int32_t sm_hal_pwm_stop(sm_hal_pwm_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    for (uint8_t i = 0; i < p->m_n; i++) {
        ledc_stop(p->m_cfg.speed_mode, p->m_ch[i], 0);
    }
    return SM_OK;
}

int32_t sm_hal_pwm_set_deadtime(sm_hal_pwm_t* _this, uint32_t _deadtime_ns)
{
    (void)_this; (void)_deadtime_ns;
    return SM_ERR_UNSUPPORTED;
}

static int32_t write_duty(sm_pwm_impl_t *p, uint8_t idx, uint32_t duty)
{
    if (ledc_set_duty(p->m_cfg.speed_mode, p->m_ch[idx], duty) != ESP_OK) return SM_ERR;
    return (ledc_update_duty(p->m_cfg.speed_mode, p->m_ch[idx]) == ESP_OK) ? SM_OK : SM_ERR;
}

int32_t sm_hal_pwm_set_duty(sm_hal_pwm_t* _this, uint8_t _index, float _duty)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    if (_index >= p->m_n) return SM_ERR_PARAM;
    const float d = SAT(_duty, p->m_max_duty, p->m_min_duty);
    const uint32_t full = 1u << (uint32_t)p->m_cfg.resolution;
    return write_duty(p, _index, (uint32_t)(d * (float)full));
}

int32_t sm_hal_pwm_set_pulse_us(sm_hal_pwm_t* _this, uint8_t _index, uint32_t _pulse_us)
{
    if (!_this) return SM_ERR_PARAM;
    sm_pwm_impl_t *p = _impl(_this);
    if (_index >= p->m_n || p->m_freq == 0u) return SM_ERR_PARAM;
    const uint64_t full = 1ULL << (uint32_t)p->m_cfg.resolution;
    const uint32_t duty = (uint32_t)(((uint64_t)_pulse_us * p->m_freq * full) / 1000000ULL);
    return write_duty(p, _index, duty);
}
