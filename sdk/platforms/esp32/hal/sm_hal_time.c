/*
 * sm_hal_time.c — ESP32 timer định kỳ bằng gptimer (1 MHz).
 * _time_handle = NULL. Callback chạy trong ISR: chỉ notify task, ví dụ
 *   vTaskNotifyGiveFromISR(task, &woken); portYIELD_FROM_ISR(woken);
 */
#include "sm_hal_time.h"
#include "sm_hal_esp32.h"
#include "driver/gptimer.h"

typedef struct {
    gptimer_handle_t m_tmr;
    uint32_t m_freq;
    bool m_enabled;
    sm_hal_timer_cb_fn_t m_cb;
    void *m_arg;
} sm_time_impl_t;

SM_POOL_DEFINE(sm_time_impl_t, tmr, SM_HAL_TIMER_MAX)

#define _impl(x)    ((sm_time_impl_t*)(x))

static bool on_alarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t *edata, void *ctx)
{
    (void)timer;
    (void)edata;
    sm_hal_timer_irq(ctx);
    return false;
}

sm_hal_timer_t* sm_hal_timer_init(void* _time_handle, int32_t _irq_type, uint8_t _priority)
{
    (void)_time_handle; (void)_irq_type; (void)_priority;
    sm_time_impl_t *p = tmr_alloc();
    if (!p) return NULL;
    const gptimer_config_t cfg = {
        .clk_src = GPTIMER_CLK_SRC_DEFAULT,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = 1000000,
    };
    if (gptimer_new_timer(&cfg, &p->m_tmr) != ESP_OK) {
        tmr_free(p);
        return NULL;
    }
    const gptimer_event_callbacks_t cbs = { .on_alarm = on_alarm };
    if (gptimer_register_event_callbacks(p->m_tmr, &cbs, p) != ESP_OK) {
        gptimer_del_timer(p->m_tmr);
        tmr_free(p);
        return NULL;
    }
    return p;
}

int32_t sm_hal_timer_deinit(sm_hal_timer_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_hal_timer_stop(_this);
    gptimer_del_timer(_impl(_this)->m_tmr);
    tmr_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_timer_set_cnt_clock(sm_hal_timer_t* _this, uint32_t _cnt_clock_hz)
{
    (void)_this; (void)_cnt_clock_hz;
    return SM_OK;                       /* cố định 1 MHz */
}

int32_t sm_hal_timer_set_frequency(sm_hal_timer_t* _this, uint32_t _frequency)
{
    if (!_this || _frequency == 0u || _frequency > 100000u) return SM_ERR_PARAM;
    sm_time_impl_t *p = _impl(_this);
    const gptimer_alarm_config_t alarm = {
        .alarm_count = 1000000u / _frequency,
        .reload_count = 0,
        .flags.auto_reload_on_alarm = true,
    };
    if (gptimer_set_alarm_action(p->m_tmr, &alarm) != ESP_OK) return SM_ERR;
    p->m_freq = _frequency;
    return SM_OK;
}

int32_t sm_hal_timer_start(sm_hal_timer_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_time_impl_t *p = _impl(_this);
    if (p->m_freq == 0u) return SM_ERR;     /* gọi set_frequency trước */
    if (!p->m_enabled) {
        if (gptimer_enable(p->m_tmr) != ESP_OK) return SM_ERR;
        p->m_enabled = true;
    }
    return (gptimer_start(p->m_tmr) == ESP_OK) ? SM_OK : SM_ERR;
}

int32_t sm_hal_timer_stop(sm_hal_timer_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_time_impl_t *p = _impl(_this);
    if (p->m_enabled) {
        gptimer_stop(p->m_tmr);
        gptimer_disable(p->m_tmr);
        p->m_enabled = false;
    }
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
