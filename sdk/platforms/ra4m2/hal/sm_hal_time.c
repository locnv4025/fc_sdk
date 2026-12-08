/*
 * sm_hal_time.c — RA4M2 timer định kỳ (r_gpt hoặc r_agt, Mode = Periodic,
 * bật interrupt overflow). Callback chạy trong ISR.
 */
#include "sm_hal_time.h"
#include "sm_hal_ra.h"

typedef struct {
    timer_instance_t const *m_tmr;
    uint32_t m_clk_hz;
    sm_hal_timer_cb_fn_t m_cb;
    void *m_arg;
} sm_time_impl_t;

SM_POOL_DEFINE(sm_time_impl_t, tmr, SM_HAL_TIMER_MAX)

#define _impl(x)    ((sm_time_impl_t*)(x))

static void timer_cb(timer_callback_args_t *a)
{
    if (a->event == TIMER_EVENT_CYCLE_END) {
        sm_hal_timer_irq((sm_hal_timer_t *)a->p_context);
    }
}

sm_hal_timer_t* sm_hal_timer_init(void* _time_handle, int32_t _irq_type, uint8_t _priority)
{
    (void)_irq_type; (void)_priority;       /* ưu tiên đặt trong Configurator */
    if (!_time_handle) return NULL;
    sm_time_impl_t *p = tmr_alloc();
    if (!p) return NULL;
    p->m_tmr = (timer_instance_t const *)_time_handle;
    if (sm_hal_ra_timer_open(p->m_tmr) != SM_OK ||
        p->m_tmr->p_api->callbackSet(p->m_tmr->p_ctrl, timer_cb, p, NULL) != FSP_SUCCESS) {
        tmr_free(p);
        return NULL;
    }
    timer_info_t info;
    p->m_tmr->p_api->infoGet(p->m_tmr->p_ctrl, &info);
    p->m_clk_hz = info.clock_frequency;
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
    (void)_this; (void)_cnt_clock_hz;
    return SM_OK;                       /* đọc từ infoGet */
}

int32_t sm_hal_timer_set_frequency(sm_hal_timer_t* _this, uint32_t _frequency)
{
    if (!_this || _frequency == 0u) return SM_ERR_PARAM;
    sm_time_impl_t *p = _impl(_this);
    return (p->m_tmr->p_api->periodSet(p->m_tmr->p_ctrl, p->m_clk_hz / _frequency) == FSP_SUCCESS)
           ? SM_OK : SM_ERR;
}

int32_t sm_hal_timer_start(sm_hal_timer_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    return (_impl(_this)->m_tmr->p_api->start(_impl(_this)->m_tmr->p_ctrl) == FSP_SUCCESS)
           ? SM_OK : SM_ERR;
}

int32_t sm_hal_timer_stop(sm_hal_timer_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_tmr->p_api->stop(_impl(_this)->m_tmr->p_ctrl);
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
