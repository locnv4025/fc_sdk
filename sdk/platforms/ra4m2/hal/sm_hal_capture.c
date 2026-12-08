/*
 * sm_hal_capture.c — RA4M2 input capture qua r_gpt.
 * FSP Configurator: GPT32, Mode = Periodic, period tối đa, Input Capture
 * A (hoặc B) source = GTIOCA rising (hoặc both), bật interrupt capture A.
 * _channel: 0 = capture A, 1 = capture B. Count -> µs dùng clock từ
 * infoGet, mở rộng qua điểm tràn period.
 */
#include "sm_hal_capture.h"
#include "sm_hal_ra.h"

typedef struct {
    timer_instance_t const *m_tmr;
    uint32_t m_channel;
    uint32_t m_ticks_per_us;
    uint32_t m_period;
    uint32_t m_last;
    uint64_t m_ext;
    bool m_have_last;
    sm_hal_capture_cb_fn_t m_cb;
    void *m_arg;
} sm_cap_impl_t;

SM_POOL_DEFINE(sm_cap_impl_t, cap, SM_HAL_CAPTURE_MAX)

#define _impl(x)    ((sm_cap_impl_t*)(x))

static void cap_cb(timer_callback_args_t *a)
{
    sm_cap_impl_t *p = (sm_cap_impl_t *)a->p_context;
    const timer_event_t want = (p->m_channel == 0u) ? TIMER_EVENT_CAPTURE_A : TIMER_EVENT_CAPTURE_B;
    if (a->event != want) return;

    const uint32_t c = a->capture;
    if (p->m_have_last) {
        p->m_ext += (c >= p->m_last) ? (c - p->m_last) : ((p->m_period - p->m_last) + c);
    }
    p->m_last = c;
    p->m_have_last = true;
    if (p->m_cb) p->m_cb((uint32_t)(p->m_ext / p->m_ticks_per_us), p->m_arg);
}

sm_hal_capture_t* sm_hal_capture_init(void* _handle, uint32_t _channel,
                                      sm_hal_capture_edge_t _edge)
{
    (void)_edge;                        /* cạnh chọn trong Configurator */
    if (!_handle || _channel > 1u) return NULL;
    sm_cap_impl_t *p = cap_alloc();
    if (!p) return NULL;
    p->m_tmr = (timer_instance_t const *)_handle;
    p->m_channel = _channel;
    if (sm_hal_ra_timer_open(p->m_tmr) != SM_OK) {
        cap_free(p);
        return NULL;
    }
    timer_info_t info;
    p->m_tmr->p_api->infoGet(p->m_tmr->p_ctrl, &info);
    p->m_ticks_per_us = info.clock_frequency / 1000000u;
    p->m_period = info.period_counts;
    if (p->m_ticks_per_us == 0u ||
        p->m_tmr->p_api->callbackSet(p->m_tmr->p_ctrl, cap_cb, p, NULL) != FSP_SUCCESS) {
        cap_free(p);
        return NULL;
    }
    return p;
}

int32_t sm_hal_capture_deinit(sm_hal_capture_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_hal_capture_stop(_this);
    cap_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_capture_set_callback(sm_hal_capture_t* _this,
                                    sm_hal_capture_cb_fn_t _cb, void* _arg)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_cb = _cb;
    _impl(_this)->m_arg = _arg;
    return SM_OK;
}

int32_t sm_hal_capture_start(sm_hal_capture_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_cap_impl_t *p = _impl(_this);
    if (p->m_tmr->p_api->enable(p->m_tmr->p_ctrl) != FSP_SUCCESS) return SM_ERR;
    return (p->m_tmr->p_api->start(p->m_tmr->p_ctrl) == FSP_SUCCESS) ? SM_OK : SM_ERR;
}

int32_t sm_hal_capture_stop(sm_hal_capture_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_tmr->p_api->disable(_impl(_this)->m_tmr->p_ctrl);
    return SM_OK;
}

void sm_hal_capture_irq(sm_hal_capture_t* _this)
{
    (void)_this;                        /* FSP gọi cap_cb trực tiếp */
}
