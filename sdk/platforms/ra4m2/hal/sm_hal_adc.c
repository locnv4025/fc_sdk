/*
 * sm_hal_adc.c — RA4M2 ADC qua r_adc, single scan, software trigger.
 * _channel = adc_channel_t (ADC_CHANNEL_x).
 */
#include "sm_hal_adc.h"
#include "sm_hal_ra.h"
#include "sm_hal_sys.h"

#define MAX_ADC_CHANNEL 4

typedef struct {
    adc_instance_t const *m_adc;
    uint32_t m_vref_mv;
    adc_channel_t m_ch[MAX_ADC_CHANNEL];
    uint8_t m_n;
    bool m_open;
} sm_adc_impl_t;

SM_POOL_DEFINE(sm_adc_impl_t, adc, SM_HAL_ADC_MAX)

#define _impl(x)    ((sm_adc_impl_t*)(x))

sm_hal_adc_t* sm_hal_adc_init(void* _adc_handle, uint32_t _vref_mv)
{
    if (!_adc_handle) return NULL;
    sm_adc_impl_t *p = adc_alloc();
    if (!p) return NULL;
    p->m_adc = (adc_instance_t const *)_adc_handle;
    p->m_vref_mv = _vref_mv ? _vref_mv : 3300u;
    return p;
}

int32_t sm_hal_adc_deinit(sm_hal_adc_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    if (_impl(_this)->m_open) _impl(_this)->m_adc->p_api->close(_impl(_this)->m_adc->p_ctrl);
    adc_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_adc_add_channel(sm_hal_adc_t* _this, uint32_t _channel)
{
    if (!_this) return SM_ERR_PARAM;
    sm_adc_impl_t *p = _impl(_this);
    if (p->m_n >= MAX_ADC_CHANNEL) return SM_ERR_NO_MEM;
    p->m_ch[p->m_n] = (adc_channel_t)_channel;
    return p->m_n++;
}

int32_t sm_hal_adc_start(sm_hal_adc_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_adc_impl_t *p = _impl(_this);
    const fsp_err_t e = p->m_adc->p_api->open(p->m_adc->p_ctrl, p->m_adc->p_cfg);
    if (e != FSP_SUCCESS && e != FSP_ERR_ALREADY_OPEN) return SM_ERR;
    p->m_open = true;
    return SM_OK;
}

int32_t sm_hal_adc_read_mv(sm_hal_adc_t* _this, uint8_t _index)
{
    if (!_this) return SM_ERR_PARAM;
    sm_adc_impl_t *p = _impl(_this);
    if (!p->m_open || _index >= p->m_n) return SM_ERR_PARAM;

    adc_channel_cfg_t cc = {0};
    cc.scan_mask = 1u << (uint32_t)p->m_ch[_index];
    if (p->m_adc->p_api->scanCfg(p->m_adc->p_ctrl, &cc) != FSP_SUCCESS) return SM_ERR;
    if (p->m_adc->p_api->scanStart(p->m_adc->p_ctrl) != FSP_SUCCESS) return SM_ERR;

    const uint32_t t0 = sm_hal_sys_get_us();
    adc_status_t st = { .state = ADC_STATE_SCAN_IN_PROGRESS };
    while (st.state == ADC_STATE_SCAN_IN_PROGRESS) {
        p->m_adc->p_api->scanStatusGet(p->m_adc->p_ctrl, &st);
        if ((uint32_t)(sm_hal_sys_get_us() - t0) > 200u) return SM_ERR_TIMEOUT;
    }
    uint16_t raw = 0;
    if (p->m_adc->p_api->read(p->m_adc->p_ctrl, p->m_ch[_index], &raw) != FSP_SUCCESS) return SM_ERR;
    return (int32_t)(((uint32_t)raw * p->m_vref_mv) / 4095u);
}
