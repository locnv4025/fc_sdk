/*
 * sm_hal_adc.c — ESP32 ADC one-shot + calibration của chip.
 * _adc_handle = (void*)(uintptr_t)adc_unit_t (ADC_UNIT_1 khuyên dùng —
 * ADC2 dùng chung với Wi-Fi). _channel = adc_channel_t.
 */
#include "sm_hal_adc.h"
#include "sm_hal_esp32.h"
#include "esp_idf_version.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#define MAX_ADC_CHANNEL 4

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
#define SM_ADC_ATTEN ADC_ATTEN_DB_12
#else
#define SM_ADC_ATTEN ADC_ATTEN_DB_11
#endif

typedef struct {
    adc_unit_t m_unit;
    adc_oneshot_unit_handle_t m_h;
    adc_channel_t m_ch[MAX_ADC_CHANNEL];
    adc_cali_handle_t m_cali[MAX_ADC_CHANNEL];
    uint8_t m_n;
} sm_adc_impl_t;

SM_POOL_DEFINE(sm_adc_impl_t, adc, SM_HAL_ADC_MAX)

#define _impl(x)    ((sm_adc_impl_t*)(x))

sm_hal_adc_t* sm_hal_adc_init(void* _adc_handle, uint32_t _vref_mv)
{
    (void)_vref_mv;
    sm_adc_impl_t *p = adc_alloc();
    if (!p) return NULL;
    p->m_unit = (adc_unit_t)(uintptr_t)_adc_handle;
    const adc_oneshot_unit_init_cfg_t cfg = { .unit_id = p->m_unit };
    if (adc_oneshot_new_unit(&cfg, &p->m_h) != ESP_OK) {
        adc_free(p);
        return NULL;
    }
    return p;
}

int32_t sm_hal_adc_deinit(sm_hal_adc_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    adc_oneshot_del_unit(_impl(_this)->m_h);
    adc_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_adc_add_channel(sm_hal_adc_t* _this, uint32_t _channel)
{
    if (!_this) return SM_ERR_PARAM;
    sm_adc_impl_t *p = _impl(_this);
    if (p->m_n >= MAX_ADC_CHANNEL) return SM_ERR_NO_MEM;

    const adc_oneshot_chan_cfg_t cc = {
        .atten = SM_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_oneshot_config_channel(p->m_h, (adc_channel_t)_channel, &cc) != ESP_OK) return SM_ERR;

    p->m_cali[p->m_n] = NULL;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    const adc_cali_curve_fitting_config_t cal = {
        .unit_id = p->m_unit,
        .chan = (adc_channel_t)_channel,
        .atten = SM_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    adc_cali_create_scheme_curve_fitting(&cal, &p->m_cali[p->m_n]);
#endif
    p->m_ch[p->m_n] = (adc_channel_t)_channel;
    return p->m_n++;
}

int32_t sm_hal_adc_start(sm_hal_adc_t* _this)
{
    return _this ? SM_OK : SM_ERR_PARAM;
}

int32_t sm_hal_adc_read_mv(sm_hal_adc_t* _this, uint8_t _index)
{
    if (!_this) return SM_ERR_PARAM;
    sm_adc_impl_t *p = _impl(_this);
    if (_index >= p->m_n) return SM_ERR_PARAM;
    int raw = 0;
    if (adc_oneshot_read(p->m_h, p->m_ch[_index], &raw) != ESP_OK) return SM_ERR;
    if (p->m_cali[_index]) {
        int mv = 0;
        if (adc_cali_raw_to_voltage(p->m_cali[_index], raw, &mv) == ESP_OK) return mv;
    }
    /* Không có calib: xấp xỉ tuyến tính ~3100 mV full-scale ở 12 dB. */
    return (int32_t)((raw * 3100) / 4095);
}
