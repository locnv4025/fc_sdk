/*
 * sm_hal_adc.c — STM32 ADC one-shot (polling).
 *
 * CubeMX: ADCx, 12 bit, Scan disabled, Continuous disabled, software
 * trigger, KHÔNG bật DMA. Không cần khai báo channel trong CubeMX;
 * SDK cấu hình channel ngay trước mỗi lần đọc.
 */
#include "sm_hal_adc.h"
#include "sm_hal_stm32.h"

#define MAX_ADC_CHANNEL 4

typedef struct {
    ADC_HandleTypeDef *m_adc;
    uint32_t m_vref_mv;
    uint32_t m_channel[MAX_ADC_CHANNEL];
    uint8_t m_n;
} sm_adc_impl_t;

SM_POOL_DEFINE(sm_adc_impl_t, adc, SM_HAL_ADC_MAX)

#define _impl(x)    ((sm_adc_impl_t*)(x))

sm_hal_adc_t* sm_hal_adc_init(void* _adc_handle, uint32_t _vref_mv)
{
    if (!_adc_handle) return NULL;
    sm_adc_impl_t *p = adc_alloc();
    if (!p) return NULL;
    p->m_adc = (ADC_HandleTypeDef *)_adc_handle;
    p->m_vref_mv = _vref_mv ? _vref_mv : 3300u;
    return p;
}

int32_t sm_hal_adc_deinit(sm_hal_adc_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    adc_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_adc_add_channel(sm_hal_adc_t* _this, uint32_t _channel)
{
    if (!_this) return SM_ERR_PARAM;
    sm_adc_impl_t *p = _impl(_this);
    if (p->m_n >= MAX_ADC_CHANNEL) return SM_ERR_NO_MEM;
    p->m_channel[p->m_n] = _channel;
    return p->m_n++;
}

int32_t sm_hal_adc_start(sm_hal_adc_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
#if defined(ADC_SINGLE_ENDED)
    /* G4: bắt buộc calib trước khi dùng (RM0440). */
    if (HAL_ADCEx_Calibration_Start(_impl(_this)->m_adc, ADC_SINGLE_ENDED) != HAL_OK) {
        return SM_ERR;
    }
#endif
    return SM_OK;
}

int32_t sm_hal_adc_read_mv(sm_hal_adc_t* _this, uint8_t _index)
{
    if (!_this) return SM_ERR_PARAM;
    sm_adc_impl_t *p = _impl(_this);
    if (_index >= p->m_n) return SM_ERR_PARAM;

    ADC_ChannelConfTypeDef cfg = {0};
    cfg.Channel = p->m_channel[_index];
#if defined(ADC_SINGLE_ENDED)               /* họ G4 */
    cfg.Rank = ADC_REGULAR_RANK_1;
    cfg.SamplingTime = ADC_SAMPLETIME_47CYCLES_5;
    cfg.SingleDiff = ADC_SINGLE_ENDED;
    cfg.OffsetNumber = ADC_OFFSET_NONE;
#else                                       /* họ F4 */
    cfg.Rank = 1;
    cfg.SamplingTime = ADC_SAMPLETIME_84CYCLES;
#endif
    if (HAL_ADC_ConfigChannel(p->m_adc, &cfg) != HAL_OK) return SM_ERR;
    if (HAL_ADC_Start(p->m_adc) != HAL_OK) return SM_ERR;
    const HAL_StatusTypeDef st = HAL_ADC_PollForConversion(p->m_adc, 2);
    const uint32_t raw = HAL_ADC_GetValue(p->m_adc);
    HAL_ADC_Stop(p->m_adc);
    if (st != HAL_OK) return SM_ERR_TIMEOUT;
    return (int32_t)((raw * p->m_vref_mv) / 4095u);
}
