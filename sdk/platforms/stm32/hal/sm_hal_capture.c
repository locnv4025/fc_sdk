/*
 * sm_hal_capture.c — STM32 input capture.
 *
 * CubeMX: TIMx Channel y = Input Capture direct mode, PSC sao cho timer
 * đếm 1 MHz, ARR = max, bật global interrupt. Timer 16-bit được mở rộng
 * bằng phần mềm (khoảng giữa 2 cạnh phải < 65.5 ms — PPM luôn thoả).
 * Gắn HAL_TIM_IC_CaptureCallback -> sm_hal_stm32_tim_ic_capture.
 */
#include "sm_hal_capture.h"
#include "sm_hal_stm32.h"

typedef struct {
    TIM_HandleTypeDef *m_tim;
    uint32_t m_channel;
    sm_hal_capture_edge_t m_edge;
    bool m_32bit;
    uint32_t m_last_raw;
    uint32_t m_ext_us;
    sm_hal_capture_cb_fn_t m_cb;
    void *m_arg;
} sm_cap_impl_t;

SM_POOL_DEFINE(sm_cap_impl_t, cap, SM_HAL_CAPTURE_MAX)

#define _impl(x)    ((sm_cap_impl_t*)(x))

static uint32_t active_flag(uint32_t channel)
{
    switch (channel) {
    case TIM_CHANNEL_1: return HAL_TIM_ACTIVE_CHANNEL_1;
    case TIM_CHANNEL_2: return HAL_TIM_ACTIVE_CHANNEL_2;
    case TIM_CHANNEL_3: return HAL_TIM_ACTIVE_CHANNEL_3;
    case TIM_CHANNEL_4: return HAL_TIM_ACTIVE_CHANNEL_4;
    default:            return 0u;
    }
}

sm_hal_capture_t* sm_hal_capture_init(void* _handle, uint32_t _channel,
                                      sm_hal_capture_edge_t _edge)
{
    if (!_handle) return NULL;
    sm_cap_impl_t *p = cap_alloc();
    if (!p) return NULL;
    p->m_tim = (TIM_HandleTypeDef *)_handle;
    p->m_channel = _channel;
    p->m_edge = _edge;
    p->m_32bit = IS_TIM_32B_COUNTER_INSTANCE(p->m_tim->Instance);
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
    uint32_t pol = TIM_INPUTCHANNELPOLARITY_RISING;
    if (p->m_edge == SM_HAL_CAPTURE_FALLING) pol = TIM_INPUTCHANNELPOLARITY_FALLING;
    if (p->m_edge == SM_HAL_CAPTURE_BOTH)    pol = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
    __HAL_TIM_SET_CAPTUREPOLARITY(p->m_tim, p->m_channel, pol);
    p->m_last_raw = __HAL_TIM_GET_COUNTER(p->m_tim);
    p->m_ext_us = p->m_last_raw;
    return (HAL_TIM_IC_Start_IT(p->m_tim, p->m_channel) == HAL_OK) ? SM_OK : SM_ERR;
}

int32_t sm_hal_capture_stop(sm_hal_capture_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    HAL_TIM_IC_Stop_IT(_impl(_this)->m_tim, _impl(_this)->m_channel);
    return SM_OK;
}

void sm_hal_capture_irq(sm_hal_capture_t* _this)
{
    if (!_this) return;
    sm_cap_impl_t *p = _impl(_this);
    const uint32_t raw = HAL_TIM_ReadCapturedValue(p->m_tim, p->m_channel);
    if (p->m_32bit) {
        p->m_ext_us = raw;
    } else {
        p->m_ext_us += (uint16_t)(raw - p->m_last_raw);
    }
    p->m_last_raw = raw;
    if (p->m_cb) p->m_cb(p->m_ext_us, p->m_arg);
}

void sm_hal_stm32_tim_ic_capture(TIM_HandleTypeDef *htim)
{
    for (size_t i = 0; i < SM_HAL_CAPTURE_MAX; i++) {
        if (cap_used[i] && cap_pool[i].m_tim == htim &&
            htim->Channel == (HAL_TIM_ActiveChannel)active_flag(cap_pool[i].m_channel)) {
            sm_hal_capture_irq(&cap_pool[i]);
        }
    }
}
