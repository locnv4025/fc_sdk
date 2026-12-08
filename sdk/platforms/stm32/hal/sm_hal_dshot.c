/*
 * sm_hal_dshot.c — STM32 DShot bằng timer PWM + DMA burst (F4 và G4).
 *
 * Mỗi bit = 1 chu kỳ timer. Mỗi update event, DMA ghi một "slot" gồm
 * CCR(lo)..CCR(hi) qua TIMx_DMAR (DMA burst). Buffer = 16 slot bit + 2
 * slot CCR = 0 để kéo dây về mức thấp sau khung. CCR có preload nên giá
 * trị ghi ở update n có hiệu lực từ chu kỳ n+1.
 *
 * Cấu hình CubeMX:
 *   - TIMx: các kênh motor = PWM Generation CHx, PSC = 0 (khuyên dùng),
 *     ARR bất kỳ (SDK đặt lại theo bitrate).
 *       F401: TIM2..5 = 84 MHz | F405: TIM3/4 = 84 MHz, TIM1/8 = 168 MHz
 *       G431: mọi timer = 170 MHz (sysclk 170 MHz).
 *   - DMA Settings của TIMx: thêm TIMx_UP, Memory To Peripheral, Mode
 *     Normal, Increment Address: Memory, Data Width: Word / Word.
 *   - NVIC: bật ngắt DMA stream/channel đó (CubeMX mặc định bật). HAL cần
 *     ngắt DMA để biết khung đã phát xong.
 *   - Nên đặt GPIO speed của chân motor >= Medium.
 * Khi DMA xong, HAL gọi HAL_TIM_PeriodElapsedCallback(htim của DShot);
 * sm_hal_stm32_tim_period_elapsed bỏ qua htim không phải sm_hal_timer.
 *
 * Yêu cầu STM32Cube HAL có HAL_TIM_DMABurst_MultiWriteStart (F4 HAL
 * >= 1.7.x, mọi bản G4 HAL).
 */
#include "sm_hal_dshot.h"
#include "sm_hal_stm32.h"

#define DSHOT_FRAME_BITS    16u
#define DSHOT_TAIL_SLOTS    2u
#define DSHOT_SLOTS         (DSHOT_FRAME_BITS + DSHOT_TAIL_SLOTS)
#define DSHOT_MIN_TICKS     20u       /* dưới mức này sai số duty quá lớn */

typedef struct {
    TIM_HandleTypeDef *m_tim;
    uint32_t m_channel[SM_HAL_DSHOT_CH_MAX];   /* TIM_CHANNEL_x */
    uint8_t m_pos[SM_HAL_DSHOT_CH_MAX];        /* 0..3 = CCR1..CCR4 */
    uint8_t m_n;
    uint8_t m_lo;                              /* CCR đầu tiên của burst */
    uint8_t m_len;                             /* số thanh ghi mỗi burst */
    uint32_t m_bit0;
    uint32_t m_bit1;
    bool m_started;
    uint32_t m_buf[DSHOT_SLOTS * SM_HAL_DSHOT_CH_MAX];
} sm_dshot_impl_t;

SM_POOL_DEFINE(sm_dshot_impl_t, dshot, SM_HAL_DSHOT_MAX)

#define _impl(x)    ((sm_dshot_impl_t*)(x))

static const uint32_t s_burst_base[4] = {
    TIM_DMABASE_CCR1, TIM_DMABASE_CCR2, TIM_DMABASE_CCR3, TIM_DMABASE_CCR4
};
static const uint32_t s_burst_len[4] = {
    TIM_DMABURSTLENGTH_1TRANSFER, TIM_DMABURSTLENGTH_2TRANSFERS,
    TIM_DMABURSTLENGTH_3TRANSFERS, TIM_DMABURSTLENGTH_4TRANSFERS
};

static int32_t channel_pos(uint32_t _channel)
{
    switch (_channel) {
    case TIM_CHANNEL_1: return 0;
    case TIM_CHANNEL_2: return 1;
    case TIM_CHANNEL_3: return 2;
    case TIM_CHANNEL_4: return 3;
    default:            return -1;
    }
}

sm_hal_dshot_t* sm_hal_dshot_init(void* _handle, uint32_t _cnt_clock_hz, uint32_t _bitrate)
{
    if (!_handle || _cnt_clock_hz == 0u || _bitrate == 0u) return NULL;
    TIM_HandleTypeDef *h = (TIM_HandleTypeDef *)_handle;

    /* DMA TIMx_UP phải được CubeMX gắn vào handle, đúng kiểu truyền. */
    DMA_HandleTypeDef *d = h->hdma[TIM_DMA_ID_UPDATE];
    if (!d) return NULL;
    if (d->Init.Direction != DMA_MEMORY_TO_PERIPH || d->Init.Mode != DMA_NORMAL ||
        d->Init.MemInc != DMA_MINC_ENABLE || d->Init.PeriphInc != DMA_PINC_DISABLE ||
        d->Init.MemDataAlignment != DMA_MDATAALIGN_WORD ||
        d->Init.PeriphDataAlignment != DMA_PDATAALIGN_WORD) {
        return NULL;
    }

    const uint32_t ticks = _cnt_clock_hz / _bitrate;
    if (ticks < DSHOT_MIN_TICKS) return NULL;
    if (!IS_TIM_32B_COUNTER_INSTANCE(h->Instance) && ticks > 0x10000u) return NULL;

    sm_dshot_impl_t *p = dshot_alloc();
    if (!p) return NULL;
    p->m_tim = h;
    p->m_bit0 = (ticks * 3u + 4u) / 8u;      /* 37.5 % */
    p->m_bit1 = (ticks * 3u + 2u) / 4u;      /* 75 %   */

    __HAL_TIM_SET_AUTORELOAD(h, ticks - 1u);
    SET_BIT(h->Instance->CR1, TIM_CR1_ARPE);
    h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    return p;
}

int32_t sm_hal_dshot_deinit(sm_hal_dshot_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_hal_dshot_stop(_this);
    dshot_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_dshot_add_channel(sm_hal_dshot_t* _this, uint32_t _channel)
{
    if (!_this) return SM_ERR_PARAM;
    sm_dshot_impl_t *p = _impl(_this);
    if (p->m_started) return SM_ERR_BUSY;
    if (p->m_n >= SM_HAL_DSHOT_CH_MAX) return SM_ERR_NO_MEM;
    const int32_t pos = channel_pos(_channel);
    if (pos < 0) return SM_ERR_PARAM;
    for (uint8_t i = 0; i < p->m_n; i++) {
        if (p->m_pos[i] == (uint8_t)pos) return SM_ERR_PARAM;
    }

    p->m_channel[p->m_n] = _channel;
    p->m_pos[p->m_n] = (uint8_t)pos;
    p->m_n++;

    uint8_t lo = 3u, hi = 0u;
    for (uint8_t i = 0; i < p->m_n; i++) {
        lo = MATH_MIN2(lo, p->m_pos[i]);
        hi = MATH_MAX2(hi, p->m_pos[i]);
    }
    p->m_lo = lo;
    p->m_len = (uint8_t)(hi - lo + 1u);

    __HAL_TIM_SET_COMPARE(p->m_tim, _channel, 0u);
    __HAL_TIM_ENABLE_OCxPRELOAD(p->m_tim, _channel);
    return (int32_t)(p->m_n - 1u);
}

int32_t sm_hal_dshot_start(sm_hal_dshot_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_dshot_impl_t *p = _impl(_this);
    if (p->m_n == 0u) return SM_ERR_PARAM;

    for (uint8_t i = 0; i < p->m_n; i++) {
        __HAL_TIM_SET_COMPARE(p->m_tim, p->m_channel[i], 0u);
    }
    p->m_tim->Instance->EGR = TIM_EGR_UG;            /* nạp ARR/CCR preload */
    for (uint8_t i = 0; i < p->m_n; i++) {
        if (HAL_TIM_PWM_Start(p->m_tim, p->m_channel[i]) != HAL_OK) return SM_ERR;
    }
    p->m_started = true;
    return SM_OK;
}

int32_t sm_hal_dshot_stop(sm_hal_dshot_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_dshot_impl_t *p = _impl(_this);
    (void)HAL_TIM_DMABurst_WriteStop(p->m_tim, TIM_DMA_UPDATE);
    for (uint8_t i = 0; i < p->m_n; i++) {
        __HAL_TIM_SET_COMPARE(p->m_tim, p->m_channel[i], 0u);
        (void)HAL_TIM_PWM_Stop(p->m_tim, p->m_channel[i]);
    }
    p->m_started = false;
    return SM_OK;
}

int32_t sm_hal_dshot_write(sm_hal_dshot_t* _this, const uint16_t* _frames, uint8_t _count)
{
    if (!_this || !_frames) return SM_ERR_PARAM;
    sm_dshot_impl_t *p = _impl(_this);
    if (!p->m_started) return SM_ERR;
    if (_count != p->m_n) return SM_ERR_PARAM;

    TIM_HandleTypeDef *h = p->m_tim;
    if (HAL_DMA_GetState(h->hdma[TIM_DMA_ID_UPDATE]) == HAL_DMA_STATE_BUSY) return SM_ERR_BUSY;

    /* Khung trước đã xong: tắt request UDE + trả DMABurstState về READY. */
    (void)HAL_TIM_DMABurst_WriteStop(h, TIM_DMA_UPDATE);

    const uint32_t len = p->m_len;
    memset(p->m_buf, 0, sizeof(p->m_buf));
    for (uint32_t b = 0; b < DSHOT_FRAME_BITS; b++) {
        const uint32_t shift = (DSHOT_FRAME_BITS - 1u) - b;       /* MSB trước */
        uint32_t *slot = &p->m_buf[b * len];
        for (uint8_t i = 0; i < p->m_n; i++) {
            slot[p->m_pos[i] - p->m_lo] = ((_frames[i] >> shift) & 1u) ? p->m_bit1 : p->m_bit0;
        }
    }
    __DMB();

    if (HAL_TIM_DMABurst_MultiWriteStart(h, s_burst_base[p->m_lo], TIM_DMA_UPDATE, p->m_buf,
                                         s_burst_len[len - 1u], DSHOT_SLOTS * len) != HAL_OK) {
        return SM_ERR;
    }
    return SM_OK;
}

bool sm_hal_dshot_busy(sm_hal_dshot_t* _this)
{
    if (!_this) return false;
    TIM_HandleTypeDef *h = _impl(_this)->m_tim;
    return HAL_DMA_GetState(h->hdma[TIM_DMA_ID_UPDATE]) == HAL_DMA_STATE_BUSY;
}
