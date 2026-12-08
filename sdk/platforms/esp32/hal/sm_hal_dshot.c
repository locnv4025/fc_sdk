/*
 * sm_hal_dshot.c — ESP32 DShot bằng RMT TX (ESP-IDF >= v5.1).
 *
 * Mỗi kênh motor là một kênh RMT TX riêng + một bytes encoder (bit0/bit1
 * là 2 symbol RMT). Khung gửi 2 byte, MSB trước; hết khung RMT giữ dây
 * mức thấp. 4 kênh được khởi động lần lượt nên lệch nhau vài µs, ESC
 * không cần đồng bộ.
 *
 * Số kênh RMT TX: ESP32-S3 = 4, ESP32-C3 = 2 -> C3 chỉ chạy được 2 motor
 * DShot (add_channel thứ 3 trả lỗi), quad trên C3 dùng sm_hal_pwm.
 * Không dùng chung kênh RMT với việc khác (LED WS2812...).
 */
#include "sm_hal_dshot.h"
#include "sm_hal_esp32.h"
#include "driver/rmt_tx.h"

#define DSHOT_RMT_RES_HZ    40000000u     /* 25 ns / tick */
#define DSHOT_MIN_TICKS     20u

typedef struct {
    rmt_channel_handle_t m_ch[SM_HAL_DSHOT_CH_MAX];
    rmt_encoder_handle_t m_enc[SM_HAL_DSHOT_CH_MAX];
    uint8_t m_payload[SM_HAL_DSHOT_CH_MAX][2];   /* phải sống tới khi RMT gửi xong */
    uint8_t m_n;
    rmt_symbol_word_t m_bit0;
    rmt_symbol_word_t m_bit1;
    bool m_started;
} sm_dshot_impl_t;

SM_POOL_DEFINE(sm_dshot_impl_t, dshot, SM_HAL_DSHOT_MAX)

#define _impl(x)    ((sm_dshot_impl_t*)(x))

sm_hal_dshot_t* sm_hal_dshot_init(void* _handle, uint32_t _cnt_clock_hz, uint32_t _bitrate)
{
    (void)_handle;
    (void)_cnt_clock_hz;
    if (_bitrate == 0u) return NULL;
    const uint32_t ticks = (DSHOT_RMT_RES_HZ + _bitrate / 2u) / _bitrate;
    if (ticks < DSHOT_MIN_TICKS || ticks > 0x7FFFu) return NULL;

    sm_dshot_impl_t *p = dshot_alloc();
    if (!p) return NULL;
    const uint32_t t1h = (ticks * 3u + 2u) / 4u;     /* 75 %   */
    const uint32_t t0h = (ticks * 3u + 4u) / 8u;     /* 37.5 % */
    p->m_bit1 = (rmt_symbol_word_t) {
        .level0 = 1, .duration0 = t1h, .level1 = 0, .duration1 = ticks - t1h,
    };
    p->m_bit0 = (rmt_symbol_word_t) {
        .level0 = 1, .duration0 = t0h, .level1 = 0, .duration1 = ticks - t0h,
    };
    return p;
}

int32_t sm_hal_dshot_deinit(sm_hal_dshot_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_dshot_impl_t *p = _impl(_this);
    sm_hal_dshot_stop(_this);
    for (uint8_t i = 0; i < p->m_n; i++) {
        rmt_del_encoder(p->m_enc[i]);
        rmt_del_channel(p->m_ch[i]);
    }
    dshot_free(p);
    return SM_OK;
}

int32_t sm_hal_dshot_add_channel(sm_hal_dshot_t* _this, uint32_t _channel)
{
    if (!_this) return SM_ERR_PARAM;
    sm_dshot_impl_t *p = _impl(_this);
    if (p->m_started) return SM_ERR_BUSY;
    if (p->m_n >= SM_HAL_DSHOT_CH_MAX) return SM_ERR_NO_MEM;

    const rmt_tx_channel_config_t ch_cfg = {
        .gpio_num = (gpio_num_t)_channel,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = DSHOT_RMT_RES_HZ,
        .mem_block_symbols = 48,              /* nhỏ nhất trên S3/C3, khung cần 16 */
        .trans_queue_depth = 1,
    };
    rmt_channel_handle_t ch = NULL;
    if (rmt_new_tx_channel(&ch_cfg, &ch) != ESP_OK) return SM_ERR_NO_MEM;

    const rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = p->m_bit0,
        .bit1 = p->m_bit1,
        .flags.msb_first = 1,
    };
    rmt_encoder_handle_t enc = NULL;
    if (rmt_new_bytes_encoder(&enc_cfg, &enc) != ESP_OK) {
        rmt_del_channel(ch);
        return SM_ERR_NO_MEM;
    }

    p->m_ch[p->m_n] = ch;
    p->m_enc[p->m_n] = enc;
    return (int32_t)(p->m_n++);
}

int32_t sm_hal_dshot_start(sm_hal_dshot_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_dshot_impl_t *p = _impl(_this);
    if (p->m_n == 0u) return SM_ERR_PARAM;
    if (p->m_started) return SM_OK;
    for (uint8_t i = 0; i < p->m_n; i++) {
        if (rmt_enable(p->m_ch[i]) != ESP_OK) return SM_ERR;
    }
    p->m_started = true;
    return SM_OK;
}

int32_t sm_hal_dshot_stop(sm_hal_dshot_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_dshot_impl_t *p = _impl(_this);
    if (!p->m_started) return SM_OK;
    for (uint8_t i = 0; i < p->m_n; i++) {
        rmt_disable(p->m_ch[i]);
    }
    p->m_started = false;
    return SM_OK;
}

bool sm_hal_dshot_busy(sm_hal_dshot_t* _this)
{
    if (!_this) return false;
    sm_dshot_impl_t *p = _impl(_this);
    for (uint8_t i = 0; i < p->m_n; i++) {
        if (rmt_tx_wait_all_done(p->m_ch[i], 0) != ESP_OK) return true;
    }
    return false;
}

int32_t sm_hal_dshot_write(sm_hal_dshot_t* _this, const uint16_t* _frames, uint8_t _count)
{
    if (!_this || !_frames) return SM_ERR_PARAM;
    sm_dshot_impl_t *p = _impl(_this);
    if (!p->m_started) return SM_ERR;
    if (_count != p->m_n) return SM_ERR_PARAM;
    if (sm_hal_dshot_busy(_this)) return SM_ERR_BUSY;

    const rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
    int32_t ret = SM_OK;
    for (uint8_t i = 0; i < p->m_n; i++) {
        p->m_payload[i][0] = (uint8_t)(_frames[i] >> 8);
        p->m_payload[i][1] = (uint8_t)(_frames[i] & 0xFFu);
        if (rmt_transmit(p->m_ch[i], p->m_enc[i], p->m_payload[i], 2, &tx_cfg) != ESP_OK) {
            ret = SM_ERR;
        }
    }
    return ret;
}
