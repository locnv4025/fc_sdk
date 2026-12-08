/* rc_ctrl.c — xem rc_ctrl.h */
#include "rc_ctrl.h"
#include "sm_hal_sys.h"

static rc_ctrl_cfg_t s_cfg;
static bool          s_ready;
static uint16_t      s_ch[RC_MAX_CH];
static uint8_t       s_seq;
static rcl_decoder_t s_dec;
static rcl_status_t  s_fc;
static bool          s_fc_ever;
static uint32_t      s_fc_ms;

int32_t rc_ctrl_init(const rc_ctrl_cfg_t *cfg)
{
    if (!cfg || !cfg->uart) {
        return SM_ERR_PARAM;
    }
    s_cfg = *cfg;
    for (int i = 0; i < RC_MAX_CH; i++) {
        s_ch[i] = 1500u;
    }
    s_ch[2] = 1000u;                       /* ga thấp nhất */
    for (int i = RC_CTRL_STICKS; i < RC_MAX_CH; i++) {
        s_ch[i] = 1000u;                   /* công tắc tắt (arm = tắt) */
    }
    for (int i = 0; i < RC_CTRL_SWITCHES; i++) {
        if (s_cfg.sw[i]) {
            sm_hal_io_open(s_cfg.sw[i], SM_HAL_IO_INPUT_PULLUP);
        }
    }
    s_seq = 0;
    s_fc_ever = false;
    rcl_decoder_init(&s_dec);
    s_ready = (sm_hal_uart_start(s_cfg.uart) == SM_OK);
    return s_ready ? SM_OK : SM_ERR;
}

void rc_ctrl_set_channel(uint8_t ch, uint16_t us)
{
    if (ch < RC_MAX_CH) {
        s_ch[ch] = (uint16_t)SAT(us, 2000u, 1000u);
    }
}

uint16_t rc_ctrl_channel(uint8_t ch)
{
    return (ch < RC_MAX_CH) ? s_ch[ch] : 0u;
}

/* mV -> µs tuyến tính theo dải đã hiệu chuẩn. */
static uint16_t stick_us(int i, int32_t mv)
{
    const int32_t lo = s_cfg.stick_min_mv[i];
    const int32_t hi = s_cfg.stick_max_mv[i];
    if (hi <= lo) {
        return 1500u;
    }
    int32_t us = 1000 + (int32_t)(((int64_t)(mv - lo) * 1000) / (hi - lo));
    us = SAT(us, 2000, 1000);
    if (s_cfg.stick_invert[i]) {
        us = 3000 - us;
    }
    return (uint16_t)us;
}

void rc_ctrl_step(void)
{
    if (!s_ready) {
        return;
    }
    uint8_t flags = 0u;

    if (s_cfg.adc) {
        for (int i = 0; i < RC_CTRL_STICKS; i++) {
            const int32_t mv = sm_hal_adc_read_mv(s_cfg.adc, s_cfg.adc_index[i]);
            if (mv < 0) {
                flags |= RCL_RC_FLAG_FAILSAFE;    /* đầu vào hỏng: báo FC */
            } else {
                s_ch[i] = stick_us(i, mv);
            }
        }
    }
    for (int i = 0; i < RC_CTRL_SWITCHES; i++) {
        if (s_cfg.sw[i]) {
            const int32_t v = sm_hal_io_read(s_cfg.sw[i]);
            s_ch[RC_CTRL_STICKS + i] = (v > 0) ? 2000u : 1000u;
        }
    }

    rcl_rc_t rc;
    rc.count = RC_MAX_CH;
    rc.flags = flags;
    for (int i = 0; i < RC_MAX_CH; i++) {
        rc.ch_us[i] = s_ch[i];
    }
    uint8_t frame[RCL_FRAME_MAX];
    const size_t n = rcl_encode_rc(frame, sizeof(frame), s_seq, &rc);
    if (n > 0u && sm_hal_uart_tx_free(s_cfg.uart) >= (int32_t)n) {
        sm_hal_uart_write(s_cfg.uart, frame, (uint32_t)n);
        s_seq++;
    }

    uint8_t buf[64];
    int32_t got;
    while ((got = sm_hal_uart_read(s_cfg.uart, buf, sizeof(buf))) > 0) {
        for (int32_t i = 0; i < got; i++) {
            if (rcl_decode_byte(&s_dec, buf[i]) == RCL_MSG_STATUS &&
                rcl_parse_status(&s_dec, &s_fc)) {
                s_fc_ever = true;
                s_fc_ms = sm_hal_sys_get_ms();
            }
        }
    }
}

bool rc_ctrl_fc_status(rcl_status_t *out, uint32_t *age_ms)
{
    if (!s_fc_ever) {
        return false;
    }
    if (out) {
        *out = s_fc;
    }
    if (age_ms) {
        *age_ms = sm_hal_sys_get_ms() - s_fc_ms;
    }
    return true;
}
