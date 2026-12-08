/*
 * sm_hal_sys.c — RA4M2: µs từ một GPT32 chạy tự do (periodic, period
 * tối đa), mở rộng 64-bit bằng phần mềm. Phải gọi get_us ít nhất một
 * lần mỗi chu kỳ tràn của timer (GPT32 ở 25 MHz: ~171 s).
 */
#include "sm_hal_sys.h"
#include "sm_hal_ra.h"

static timer_instance_t const *s_tmr;
static uint32_t s_freq_hz;
static uint32_t s_period;
static uint32_t s_last;
static uint64_t s_ticks;

int32_t sm_hal_ra_timer_open(timer_instance_t const *t)
{
    const fsp_err_t e = t->p_api->open(t->p_ctrl, t->p_cfg);
    return (e == FSP_SUCCESS || e == FSP_ERR_ALREADY_OPEN) ? SM_OK : SM_ERR;
}

int32_t sm_hal_sys_init(void *_tick_handle)
{
    s_tmr = (timer_instance_t const *)_tick_handle;
    if (!s_tmr) return SM_ERR_PARAM;
    if (sm_hal_ra_timer_open(s_tmr) != SM_OK) return SM_ERR;

    timer_info_t info;
    if (s_tmr->p_api->infoGet(s_tmr->p_ctrl, &info) != FSP_SUCCESS) return SM_ERR;
    s_freq_hz = info.clock_frequency;
    s_period = info.period_counts;
    if (s_freq_hz < 1000000u) return SM_ERR_PARAM;

    if (s_tmr->p_api->start(s_tmr->p_ctrl) != FSP_SUCCESS) return SM_ERR;
    timer_status_t st;
    s_tmr->p_api->statusGet(s_tmr->p_ctrl, &st);
    s_last = st.counter;
    s_ticks = 0;
    return SM_OK;
}

static uint64_t ticks_now(void)
{
    const uint32_t pm = sm_hal_ra_irq_save();
    timer_status_t st;
    s_tmr->p_api->statusGet(s_tmr->p_ctrl, &st);
    const uint32_t c = st.counter;
    uint32_t d;
    if (c >= s_last) {
        d = c - s_last;
    } else {
        d = (s_period - s_last) + c;     /* tràn tại period_counts */
    }
    s_last = c;
    s_ticks += d;
    const uint64_t t = s_ticks;
    sm_hal_ra_irq_restore(pm);
    return t;
}

uint32_t sm_hal_sys_get_us(void)
{
    if (!s_tmr) return 0;
    return (uint32_t)(ticks_now() / (s_freq_hz / 1000000u));
}

uint32_t sm_hal_sys_get_ms(void)
{
    if (!s_tmr) return 0;
    return (uint32_t)(ticks_now() / (s_freq_hz / 1000u));
}

void sm_hal_sys_delay_ms(uint32_t _ms)
{
    R_BSP_SoftwareDelay(_ms, BSP_DELAY_UNITS_MILLISECONDS);
}

void sm_hal_sys_delay_us(uint32_t _us)
{
    R_BSP_SoftwareDelay(_us, BSP_DELAY_UNITS_MICROSECONDS);
}
