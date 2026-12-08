/*
 * sm_hal_spi.c — RA4M2 SPI master qua r_spi, CS bằng GPIO.
 *
 * FSP Configurator: r_spi Master, 8 bit, MSB first, SSL = software
 * (không dùng chân SSLx), bitrate bất kỳ. SDK sao chép cấu hình, ghi
 * đè CPOL/CPHA và bitrate theo từng thiết bị (R_SPI_CalculateBitrate),
 * mở lại instance khi cần đổi.
 */
#include "sm_hal_spi.h"
#include "sm_hal_sys.h"
#include "sm_hal_ra.h"
#include "r_spi.h"

/* Trạng thái từng bus (instance) — chia sẻ giữa các thiết bị. */
typedef struct {
    spi_instance_t const *m_inst;
    spi_cfg_t m_cfg;
    spi_extended_cfg_t m_ext;
    uint32_t m_cur_hz;
    uint8_t m_cur_mode;
    bool m_open;
    volatile int32_t m_event;   /* -1 = đang chờ, SPI_EVENT_xxx khi xong */
} sm_spi_bus_t;

typedef struct {
    sm_spi_bus_t *m_bus;
    sm_hal_io_t *m_cs;
    uint8_t m_mode;
    uint32_t m_hz;
} sm_spi_impl_t;

SM_POOL_DEFINE(sm_spi_impl_t, spi, SM_HAL_SPI_MAX)
static sm_spi_bus_t s_bus[SM_HAL_SPI_MAX];

#define _impl(x)    ((sm_spi_impl_t*)(x))

static void spi_cb(spi_callback_args_t *a)
{
    sm_spi_bus_t *b = (sm_spi_bus_t *)a->p_context;
    b->m_event = (int32_t)a->event;
}

static sm_spi_bus_t *bus_get(spi_instance_t const *inst)
{
    for (size_t i = 0; i < SM_HAL_SPI_MAX; i++) {
        if (s_bus[i].m_inst == inst) return &s_bus[i];
    }
    for (size_t i = 0; i < SM_HAL_SPI_MAX; i++) {
        if (!s_bus[i].m_inst) {
            s_bus[i].m_inst = inst;
            s_bus[i].m_cfg = *inst->p_cfg;
            s_bus[i].m_ext = *(spi_extended_cfg_t const *)inst->p_cfg->p_extend;
            s_bus[i].m_cfg.p_extend = &s_bus[i].m_ext;
            s_bus[i].m_cfg.p_callback = spi_cb;
            s_bus[i].m_cfg.p_context = &s_bus[i];
            return &s_bus[i];
        }
    }
    return NULL;
}

/* Mở lại bus với mode/tốc độ của thiết bị nếu khác cấu hình hiện tại. */
static int32_t bus_apply(sm_spi_bus_t *b, uint8_t mode, uint32_t hz)
{
    if (b->m_open && b->m_cur_hz == hz && b->m_cur_mode == mode) return SM_OK;
    if (b->m_open) {
        b->m_inst->p_api->close(b->m_inst->p_ctrl);
        b->m_open = false;
    }
    b->m_cfg.clk_polarity = (mode >= 2u) ? SPI_CLK_POLARITY_HIGH : SPI_CLK_POLARITY_LOW;
    b->m_cfg.clk_phase = (mode & 1u) ? SPI_CLK_PHASE_EDGE_EVEN : SPI_CLK_PHASE_EDGE_ODD;
    if (R_SPI_CalculateBitrate(hz, &b->m_ext.spck_div) != FSP_SUCCESS) return SM_ERR;
    if (b->m_inst->p_api->open(b->m_inst->p_ctrl, &b->m_cfg) != FSP_SUCCESS) return SM_ERR;
    b->m_open = true;
    b->m_cur_hz = hz;
    b->m_cur_mode = mode;
    return SM_OK;
}

sm_hal_spi_t* sm_hal_spi_init(void* _bus_handle, sm_hal_io_t* _cs,
                              sm_hal_spi_mode_t _mode, uint32_t _max_hz)
{
    if (!_bus_handle || !_cs) return NULL;
    sm_spi_bus_t *b = bus_get((spi_instance_t const *)_bus_handle);
    if (!b) return NULL;
    sm_spi_impl_t *p = spi_alloc();
    if (!p) return NULL;
    p->m_bus = b;
    p->m_cs = _cs;
    p->m_mode = (uint8_t)_mode;
    p->m_hz = _max_hz;
    sm_hal_io_open(_cs, SM_HAL_IO_OUTPUT_PP);
    sm_hal_io_write(_cs, SM_HAL_IO_SET);
    if (bus_apply(b, p->m_mode, p->m_hz) != SM_OK) {
        spi_free(p);
        return NULL;
    }
    return p;
}

int32_t sm_hal_spi_deinit(sm_hal_spi_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    spi_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_spi_set_speed(sm_hal_spi_t* _this, uint32_t _max_hz)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_hz = _max_hz;
    return SM_OK;                       /* áp ở giao dịch kế tiếp */
}

int32_t sm_hal_spi_transfer(sm_hal_spi_t* _this, const uint8_t* _tx,
                            uint8_t* _rx, uint32_t _len, uint32_t _timeout_ms)
{
    if (!_this || !_tx || _len == 0u) return SM_ERR_PARAM;
    sm_spi_impl_t *p = _impl(_this);
    sm_spi_bus_t *b = p->m_bus;
    if (bus_apply(b, p->m_mode, p->m_hz) != SM_OK) return SM_ERR;

    b->m_event = -1;
    sm_hal_io_write(p->m_cs, SM_HAL_IO_RESET);
    fsp_err_t e;
    if (_rx) {
        e = b->m_inst->p_api->writeRead(b->m_inst->p_ctrl, _tx, _rx, _len, SPI_BIT_WIDTH_8_BITS);
    } else {
        e = b->m_inst->p_api->write(b->m_inst->p_ctrl, _tx, _len, SPI_BIT_WIDTH_8_BITS);
    }
    int32_t r = SM_OK;
    if (e != FSP_SUCCESS) {
        r = SM_ERR;
    } else {
        const uint32_t t0 = sm_hal_sys_get_us();
        const uint32_t limit_us = (_timeout_ms ? _timeout_ms : 1u) * 1000u;
        while (b->m_event < 0) {
            if ((uint32_t)(sm_hal_sys_get_us() - t0) > limit_us) {
                r = SM_ERR_TIMEOUT;
                b->m_inst->p_api->close(b->m_inst->p_ctrl);   /* huỷ, mở lại lần sau */
                b->m_open = false;
                break;
            }
        }
        if (r == SM_OK && b->m_event != (int32_t)SPI_EVENT_TRANSFER_COMPLETE) r = SM_ERR;
    }
    sm_hal_io_write(p->m_cs, SM_HAL_IO_SET);
    return r;
}
