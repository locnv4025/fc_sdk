/*
 * sm_hal_io.c — RA4M2 GPIO qua r_ioport. _handle bỏ qua,
 * _pin = bsp_io_port_pin_t (ví dụ BSP_IO_PORT_01_PIN_04).
 */
#include "sm_hal_io.h"
#include "sm_hal_ra.h"

typedef struct {
    bsp_io_port_pin_t m_pin;
} sm_io_impl_t;

SM_POOL_DEFINE(sm_io_impl_t, io, SM_HAL_IO_MAX)

#define _impl(x)    ((sm_io_impl_t*)(x))

sm_hal_io_t* sm_hal_io_init(void* _handle, uint16_t _pin)
{
    (void)_handle;
    sm_io_impl_t *p = io_alloc();
    if (!p) return NULL;
    p->m_pin = (bsp_io_port_pin_t)_pin;
    return p;
}

int32_t sm_hal_io_deinit(sm_hal_io_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    io_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_io_read(sm_hal_io_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    bsp_io_level_t lv = BSP_IO_LEVEL_LOW;
    if (R_IOPORT_PinRead(&g_ioport_ctrl, _impl(_this)->m_pin, &lv) != FSP_SUCCESS) return SM_ERR;
    return (lv == BSP_IO_LEVEL_HIGH) ? 1 : 0;
}

int32_t sm_hal_io_write(sm_hal_io_t* _this, sm_hal_io_status_t _status)
{
    if (!_this) return SM_ERR_PARAM;
    return (R_IOPORT_PinWrite(&g_ioport_ctrl, _impl(_this)->m_pin,
                              (_status == SM_HAL_IO_SET) ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW)
            == FSP_SUCCESS) ? SM_OK : SM_ERR;
}

int32_t sm_hal_io_open(sm_hal_io_t* _this, sm_hal_io_mode_t _mode)
{
    if (!_this) return SM_ERR_PARAM;
    uint32_t cfg;
    switch (_mode) {
    case SM_HAL_IO_INPUT_NOPULL:   cfg = IOPORT_CFG_PORT_DIRECTION_INPUT; break;
    case SM_HAL_IO_INPUT_PULLUP:   cfg = IOPORT_CFG_PORT_DIRECTION_INPUT | IOPORT_CFG_PULLUP_ENABLE; break;
    case SM_HAL_IO_INPUT_PULLDOWN: return SM_ERR_UNSUPPORTED;      /* RA không có pull-down */
    case SM_HAL_IO_OUTPUT_PP:      cfg = IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_HIGH; break;
    case SM_HAL_IO_OUTPUT_OD:      cfg = IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_NMOS_ENABLE |
                                         IOPORT_CFG_PORT_OUTPUT_HIGH; break;
    default: return SM_ERR_PARAM;
    }
    return (R_IOPORT_PinCfg(&g_ioport_ctrl, _impl(_this)->m_pin, cfg) == FSP_SUCCESS) ? SM_OK : SM_ERR;
}

int32_t sm_hal_io_close(sm_hal_io_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    return (R_IOPORT_PinCfg(&g_ioport_ctrl, _impl(_this)->m_pin,
                            IOPORT_CFG_PORT_DIRECTION_INPUT) == FSP_SUCCESS) ? SM_OK : SM_ERR;
}
