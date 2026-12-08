/*
 * sm_hal_uart.c — RA4M2 UART qua r_sci_uart + ring buffer.
 * RX: mỗi byte đến qua UART_EVENT_RX_CHAR (không gọi R_SCI_UART_Read).
 * TX: gửi từng đoạn liên tục của ring, nối tiếp ở UART_EVENT_TX_COMPLETE.
 */
#include "sm_hal_uart.h"
#include "sm_hal_ra.h"
#include "sm_ringbuf.h"

typedef struct {
    uart_instance_t const *m_inst;
    sm_ringbuf_t m_tx;
    sm_ringbuf_t m_rx;
    uint8_t m_tx_mem[SM_HAL_UART_TX_SIZE];
    uint8_t m_rx_mem[SM_HAL_UART_RX_SIZE];
    volatile uint32_t m_tx_inflight;
    bool m_open;
    uint32_t m_baud;
    sm_hal_uart_rx_irq_fn_t m_rx_cb;
    void *m_rx_arg;
    sm_hal_uart_tx_irq_fn_t m_tx_cb;
    void *m_tx_arg;
    uint8_t m_last_rx;
} sm_uart_impl_t;

SM_POOL_DEFINE(sm_uart_impl_t, uart, SM_HAL_UART_MAX)

#define _impl(x)    ((sm_uart_impl_t*)(x))

static void tx_kick(sm_uart_impl_t *p)
{
    const uint32_t pm = sm_hal_ra_irq_save();
    if (p->m_open && p->m_tx_inflight == 0u) {
        const uint8_t *ptr;
        const uint32_t n = sm_ringbuf_peek_contig(&p->m_tx, &ptr);
        if (n > 0u && p->m_inst->p_api->write(p->m_inst->p_ctrl, ptr, n) == FSP_SUCCESS) {
            p->m_tx_inflight = n;
        }
    }
    sm_hal_ra_irq_restore(pm);
}

static void uart_cb(uart_callback_args_t *a)
{
    sm_uart_impl_t *p = (sm_uart_impl_t *)a->p_context;
    switch (a->event) {
    case UART_EVENT_RX_CHAR:
        p->m_last_rx = (uint8_t)a->data;
        sm_hal_uart_rx_irq(p);
        break;
    case UART_EVENT_TX_COMPLETE:
        sm_hal_uart_tx_irq(p);
        break;
    default:                            /* lỗi khung/parity/overflow: bỏ qua */
        break;
    }
}

sm_hal_uart_t* sm_hal_uart_init(void* _uart_handle, uint32_t _baud,
                                uint8_t _stop_bit, uint8_t _data_bit)
{
    (void)_stop_bit; (void)_data_bit;   /* khung theo FSP Configurator */
    if (!_uart_handle) return NULL;
    sm_uart_impl_t *p = uart_alloc();
    if (!p) return NULL;
    p->m_inst = (uart_instance_t const *)_uart_handle;
    p->m_baud = _baud;
    sm_ringbuf_init(&p->m_tx, p->m_tx_mem, sizeof(p->m_tx_mem));
    sm_ringbuf_init(&p->m_rx, p->m_rx_mem, sizeof(p->m_rx_mem));
    return p;
}

int32_t sm_hal_uart_deinit(sm_hal_uart_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_hal_uart_stop(_this);
    uart_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_uart_start(sm_hal_uart_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_uart_impl_t *p = _impl(_this);
    if (p->m_open) return SM_OK;
    const fsp_err_t e = p->m_inst->p_api->open(p->m_inst->p_ctrl, p->m_inst->p_cfg);
    if (e != FSP_SUCCESS && e != FSP_ERR_ALREADY_OPEN) return SM_ERR;
    if (p->m_inst->p_api->callbackSet(p->m_inst->p_ctrl, uart_cb, p, NULL) != FSP_SUCCESS) return SM_ERR;
    p->m_open = true;
    if (p->m_baud) sm_hal_uart_set_baud_rate(p, p->m_baud);
    return SM_OK;
}

int32_t sm_hal_uart_stop(sm_hal_uart_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_uart_impl_t *p = _impl(_this);
    if (p->m_open) {
        p->m_inst->p_api->close(p->m_inst->p_ctrl);
        p->m_open = false;
        p->m_tx_inflight = 0;
    }
    return SM_OK;
}

int32_t sm_hal_uart_write(sm_hal_uart_t* _this, const uint8_t* _data, uint32_t _len)
{
    if (!_this || !_data) return SM_ERR_PARAM;
    const uint32_t n = sm_ringbuf_write(&_impl(_this)->m_tx, _data, _len);
    tx_kick(_impl(_this));
    return (int32_t)n;
}

int32_t sm_hal_uart_read(sm_hal_uart_t* _this, uint8_t* _data, uint32_t _len)
{
    if (!_this || !_data) return SM_ERR_PARAM;
    return (int32_t)sm_ringbuf_read(&_impl(_this)->m_rx, _data, _len);
}

int32_t sm_hal_uart_tx_free(sm_hal_uart_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    return (int32_t)sm_ringbuf_free(&_impl(_this)->m_tx);
}

int32_t sm_hal_uart_set_rx_cb(sm_hal_uart_t* _this, sm_hal_uart_rx_irq_fn_t _cb, void* _arg)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_rx_cb = _cb;
    _impl(_this)->m_rx_arg = _arg;
    return SM_OK;
}

int32_t sm_hal_uart_set_tx_cb(sm_hal_uart_t* _this, sm_hal_uart_tx_irq_fn_t _cb, void* _arg)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_tx_cb = _cb;
    _impl(_this)->m_tx_arg = _arg;
    return SM_OK;
}

void sm_hal_uart_rx_irq(sm_hal_uart_t* _this)
{
    sm_uart_impl_t *p = _impl(_this);
    sm_ringbuf_put(&p->m_rx, p->m_last_rx);
    if (p->m_rx_cb) p->m_rx_cb(p->m_last_rx, p->m_rx_arg);
}

void sm_hal_uart_tx_irq(sm_hal_uart_t* _this)
{
    sm_uart_impl_t *p = _impl(_this);
    sm_ringbuf_skip(&p->m_tx, p->m_tx_inflight);
    p->m_tx_inflight = 0;
    if (p->m_tx_cb) p->m_tx_cb(p->m_tx_arg);
    tx_kick(p);
}

int32_t sm_hal_uart_set_baud_rate(sm_hal_uart_t* _this, uint32_t _baud)
{
    if (!_this) return SM_ERR_PARAM;
    sm_uart_impl_t *p = _impl(_this);
    p->m_baud = _baud;
    if (!p->m_open) return SM_OK;
    baud_setting_t bs;
    if (R_SCI_UART_BaudCalculate(_baud, true, 5000u, &bs) != FSP_SUCCESS) return SM_ERR;
    return (p->m_inst->p_api->baudSet(p->m_inst->p_ctrl, &bs) == FSP_SUCCESS) ? SM_OK : SM_ERR;
}
