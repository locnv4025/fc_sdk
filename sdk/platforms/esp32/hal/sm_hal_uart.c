/*
 * sm_hal_uart.c — ESP32 UART qua driver của ESP-IDF (driver có sẵn ring
 * TX/RX và ISR riêng, nên rx_irq/tx_irq/callback không dùng).
 * _uart_handle = (void*)(uintptr_t)uart_port_t.
 */
#include "sm_hal_uart.h"
#include "sm_hal_esp32.h"
#include "driver/uart.h"

typedef struct {
    uart_port_t m_port;
    uint32_t m_baud;
    uint8_t m_stop;
    uint8_t m_data;
    int m_tx_io;
    int m_rx_io;
    bool m_installed;
} sm_uart_impl_t;

SM_POOL_DEFINE(sm_uart_impl_t, uart, SM_HAL_UART_MAX)

#define _impl(x)    ((sm_uart_impl_t*)(x))

sm_hal_uart_t* sm_hal_uart_init(void* _uart_handle, uint32_t _baud,
                                uint8_t _stop_bit, uint8_t _data_bit)
{
    sm_uart_impl_t *p = uart_alloc();
    if (!p) return NULL;
    p->m_port = (uart_port_t)(uintptr_t)_uart_handle;
    p->m_baud = _baud;
    p->m_stop = _stop_bit;
    p->m_data = _data_bit;
    p->m_tx_io = UART_PIN_NO_CHANGE;
    p->m_rx_io = UART_PIN_NO_CHANGE;
    return p;
}

int32_t sm_hal_uart_esp32_set_pins(sm_hal_uart_t *_this, int tx_io, int rx_io)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_tx_io = tx_io;
    _impl(_this)->m_rx_io = rx_io;
    return SM_OK;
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
    if (p->m_installed) return SM_OK;

    const uart_config_t cfg = {
        .baud_rate = (int)p->m_baud,
        .data_bits = (p->m_data == 7u) ? UART_DATA_7_BITS : UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = (p->m_stop == 2u) ? UART_STOP_BITS_2 : UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(p->m_port, SM_HAL_UART_RX_SIZE, SM_HAL_UART_TX_SIZE,
                            0, NULL, 0) != ESP_OK) return SM_ERR;
    if (uart_param_config(p->m_port, &cfg) != ESP_OK ||
        uart_set_pin(p->m_port, p->m_tx_io, p->m_rx_io,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(p->m_port);
        return SM_ERR;
    }
    p->m_installed = true;
    return SM_OK;
}

int32_t sm_hal_uart_stop(sm_hal_uart_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_uart_impl_t *p = _impl(_this);
    if (p->m_installed) {
        uart_driver_delete(p->m_port);
        p->m_installed = false;
    }
    return SM_OK;
}

int32_t sm_hal_uart_tx_free(sm_hal_uart_t* _this)
{
    if (!_this || !_impl(_this)->m_installed) return SM_ERR_PARAM;
    size_t free_bytes = 0;
    if (uart_get_tx_buffer_free_size(_impl(_this)->m_port, &free_bytes) != ESP_OK) return SM_ERR;
    return (int32_t)free_bytes;
}

int32_t sm_hal_uart_write(sm_hal_uart_t* _this, const uint8_t* _data, uint32_t _len)
{
    if (!_this || !_data || !_impl(_this)->m_installed) return SM_ERR_PARAM;
    /* Không ghi vượt chỗ trống để uart_write_bytes không chặn. */
    const int32_t free_bytes = sm_hal_uart_tx_free(_this);
    if (free_bytes <= 0) return 0;
    if (_len > (uint32_t)free_bytes) _len = (uint32_t)free_bytes;
    const int n = uart_write_bytes(_impl(_this)->m_port, (const char *)_data, _len);
    return (n < 0) ? SM_ERR : n;
}

int32_t sm_hal_uart_read(sm_hal_uart_t* _this, uint8_t* _data, uint32_t _len)
{
    if (!_this || !_data || !_impl(_this)->m_installed) return SM_ERR_PARAM;
    const int n = uart_read_bytes(_impl(_this)->m_port, _data, _len, 0);
    return (n < 0) ? SM_ERR : n;
}

int32_t sm_hal_uart_set_rx_cb(sm_hal_uart_t* _this, sm_hal_uart_rx_irq_fn_t _cb, void* _arg)
{
    (void)_this; (void)_cb; (void)_arg;
    return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_uart_set_tx_cb(sm_hal_uart_t* _this, sm_hal_uart_tx_irq_fn_t _cb, void* _arg)
{
    (void)_this; (void)_cb; (void)_arg;
    return SM_ERR_UNSUPPORTED;
}

void sm_hal_uart_rx_irq(sm_hal_uart_t* _this) { (void)_this; }
void sm_hal_uart_tx_irq(sm_hal_uart_t* _this) { (void)_this; }

int32_t sm_hal_uart_set_baud_rate(sm_hal_uart_t* _this, uint32_t _baud)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_baud = _baud;
    if (!_impl(_this)->m_installed) return SM_OK;
    return (uart_set_baudrate(_impl(_this)->m_port, _baud) == ESP_OK) ? SM_OK : SM_ERR;
}
