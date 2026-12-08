/*
 * sm_hal_uart.c — STM32 UART, interrupt mode + ring buffer.
 *
 * CubeMX: bật USARTx global interrupt. Gắn 3 callback HAL theo
 * sm_hal_stm32.h. TX gửi từng đoạn liên tục của ring bằng
 * HAL_UART_Transmit_IT; RX nhận từng byte bằng HAL_UART_Receive_IT.
 */
#include "sm_hal_uart.h"
#include "sm_hal_stm32.h"
#include "sm_ringbuf.h"

typedef struct {
    UART_HandleTypeDef *m_uart;
    sm_ringbuf_t m_tx;
    sm_ringbuf_t m_rx;
    uint8_t m_tx_mem[SM_HAL_UART_TX_SIZE];
    uint8_t m_rx_mem[SM_HAL_UART_RX_SIZE];
    uint8_t m_rx_byte;
    volatile uint32_t m_tx_inflight;    /* số byte đang gửi, 0 = rảnh */
    bool m_started;
    sm_hal_uart_rx_irq_fn_t m_rx_cb;
    void *m_rx_arg;
    sm_hal_uart_tx_irq_fn_t m_tx_cb;
    void *m_tx_arg;
} sm_uart_impl_t;

SM_POOL_DEFINE(sm_uart_impl_t, uart, SM_HAL_UART_MAX)

#define _impl(x)    ((sm_uart_impl_t*)(x))

static sm_uart_impl_t *find(UART_HandleTypeDef *h)
{
    for (size_t i = 0; i < SM_HAL_UART_MAX; i++) {
        if (uart_used[i] && uart_pool[i].m_uart == h) return &uart_pool[i];
    }
    return NULL;
}

/* Bắt đầu gửi đoạn kế tiếp nếu đang rảnh. Gọi được từ task và ISR. */
static void tx_kick(sm_uart_impl_t *p)
{
    const uint32_t pm = sm_hal_stm32_irq_save();
    if (p->m_tx_inflight == 0u) {
        const uint8_t *ptr;
        uint32_t n = sm_ringbuf_peek_contig(&p->m_tx, &ptr);
        if (n > 0xFFFFu) n = 0xFFFFu;
        if (n > 0u && HAL_UART_Transmit_IT(p->m_uart, (uint8_t *)ptr, (uint16_t)n) == HAL_OK) {
            p->m_tx_inflight = n;
        }
    }
    sm_hal_stm32_irq_restore(pm);
}

sm_hal_uart_t* sm_hal_uart_init(void* _uart_handle, uint32_t _baud,
                                uint8_t _stop_bit, uint8_t _data_bit)
{
    (void)_stop_bit;
    (void)_data_bit;          /* khung lấy theo cấu hình CubeMX */
    if (!_uart_handle) return NULL;
    sm_uart_impl_t *p = uart_alloc();
    if (!p) return NULL;
    p->m_uart = (UART_HandleTypeDef *)_uart_handle;
    sm_ringbuf_init(&p->m_tx, p->m_tx_mem, sizeof(p->m_tx_mem));
    sm_ringbuf_init(&p->m_rx, p->m_rx_mem, sizeof(p->m_rx_mem));
    if (_baud && p->m_uart->Init.BaudRate != _baud) {
        sm_hal_uart_set_baud_rate(p, _baud);
    }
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
    p->m_started = true;
    return (HAL_UART_Receive_IT(p->m_uart, &p->m_rx_byte, 1) == HAL_OK) ? SM_OK : SM_ERR;
}

int32_t sm_hal_uart_stop(sm_hal_uart_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_uart_impl_t *p = _impl(_this);
    p->m_started = false;
    HAL_UART_Abort_IT(p->m_uart);
    p->m_tx_inflight = 0;
    return SM_OK;
}

int32_t sm_hal_uart_write(sm_hal_uart_t* _this, const uint8_t* _data, uint32_t _len)
{
    if (!_this || !_data) return SM_ERR_PARAM;
    sm_uart_impl_t *p = _impl(_this);
    const uint32_t n = sm_ringbuf_write(&p->m_tx, _data, _len);
    tx_kick(p);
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
    if (!_this) return;
    sm_uart_impl_t *p = _impl(_this);
    sm_ringbuf_put(&p->m_rx, p->m_rx_byte);      /* đầy thì bỏ byte */
    if (p->m_rx_cb) p->m_rx_cb(p->m_rx_byte, p->m_rx_arg);
    if (p->m_started) HAL_UART_Receive_IT(p->m_uart, &p->m_rx_byte, 1);
}

void sm_hal_uart_tx_irq(sm_hal_uart_t* _this)
{
    if (!_this) return;
    sm_uart_impl_t *p = _impl(_this);
    sm_ringbuf_skip(&p->m_tx, p->m_tx_inflight);
    p->m_tx_inflight = 0;
    if (p->m_tx_cb) p->m_tx_cb(p->m_tx_arg);
    tx_kick(p);
}

int32_t sm_hal_uart_set_baud_rate(sm_hal_uart_t* _this, uint32_t _baud)
{
    if (!_this) return SM_ERR_PARAM;
    UART_HandleTypeDef *h = _impl(_this)->m_uart;
    h->Init.BaudRate = _baud;
    return (HAL_UART_Init(h) == HAL_OK) ? SM_OK : SM_ERR;
}

/* ---- dispatch từ callback HAL ---- */

void sm_hal_stm32_uart_rx_cplt(UART_HandleTypeDef *huart)
{
    sm_uart_impl_t *p = find(huart);
    if (p) sm_hal_uart_rx_irq(p);
}

void sm_hal_stm32_uart_tx_cplt(UART_HandleTypeDef *huart)
{
    sm_uart_impl_t *p = find(huart);
    if (p) sm_hal_uart_tx_irq(p);
}

/* Overrun/noise/framing: HAL huỷ nhận -> phải arm lại, nếu không RX
 * chết vĩnh viễn. Đoạn TX đang gửi cũng có thể bị huỷ. */
void sm_hal_stm32_uart_error(UART_HandleTypeDef *huart)
{
    sm_uart_impl_t *p = find(huart);
    if (!p || !p->m_started) return;
    if (huart->gState == HAL_UART_STATE_READY && p->m_tx_inflight) {
        p->m_tx_inflight = 0;               /* gửi lại đoạn đó */
        tx_kick(p);
    }
    if (huart->RxState == HAL_UART_STATE_READY) {
        HAL_UART_Receive_IT(huart, &p->m_rx_byte, 1);
    }
}
