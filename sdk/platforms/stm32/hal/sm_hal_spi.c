/*
 * sm_hal_spi.c — STM32 SPI master, CS bằng GPIO.
 *
 * CubeMX: SPI Full-Duplex Master, 8 bit, MSB first, NSS = Software.
 * Mode và tốc độ do SDK ghi lại vào CR1 trước mỗi giao dịch, nên nhiều
 * thiết bị khác mode/tốc độ dùng chung một bus được.
 */
#include "sm_hal_spi.h"
#include "sm_hal_stm32.h"

typedef struct {
    SPI_HandleTypeDef *m_spi;
    sm_hal_io_t *m_cs;
    uint32_t m_cr1_bits;        /* CPOL | CPHA | BR */
    uint32_t m_hz;
} sm_spi_impl_t;

SM_POOL_DEFINE(sm_spi_impl_t, spi, SM_HAL_SPI_MAX)

#define _impl(x)    ((sm_spi_impl_t*)(x))

static uint32_t spi_pclk(const SPI_HandleTypeDef *h)
{
    const uintptr_t addr = (uintptr_t)h->Instance;
    if (addr >= APB2PERIPH_BASE && addr < AHB1PERIPH_BASE) {
        return HAL_RCC_GetPCLK2Freq();
    }
    return HAL_RCC_GetPCLK1Freq();
}

/* BR[2:0]: f = pclk / 2^(BR+1). Chọn tốc độ lớn nhất <= max_hz. */
static uint32_t spi_br_bits(const SPI_HandleTypeDef *h, uint32_t max_hz, uint32_t *actual_hz)
{
    const uint32_t pclk = spi_pclk(h);
    uint32_t br = 0;
    while (br < 7u && (pclk >> (br + 1u)) > max_hz) {
        br++;
    }
    if (actual_hz) {
        *actual_hz = pclk >> (br + 1u);
    }
    return (br << SPI_CR1_BR_Pos) & SPI_CR1_BR;
}

sm_hal_spi_t* sm_hal_spi_init(void* _bus_handle, sm_hal_io_t* _cs,
                              sm_hal_spi_mode_t _mode, uint32_t _max_hz)
{
    if (!_bus_handle || !_cs) return NULL;
    sm_spi_impl_t *p = spi_alloc();
    if (!p) return NULL;
    p->m_spi = (SPI_HandleTypeDef *)_bus_handle;
    p->m_cs = _cs;

    uint32_t mode_bits = 0;
    if (_mode == SM_HAL_SPI_MODE_2 || _mode == SM_HAL_SPI_MODE_3) mode_bits |= SPI_CR1_CPOL;
    if (_mode == SM_HAL_SPI_MODE_1 || _mode == SM_HAL_SPI_MODE_3) mode_bits |= SPI_CR1_CPHA;
    p->m_cr1_bits = mode_bits | spi_br_bits(p->m_spi, _max_hz, &p->m_hz);

    sm_hal_io_open(_cs, SM_HAL_IO_OUTPUT_PP);
    sm_hal_io_write(_cs, SM_HAL_IO_SET);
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
    sm_spi_impl_t *p = _impl(_this);
    p->m_cr1_bits = (p->m_cr1_bits & ~SPI_CR1_BR) | spi_br_bits(p->m_spi, _max_hz, &p->m_hz);
    return SM_OK;
}

int32_t sm_hal_spi_transfer(sm_hal_spi_t* _this, const uint8_t* _tx,
                            uint8_t* _rx, uint32_t _len, uint32_t _timeout_ms)
{
    if (!_this || !_tx || _len == 0u || _len > 0xFFFFu) return SM_ERR_PARAM;
    sm_spi_impl_t *p = _impl(_this);
    SPI_HandleTypeDef *h = p->m_spi;

    /* Áp mode + tốc độ của thiết bị này (SPE phải tắt khi đổi CR1). */
    const uint32_t mask = SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_BR;
    if ((h->Instance->CR1 & mask) != p->m_cr1_bits) {
        __HAL_SPI_DISABLE(h);
        MODIFY_REG(h->Instance->CR1, mask, p->m_cr1_bits);
        h->Init.CLKPolarity = (p->m_cr1_bits & SPI_CR1_CPOL) ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW;
        h->Init.CLKPhase = (p->m_cr1_bits & SPI_CR1_CPHA) ? SPI_PHASE_2EDGE : SPI_PHASE_1EDGE;
        h->Init.BaudRatePrescaler = p->m_cr1_bits & SPI_CR1_BR;
    }

    sm_hal_io_write(p->m_cs, SM_HAL_IO_RESET);
    HAL_StatusTypeDef st;
    if (_rx) {
        st = HAL_SPI_TransmitReceive(h, (uint8_t *)_tx, _rx, (uint16_t)_len, _timeout_ms);
    } else {
        st = HAL_SPI_Transmit(h, (uint8_t *)_tx, (uint16_t)_len, _timeout_ms);
    }
    sm_hal_io_write(p->m_cs, SM_HAL_IO_SET);

    if (st == HAL_OK) return SM_OK;
    if (st == HAL_TIMEOUT) return SM_ERR_TIMEOUT;
    if (st == HAL_BUSY) return SM_ERR_BUSY;
    return SM_ERR;
}
