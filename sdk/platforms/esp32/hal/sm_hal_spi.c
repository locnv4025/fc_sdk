/*
 * sm_hal_spi.c — ESP32 SPI master (spi_master driver, polling).
 *
 * Mỗi object = một spi_device trên bus. CS điều khiển bằng sm_hal_io
 * (spics_io_num = -1) để giữ cùng ngữ nghĩa với platform khác.
 * Không dùng DMA: gói <= 64 byte, polling nhanh hơn ngắt cho gói ngắn.
 */
#include "sm_hal_spi.h"
#include "sm_hal_esp32.h"

typedef struct {
    sm_hal_spi_esp32_bus_t *m_bus;
    spi_device_handle_t m_dev;
    sm_hal_io_t *m_cs;
    uint8_t m_mode;
    uint32_t m_hz;
} sm_spi_impl_t;

SM_POOL_DEFINE(sm_spi_impl_t, spi, SM_HAL_SPI_MAX)

#define _impl(x)    ((sm_spi_impl_t*)(x))

static int32_t add_device(sm_spi_impl_t *p)
{
    spi_device_interface_config_t dev = {
        .mode = p->m_mode,
        .clock_speed_hz = (int)p->m_hz,
        .spics_io_num = -1,
        .queue_size = 1,
    };
    return (spi_bus_add_device(p->m_bus->host, &dev, &p->m_dev) == ESP_OK) ? SM_OK : SM_ERR;
}

sm_hal_spi_t* sm_hal_spi_init(void* _bus_handle, sm_hal_io_t* _cs,
                              sm_hal_spi_mode_t _mode, uint32_t _max_hz)
{
    if (!_bus_handle || !_cs) return NULL;
    sm_hal_spi_esp32_bus_t *bus = (sm_hal_spi_esp32_bus_t *)_bus_handle;

    if (!bus->initialized) {
        spi_bus_config_t cfg = {
            .mosi_io_num = bus->mosi_io,
            .miso_io_num = bus->miso_io,
            .sclk_io_num = bus->sclk_io,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
            .max_transfer_sz = 64,
        };
        if (spi_bus_initialize(bus->host, &cfg, SPI_DMA_DISABLED) != ESP_OK) return NULL;
        bus->initialized = true;
    }

    sm_spi_impl_t *p = spi_alloc();
    if (!p) return NULL;
    p->m_bus = bus;
    p->m_cs = _cs;
    p->m_mode = (uint8_t)_mode;
    p->m_hz = _max_hz;
    if (add_device(p) != SM_OK) {
        spi_free(p);
        return NULL;
    }
    sm_hal_io_open(_cs, SM_HAL_IO_OUTPUT_PP);
    sm_hal_io_write(_cs, SM_HAL_IO_SET);
    return p;
}

int32_t sm_hal_spi_deinit(sm_hal_spi_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    spi_bus_remove_device(_impl(_this)->m_dev);
    spi_free(_impl(_this));
    return SM_OK;
}

/* spi_master gắn tốc độ vào device: đổi tốc độ = gỡ rồi thêm lại.
 * Chỉ nên gọi lúc init (ICM-20602 đổi 1 MHz -> 8 MHz một lần). */
int32_t sm_hal_spi_set_speed(sm_hal_spi_t* _this, uint32_t _max_hz)
{
    if (!_this) return SM_ERR_PARAM;
    sm_spi_impl_t *p = _impl(_this);
    if (p->m_hz == _max_hz) return SM_OK;
    if (spi_bus_remove_device(p->m_dev) != ESP_OK) return SM_ERR;
    p->m_hz = _max_hz;
    return add_device(p);
}

int32_t sm_hal_spi_transfer(sm_hal_spi_t* _this, const uint8_t* _tx,
                            uint8_t* _rx, uint32_t _len, uint32_t _timeout_ms)
{
    (void)_timeout_ms;              /* polling_transmit không có timeout */
    if (!_this || !_tx || _len == 0u || _len > 64u) return SM_ERR_PARAM;
    sm_spi_impl_t *p = _impl(_this);
    spi_transaction_t t = {
        .length = _len * 8u,
        .tx_buffer = _tx,
        .rx_buffer = _rx,
    };
    sm_hal_io_write(p->m_cs, SM_HAL_IO_RESET);
    const esp_err_t err = spi_device_polling_transmit(p->m_dev, &t);
    sm_hal_io_write(p->m_cs, SM_HAL_IO_SET);
    return (err == ESP_OK) ? SM_OK : SM_ERR;
}
