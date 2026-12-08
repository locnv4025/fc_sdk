/*
 * sm_hal_io.c — ESP32 GPIO. _handle bỏ qua, _pin = gpio_num_t.
 */
#include "sm_hal_io.h"
#include "sm_hal_esp32.h"
#include "driver/gpio.h"

typedef struct {
    gpio_num_t m_pin;
} sm_io_impl_t;

SM_POOL_DEFINE(sm_io_impl_t, io, SM_HAL_IO_MAX)

#define _impl(x)    ((sm_io_impl_t*)(x))

sm_hal_io_t* sm_hal_io_init(void* _handle, uint16_t _pin)
{
    (void)_handle;
    if (!GPIO_IS_VALID_GPIO(_pin)) return NULL;
    sm_io_impl_t *p = io_alloc();
    if (!p) return NULL;
    p->m_pin = (gpio_num_t)_pin;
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
    return gpio_get_level(_impl(_this)->m_pin);
}

int32_t sm_hal_io_write(sm_hal_io_t* _this, sm_hal_io_status_t _status)
{
    if (!_this) return SM_ERR_PARAM;
    return (gpio_set_level(_impl(_this)->m_pin, (_status == SM_HAL_IO_SET) ? 1 : 0) == ESP_OK)
           ? SM_OK : SM_ERR;
}

int32_t sm_hal_io_open(sm_hal_io_t* _this, sm_hal_io_mode_t _mode)
{
    if (!_this) return SM_ERR_PARAM;
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << _impl(_this)->m_pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    switch (_mode) {
    case SM_HAL_IO_INPUT_NOPULL:   break;
    case SM_HAL_IO_INPUT_PULLUP:   cfg.pull_up_en = GPIO_PULLUP_ENABLE; break;
    case SM_HAL_IO_INPUT_PULLDOWN: cfg.pull_down_en = GPIO_PULLDOWN_ENABLE; break;
    case SM_HAL_IO_OUTPUT_PP:      cfg.mode = GPIO_MODE_OUTPUT; break;
    case SM_HAL_IO_OUTPUT_OD:      cfg.mode = GPIO_MODE_OUTPUT_OD; break;
    default: return SM_ERR_PARAM;
    }
    return (gpio_config(&cfg) == ESP_OK) ? SM_OK : SM_ERR;
}

int32_t sm_hal_io_close(sm_hal_io_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    return (gpio_reset_pin(_impl(_this)->m_pin) == ESP_OK) ? SM_OK : SM_ERR;
}
