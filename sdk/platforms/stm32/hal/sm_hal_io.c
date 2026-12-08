/*
 * sm_hal_io.c — STM32 GPIO. Clock của port phải được bật trước
 * (CubeMX bật cho mọi chân đã gán; chân tự thêm thì gọi
 * __HAL_RCC_GPIOx_CLK_ENABLE()).
 */
#include "sm_hal_io.h"
#include "sm_hal_stm32.h"

typedef struct {
    GPIO_TypeDef *m_gpio;
    uint16_t m_pin;
} sm_io_impl_t;

SM_POOL_DEFINE(sm_io_impl_t, io, SM_HAL_IO_MAX)

#define _impl(x)    ((sm_io_impl_t*)(x))

sm_hal_io_t* sm_hal_io_init(void* _handle, uint16_t _pin)
{
    if (!_handle) return NULL;
    sm_io_impl_t *p = io_alloc();
    if (!p) return NULL;
    p->m_gpio = (GPIO_TypeDef *)_handle;
    p->m_pin = _pin;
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
    return (HAL_GPIO_ReadPin(_impl(_this)->m_gpio, _impl(_this)->m_pin) == GPIO_PIN_SET) ? 1 : 0;
}

int32_t sm_hal_io_write(sm_hal_io_t* _this, sm_hal_io_status_t _status)
{
    if (!_this) return SM_ERR_PARAM;
    HAL_GPIO_WritePin(_impl(_this)->m_gpio, _impl(_this)->m_pin,
                      (_status == SM_HAL_IO_SET) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return SM_OK;
}

int32_t sm_hal_io_open(sm_hal_io_t* _this, sm_hal_io_mode_t _mode)
{
    if (!_this) return SM_ERR_PARAM;
    GPIO_InitTypeDef init = {0};
    init.Pin = _impl(_this)->m_pin;
    init.Speed = GPIO_SPEED_FREQ_LOW;
    switch (_mode) {
    case SM_HAL_IO_INPUT_NOPULL:   init.Mode = GPIO_MODE_INPUT;     init.Pull = GPIO_NOPULL;   break;
    case SM_HAL_IO_INPUT_PULLUP:   init.Mode = GPIO_MODE_INPUT;     init.Pull = GPIO_PULLUP;   break;
    case SM_HAL_IO_INPUT_PULLDOWN: init.Mode = GPIO_MODE_INPUT;     init.Pull = GPIO_PULLDOWN; break;
    case SM_HAL_IO_OUTPUT_PP:      init.Mode = GPIO_MODE_OUTPUT_PP; init.Pull = GPIO_NOPULL;
                                   init.Speed = GPIO_SPEED_FREQ_HIGH; break;
    case SM_HAL_IO_OUTPUT_OD:      init.Mode = GPIO_MODE_OUTPUT_OD; init.Pull = GPIO_NOPULL;
                                   init.Speed = GPIO_SPEED_FREQ_HIGH; break;
    default:
        return SM_ERR_PARAM;
    }
    HAL_GPIO_Init(_impl(_this)->m_gpio, &init);
    return SM_OK;
}

int32_t sm_hal_io_close(sm_hal_io_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    HAL_GPIO_DeInit(_impl(_this)->m_gpio, _impl(_this)->m_pin);
    return SM_OK;
}
