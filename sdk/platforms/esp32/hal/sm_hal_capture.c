/*
 * sm_hal_capture.c — ESP32: bắt cạnh bằng GPIO ISR, đóng dấu thời gian
 * bằng esp_timer_get_time (gọi được trong ISR). _handle = NULL,
 * _channel = gpio_num_t. Jitter cỡ vài µs, đủ cho PPM (độ phân giải
 * kênh ~1 µs trên dải 1000 µs).
 */
#include "sm_hal_capture.h"
#include "sm_hal_esp32.h"
#include "driver/gpio.h"
#include "esp_timer.h"

typedef struct {
    gpio_num_t m_pin;
    sm_hal_capture_edge_t m_edge;
    sm_hal_capture_cb_fn_t m_cb;
    void *m_arg;
} sm_cap_impl_t;

SM_POOL_DEFINE(sm_cap_impl_t, cap, SM_HAL_CAPTURE_MAX)

#define _impl(x)    ((sm_cap_impl_t*)(x))

static void gpio_isr(void *ctx)
{
    sm_hal_capture_irq(ctx);
}

sm_hal_capture_t* sm_hal_capture_init(void* _handle, uint32_t _channel,
                                      sm_hal_capture_edge_t _edge)
{
    (void)_handle;
    if (!GPIO_IS_VALID_GPIO(_channel)) return NULL;
    sm_cap_impl_t *p = cap_alloc();
    if (!p) return NULL;
    p->m_pin = (gpio_num_t)_channel;
    p->m_edge = _edge;

    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << p->m_pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = (_edge == SM_HAL_CAPTURE_RISING)  ? GPIO_INTR_POSEDGE :
                     (_edge == SM_HAL_CAPTURE_FALLING) ? GPIO_INTR_NEGEDGE : GPIO_INTR_ANYEDGE,
    };
    if (gpio_config(&cfg) != ESP_OK) {
        cap_free(p);
        return NULL;
    }
    const esp_err_t e = gpio_install_isr_service(0);
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {      /* đã cài rồi thì bỏ qua */
        cap_free(p);
        return NULL;
    }
    return p;
}

int32_t sm_hal_capture_deinit(sm_hal_capture_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    sm_hal_capture_stop(_this);
    cap_free(_impl(_this));
    return SM_OK;
}

int32_t sm_hal_capture_set_callback(sm_hal_capture_t* _this,
                                    sm_hal_capture_cb_fn_t _cb, void* _arg)
{
    if (!_this) return SM_ERR_PARAM;
    _impl(_this)->m_cb = _cb;
    _impl(_this)->m_arg = _arg;
    return SM_OK;
}

int32_t sm_hal_capture_start(sm_hal_capture_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    return (gpio_isr_handler_add(_impl(_this)->m_pin, gpio_isr, _this) == ESP_OK) ? SM_OK : SM_ERR;
}

int32_t sm_hal_capture_stop(sm_hal_capture_t* _this)
{
    if (!_this) return SM_ERR_PARAM;
    gpio_isr_handler_remove(_impl(_this)->m_pin);
    return SM_OK;
}

void sm_hal_capture_irq(sm_hal_capture_t* _this)
{
    sm_cap_impl_t *p = _impl(_this);
    if (p && p->m_cb) {
        p->m_cb((uint32_t)esp_timer_get_time(), p->m_arg);
    }
}
