/*
 * sm_hal_sys.c — ESP32: esp_timer (64-bit µs, gọi được trong ISR).
 */
#include "sm_hal_sys.h"
#include "sm_hal_esp32.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

int32_t sm_hal_sys_init(void *_tick_handle)
{
    (void)_tick_handle;
    return SM_OK;
}

uint32_t sm_hal_sys_get_us(void)
{
    return (uint32_t)esp_timer_get_time();
}

uint32_t sm_hal_sys_get_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void sm_hal_sys_delay_ms(uint32_t _ms)
{
    const TickType_t ticks = pdMS_TO_TICKS(_ms);
    if (ticks > 0) {
        vTaskDelay(ticks);
    } else {
        esp_rom_delay_us(_ms * 1000u);
    }
}

void sm_hal_sys_delay_us(uint32_t _us)
{
    esp_rom_delay_us(_us);
}
