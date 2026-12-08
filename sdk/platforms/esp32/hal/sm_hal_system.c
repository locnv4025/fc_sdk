/*
 * sm_hal_system.c — ESP32: esp_timer (64-bit µs, gọi được trong ISR).
 */
#include "sm_hal_system.h"
#include "sm_hal_esp32.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

int32_t sm_hal_system_init(void *_tick_handle)
{
    (void)_tick_handle;
    return SM_OK;
}

uint32_t sm_hal_system_get_us(void)
{
    return (uint32_t)esp_timer_get_time();
}

uint32_t sm_hal_system_get_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

void sm_hal_system_reset(void)
{
    esp_restart();
}

sm_hal_reset_cause_t sm_hal_system_get_reset_cause(void)
{
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON:   return SM_HAL_RESET_POWER_ON;
    case ESP_RST_EXT:       return SM_HAL_RESET_PIN;
    case ESP_RST_SW:        return SM_HAL_RESET_SOFTWARE;
    case ESP_RST_PANIC:     return SM_HAL_RESET_FAULT;
    case ESP_RST_INT_WDT:
    case ESP_RST_TASK_WDT:
    case ESP_RST_WDT:       return SM_HAL_RESET_WATCHDOG;
    case ESP_RST_DEEPSLEEP: return SM_HAL_RESET_LOW_POWER;
    case ESP_RST_BROWNOUT:  return SM_HAL_RESET_BROWNOUT;
    default:                return SM_HAL_RESET_UNKNOWN;
    }
}
