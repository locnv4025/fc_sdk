/*
 * sm_hal_delay.c — ESP32: delay chặn.
 */
#include "sm_hal_delay.h"
#include "sm_hal_esp32.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sm_hal_system.h"

void sm_hal_delay_ms(uint32_t _ms)
{
    const TickType_t ticks = pdMS_TO_TICKS(_ms);
    if (ticks > 0) {
        vTaskDelay(ticks);
    } else {
        esp_rom_delay_us(_ms * 1000u);
    }
}

void sm_hal_delay_us(uint32_t _us)
{
    esp_rom_delay_us(_us);
}
