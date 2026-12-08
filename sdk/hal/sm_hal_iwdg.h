/*
 * sm_hal_iwdg.h — watchdog độc lập.
 *
 * Đã start thì KHÔNG dừng được (STM32 IWDG, RA4M2 IWDT/WDT). Chỉ refresh
 * từ một chỗ chứng minh hệ thống còn sống (cuối vòng điều khiển, sau khi
 * đã đọc IMU + xuất motor) — KHÔNG refresh trong ISR timer.
 * Sau reset do watchdog: sm_hal_system_get_reset_cause() trả
 * SM_HAL_RESET_WATCHDOG, motor phải ở OFF cho tới khi arm lại bằng tay.
 *
 * _handle tuỳ platform:
 *   STM32 : NULL (SDK ghi thẳng thanh ghi IWDG, không cần module HAL).
 *           Clock LSI lệch nhiều (F401: 17..47 kHz) nên timeout thực tế
 *           có thể ngắn hơn ~30%: chọn timeout >= 2 lần chu kỳ refresh.
 *           Tự đóng băng IWDG khi debugger dừng CPU.
 *   RA4M2 : wdt_instance_t* (r_iwdt / r_wdt); timeout theo cấu hình FSP
 *           (IWDT: option byte OFS0), _timeout_ms chỉ để kiểm tra.
 *   ESP32 : chưa hỗ trợ (init trả NULL)
 *   host  : NULL
 */
#ifndef SDK_HAL_SM_HAL_IWDG_H_
#define SDK_HAL_SM_HAL_IWDG_H_
#include "sm_types.h"

typedef void sm_hal_iwdg_t;

sm_hal_iwdg_t* sm_hal_iwdg_init(void* _handle, uint32_t _timeout_ms);
int32_t sm_hal_iwdg_start(sm_hal_iwdg_t* _this);
int32_t sm_hal_iwdg_refresh(sm_hal_iwdg_t* _this);
/* Timeout danh định sau khi làm tròn theo prescaler/reload (ms). */
uint32_t sm_hal_iwdg_get_timeout_ms(sm_hal_iwdg_t* _this);

#endif /* SDK_HAL_SM_HAL_IWDG_H_ */
