/*
 * sm_hal_rtc.h — đồng hồ thời gian thực + báo thức (form giống ev-sdk).
 *
 * Thời gian dạng lịch, năm đầy đủ (2000..2099). Đổi sang/từ Unix time
 * bằng sm_time_utils.h.
 *
 * _handle tuỳ platform:
 *   STM32 : RTC_HandleTypeDef* (CubeMX: bật RTC, clock LSE nếu có). Cần
 *           HAL_RTC_MODULE_ENABLED, nếu không init trả NULL.
 *   RA4M2 : rtc_instance_t* (r_rtc)
 *   ESP32 : chưa hỗ trợ (init trả NULL)
 *   host  : NULL
 */
#ifndef SDK_HAL_SM_HAL_RTC_H_
#define SDK_HAL_SM_HAL_RTC_H_
#include "sm_types.h"
#include "sm_time_utils.h"

typedef void sm_hal_rtc_t;

/* Mức khớp báo thức (giống SM_ALARM_* của ev-sdk): mức N khớp mọi
 * trường từ giây tới trường N. Ví dụ SM_HAL_RTC_ALARM_MIN_MATCH = báo
 * mỗi giờ tại phút:giây đã đặt. STM32 không so được tháng/năm. */
typedef enum {
    SM_HAL_RTC_ALARM_SEC_MATCH = 0,
    SM_HAL_RTC_ALARM_MIN_MATCH,
    SM_HAL_RTC_ALARM_HOUR_MATCH,
    SM_HAL_RTC_ALARM_DAY_MATCH,
    SM_HAL_RTC_ALARM_MON_MATCH,
    SM_HAL_RTC_ALARM_YEAR_MATCH
} sm_hal_rtc_alarm_mask_t;

/* Chạy trong ISR. */
typedef void (*sm_hal_rtc_alarm_cb_fn_t)(void* _arg);

sm_hal_rtc_t* sm_hal_rtc_init(void* _handle);
int32_t sm_hal_rtc_deinit(sm_hal_rtc_t* _this);
int32_t sm_hal_rtc_open(sm_hal_rtc_t* _this);
int32_t sm_hal_rtc_close(sm_hal_rtc_t* _this);

int32_t sm_hal_rtc_set_time(sm_hal_rtc_t* _this, const sm_time_t* _time);
int32_t sm_hal_rtc_get_time(sm_hal_rtc_t* _this, sm_time_t* _time);

int32_t sm_hal_rtc_set_alarm(sm_hal_rtc_t* _this, sm_hal_rtc_alarm_mask_t _mask,
                             const sm_time_t* _time, sm_hal_rtc_alarm_cb_fn_t _cb, void* _arg);
int32_t sm_hal_rtc_cancel_alarm(sm_hal_rtc_t* _this);

/* Platform gọi từ ngắt báo thức. */
int32_t sm_hal_rtc_irq_cb(sm_hal_rtc_t* _this);

#endif /* SDK_HAL_SM_HAL_RTC_H_ */
