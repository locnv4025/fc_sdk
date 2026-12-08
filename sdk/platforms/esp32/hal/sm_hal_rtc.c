/*
 * sm_hal_rtc.c — ESP32: CHƯA HỖ TRỢ. Mọi hàm trả SM_ERR_UNSUPPORTED / NULL để
 * project ESP32 vẫn build được khi gộp sm_hal.h.
 */
#include "sm_hal_rtc.h"

sm_hal_rtc_t* sm_hal_rtc_init(void* _handle)
{
    (void)_handle; return NULL;
}

int32_t sm_hal_rtc_deinit(sm_hal_rtc_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_rtc_open(sm_hal_rtc_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_rtc_close(sm_hal_rtc_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_rtc_set_time(sm_hal_rtc_t* _this, const sm_time_t* _time)
{
    (void)_this; (void)_time; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_rtc_get_time(sm_hal_rtc_t* _this, sm_time_t* _time)
{
    (void)_this; (void)_time; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_rtc_set_alarm(sm_hal_rtc_t* _this, sm_hal_rtc_alarm_mask_t _mask, const sm_time_t* _time, sm_hal_rtc_alarm_cb_fn_t _cb, void* _arg)
{
    (void)_this; (void)_mask; (void)_time; (void)_cb; (void)_arg; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_rtc_cancel_alarm(sm_hal_rtc_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_rtc_irq_cb(sm_hal_rtc_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}
