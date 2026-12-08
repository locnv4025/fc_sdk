/*
 * sm_hal_iwdg.c — ESP32: CHƯA HỖ TRỢ. Mọi hàm trả SM_ERR_UNSUPPORTED / NULL để
 * project ESP32 vẫn build được khi gộp sm_hal.h.
 */
#include "sm_hal_iwdg.h"

sm_hal_iwdg_t* sm_hal_iwdg_init(void* _handle, uint32_t _timeout_ms)
{
    (void)_handle; (void)_timeout_ms; return NULL;
}

int32_t sm_hal_iwdg_start(sm_hal_iwdg_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_iwdg_refresh(sm_hal_iwdg_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

uint32_t sm_hal_iwdg_get_timeout_ms(sm_hal_iwdg_t* _this)
{
    (void)_this; return 0u;
}
