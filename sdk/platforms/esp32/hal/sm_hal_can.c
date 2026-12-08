/*
 * sm_hal_can.c — ESP32: CHƯA HỖ TRỢ. Mọi hàm trả SM_ERR_UNSUPPORTED / NULL để
 * project ESP32 vẫn build được khi gộp sm_hal.h.
 */
#include "sm_hal_can.h"

sm_hal_can_t* sm_hal_can_init(void* _channel, uint32_t _bitrate)
{
    (void)_channel; (void)_bitrate; return NULL;
}

int32_t sm_hal_can_deinit(sm_hal_can_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_set_bit_rate(sm_hal_can_t* _this, uint32_t _bitrate)
{
    (void)_this; (void)_bitrate; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_set_filter(sm_hal_can_t* _this, uint32_t _id, uint32_t _mask, bool _ext)
{
    (void)_this; (void)_id; (void)_mask; (void)_ext; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_set_rx_cb(sm_hal_can_t* _this, sm_hal_can_rx_cb_fn_t _cb, void* _arg)
{
    (void)_this; (void)_cb; (void)_arg; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_set_tx_cb(sm_hal_can_t* _this, sm_hal_can_tx_cb_fn_t _cb, void* _arg)
{
    (void)_this; (void)_cb; (void)_arg; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_open(sm_hal_can_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_close(sm_hal_can_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_write(sm_hal_can_t* _this, const sm_hal_can_msg_t* _msg)
{
    (void)_this; (void)_msg; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_read(sm_hal_can_t* _this, sm_hal_can_msg_t* _msg)
{
    (void)_this; (void)_msg; return SM_ERR_UNSUPPORTED;
}

sm_hal_can_state_t sm_hal_can_get_state(sm_hal_can_t* _this)
{
    (void)_this; return SM_HAL_CAN_STATE_STOPPED;
}

int32_t sm_hal_can_recover(sm_hal_can_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_rx_irq(sm_hal_can_t* _this, const sm_hal_can_msg_t* _msg)
{
    (void)_this; (void)_msg; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_can_tx_irq(sm_hal_can_t* _this, const sm_hal_can_msg_t* _msg)
{
    (void)_this; (void)_msg; return SM_ERR_UNSUPPORTED;
}
