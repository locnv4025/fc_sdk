/*
 * sm_hal_dshot.c — RA4M2: CHƯA hỗ trợ DShot.
 *
 * Làm đúng cần GPT + DTC (nạp GTCCR buffer mỗi chu kỳ), cấu hình FSP
 * khá nhiều và chưa thử được trên board. Tạm thời init trả NULL; ứng
 * dụng dùng sm_hal_pwm cho ESC (fc_board_t.motor_dshot = NULL).
 */
#include "sm_hal_dshot.h"

sm_hal_dshot_t* sm_hal_dshot_init(void* _handle, uint32_t _cnt_clock_hz, uint32_t _bitrate)
{
    (void)_handle;
    (void)_cnt_clock_hz;
    (void)_bitrate;
    return NULL;
}

int32_t sm_hal_dshot_deinit(sm_hal_dshot_t* _this)
{
    (void)_this;
    return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_dshot_add_channel(sm_hal_dshot_t* _this, uint32_t _channel)
{
    (void)_this;
    (void)_channel;
    return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_dshot_start(sm_hal_dshot_t* _this)
{
    (void)_this;
    return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_dshot_stop(sm_hal_dshot_t* _this)
{
    (void)_this;
    return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_dshot_write(sm_hal_dshot_t* _this, const uint16_t* _frames, uint8_t _count)
{
    (void)_this;
    (void)_frames;
    (void)_count;
    return SM_ERR_UNSUPPORTED;
}

bool sm_hal_dshot_busy(sm_hal_dshot_t* _this)
{
    (void)_this;
    return false;
}
