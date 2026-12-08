/*
 * sm_hal_i2c.c — ESP32: CHƯA HỖ TRỢ. Mọi hàm trả SM_ERR_UNSUPPORTED / NULL để
 * project ESP32 vẫn build được khi gộp sm_hal.h.
 */
#include "sm_hal_i2c.h"

sm_hal_i2c_t* sm_hal_i2c_init(void* _channel, uint8_t _addr)
{
    (void)_channel; (void)_addr; return NULL;
}

int32_t sm_hal_i2c_deinit(sm_hal_i2c_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_i2c_open(sm_hal_i2c_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_i2c_close(sm_hal_i2c_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_i2c_set_addr(sm_hal_i2c_t* _this, uint8_t _addr)
{
    (void)_this; (void)_addr; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_i2c_write(sm_hal_i2c_t* _this, const uint8_t* _data, uint32_t _len, uint32_t _timeout_ms)
{
    (void)_this; (void)_data; (void)_len; (void)_timeout_ms; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_i2c_read(sm_hal_i2c_t* _this, uint8_t* _data, uint32_t _len, uint32_t _timeout_ms)
{
    (void)_this; (void)_data; (void)_len; (void)_timeout_ms; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_i2c_write_reg(sm_hal_i2c_t* _this, uint8_t _reg, const uint8_t* _data, uint32_t _len, uint32_t _timeout_ms)
{
    (void)_this; (void)_reg; (void)_data; (void)_len; (void)_timeout_ms; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_i2c_read_reg(sm_hal_i2c_t* _this, uint8_t _reg, uint8_t* _data, uint32_t _len, uint32_t _timeout_ms)
{
    (void)_this; (void)_reg; (void)_data; (void)_len; (void)_timeout_ms; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_i2c_probe(sm_hal_i2c_t* _this, uint32_t _timeout_ms)
{
    (void)_this; (void)_timeout_ms; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_i2c_recover(sm_hal_i2c_t* _this, sm_hal_io_t* _scl, sm_hal_io_t* _sda)
{
    (void)_this; (void)_scl; (void)_sda; return SM_ERR_UNSUPPORTED;
}
