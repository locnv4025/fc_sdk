/*
 * sm_hal_flash.c — ESP32: CHƯA HỖ TRỢ. Mọi hàm trả SM_ERR_UNSUPPORTED / NULL để
 * project ESP32 vẫn build được khi gộp sm_hal.h.
 */
#include "sm_hal_flash.h"

sm_hal_flash_t* sm_hal_flash_init(void* _instance)
{
    (void)_instance; return NULL;
}

int32_t sm_hal_flash_deinit(sm_hal_flash_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_flash_get_region(sm_hal_flash_t* _this, sm_hal_flash_region_t* _region)
{
    (void)_this; (void)_region; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_flash_get_block_size(sm_hal_flash_t* _this, uint32_t _addr)
{
    (void)_this; (void)_addr; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_flash_get_write_size(sm_hal_flash_t* _this)
{
    (void)_this; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_flash_erase_block(sm_hal_flash_t* _this, uint32_t _addr, uint32_t _size)
{
    (void)_this; (void)_addr; (void)_size; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_flash_erase_page(sm_hal_flash_t* _this, uint32_t _addr, uint32_t _size)
{
    (void)_this; (void)_addr; (void)_size; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_flash_write(sm_hal_flash_t* _this, uint32_t _addr, const void* _data, uint32_t _size)
{
    (void)_this; (void)_addr; (void)_data; (void)_size; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_flash_write_block(sm_hal_flash_t* _this, uint32_t _addr, const void* _data, uint32_t _size)
{
    (void)_this; (void)_addr; (void)_data; (void)_size; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_flash_write_page(sm_hal_flash_t* _this, uint32_t _addr, const void* _data, uint32_t _size)
{
    (void)_this; (void)_addr; (void)_data; (void)_size; return SM_ERR_UNSUPPORTED;
}

int32_t sm_hal_flash_read(sm_hal_flash_t* _this, uint32_t _addr, void* _data, uint32_t _size)
{
    (void)_this; (void)_addr; (void)_data; (void)_size; return SM_ERR_UNSUPPORTED;
}
