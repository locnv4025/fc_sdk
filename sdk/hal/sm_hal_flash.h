/*
 * sm_hal_flash.h — flash nội lưu tham số (form giống ev-sdk).
 *
 * Địa chỉ là địa chỉ TUYỆT ĐỐI, phải nằm trong vùng cấp cho object lúc
 * init (mọi thao tác ngoài vùng trả SM_ERR_PARAM) — chặn việc xoá nhầm
 * vùng code.
 *
 * _instance tuỳ platform:
 *   STM32 : const sm_hal_flash_region_t* — vùng flash DÀNH RIÊNG (linker
 *           script phải chừa vùng này ra khỏi FLASH của code). Nên căn
 *           theo sector (F4) / page (G4).
 *   RA4M2 : flash_instance_t* (r_flash_hp, BGO tắt) — dùng DATA flash.
 *   ESP32 : chưa hỗ trợ (init trả NULL)
 *   host  : host_flash_t*
 *
 * CẢNH BÁO (STM32 F4/G4 single bank): erase/program làm CPU đứng (fetch
 * lệnh và vector ngắt từ flash bị treo) — erase sector 128 KB của F4 mất
 * cỡ giây. Chỉ ghi khi DISARM, và timeout watchdog phải dài hơn thời
 * gian erase.
 */
#ifndef SDK_HAL_SM_HAL_FLASH_H_
#define SDK_HAL_SM_HAL_FLASH_H_
#include "sm_types.h"

typedef void sm_hal_flash_t;

typedef struct {
    uint32_t start_addr;
    uint32_t size;
} sm_hal_flash_region_t;

sm_hal_flash_t* sm_hal_flash_init(void* _instance);
int32_t sm_hal_flash_deinit(sm_hal_flash_t* _this);

/* Vùng thực tế object được phép dùng. */
int32_t sm_hal_flash_get_region(sm_hal_flash_t* _this, sm_hal_flash_region_t* _region);

/* Đơn vị xoá (byte) tại _addr: F4 sector 16/64/128 KB, G4 page 2 KB,
 * RA4M2 data flash block 64 B. <0 nếu lỗi. */
int32_t sm_hal_flash_get_block_size(sm_hal_flash_t* _this, uint32_t _addr);
/* Đơn vị ghi tối thiểu (byte): _addr và _size của write phải là bội số.
 * F4: 1, G4: 8, RA4M2 data flash: 4. */
int32_t sm_hal_flash_get_write_size(sm_hal_flash_t* _this);

/* Xoá mọi block chạm vào [_addr, _addr + _size). */
int32_t sm_hal_flash_erase_block(sm_hal_flash_t* _this, uint32_t _addr, uint32_t _size);
int32_t sm_hal_flash_erase_page(sm_hal_flash_t* _this, uint32_t _addr, uint32_t _size);

/* Chỉ ghi (vùng đích phải đã xoá), đọc lại kiểm tra. */
int32_t sm_hal_flash_write(sm_hal_flash_t* _this, uint32_t _addr, const void* _data, uint32_t _size);
/* Xoá các block liên quan + ghi + kiểm tra (giống ev-sdk). Lưu ý: xoá
 * NGUYÊN block, dữ liệu khác trong block đó mất. */
int32_t sm_hal_flash_write_block(sm_hal_flash_t* _this, uint32_t _addr, const void* _data, uint32_t _size);
int32_t sm_hal_flash_write_page(sm_hal_flash_t* _this, uint32_t _addr, const void* _data, uint32_t _size);

int32_t sm_hal_flash_read(sm_hal_flash_t* _this, uint32_t _addr, void* _data, uint32_t _size);

#endif /* SDK_HAL_SM_HAL_FLASH_H_ */
