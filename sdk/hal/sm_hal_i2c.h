/*
 * sm_hal_i2c.h — I2C master theo THIẾT BỊ (giống form ev-sdk: init kèm
 * địa chỉ slave), giao dịch blocking có timeout.
 *
 * Mỗi object = một slave trên bus: bus handle + địa chỉ 7-bit. Nhiều
 * object dùng chung một bus được. Không tự khoá bus: mọi thiết bị trên
 * cùng bus phải được gọi từ MỘT task (hoặc người dùng tự giữ mutex).
 *
 * _channel tuỳ platform:
 *   STM32 : I2C_HandleTypeDef* (đã init bởi CubeMX)
 *   RA4M2 : i2c_master_instance_t* (r_iic_master hoặc r_sci_i2c)
 *   ESP32 : chưa hỗ trợ (init trả NULL)
 *   host  : host_i2c_bus_t*
 */
#ifndef SDK_HAL_SM_HAL_I2C_H_
#define SDK_HAL_SM_HAL_I2C_H_
#include "sm_types.h"
#include "sm_hal_io.h"

typedef void sm_hal_i2c_t;

/* _addr: địa chỉ 7-bit (0x08..0x77), KHÔNG dịch trái. */
sm_hal_i2c_t* sm_hal_i2c_init(void* _channel, uint8_t _addr);
int32_t sm_hal_i2c_deinit(sm_hal_i2c_t* _this);

/* Mở/đóng ngoại vi bên dưới. STM32: CubeMX đã init nên open chỉ kiểm
 * tra handle; RA4M2: p_api->open/close. */
int32_t sm_hal_i2c_open(sm_hal_i2c_t* _this);
int32_t sm_hal_i2c_close(sm_hal_i2c_t* _this);

int32_t sm_hal_i2c_set_addr(sm_hal_i2c_t* _this, uint8_t _addr);

/* Trả SM_OK, SM_ERR_NACK (slave không trả lời), SM_ERR_TIMEOUT,
 * SM_ERR_BUSY (bus kẹt — thử sm_hal_i2c_recover), SM_ERR. */
int32_t sm_hal_i2c_write(sm_hal_i2c_t* _this, const uint8_t* _data, uint32_t _len,
                         uint32_t _timeout_ms);
int32_t sm_hal_i2c_read(sm_hal_i2c_t* _this, uint8_t* _data, uint32_t _len,
                        uint32_t _timeout_ms);

/* Thanh ghi 8-bit: write = [reg, data...]; read = [reg] + repeated
 * START + đọc _len byte. Kiểu dùng của hầu hết cảm biến. */
int32_t sm_hal_i2c_write_reg(sm_hal_i2c_t* _this, uint8_t _reg, const uint8_t* _data,
                             uint32_t _len, uint32_t _timeout_ms);
int32_t sm_hal_i2c_read_reg(sm_hal_i2c_t* _this, uint8_t _reg, uint8_t* _data,
                            uint32_t _len, uint32_t _timeout_ms);

/* SM_OK nếu slave ACK địa chỉ. */
int32_t sm_hal_i2c_probe(sm_hal_i2c_t* _this, uint32_t _timeout_ms);

/* Gỡ bus kẹt (slave giữ SDA thấp khi MCU reset giữa giao dịch): tối đa
 * 9 xung SCL + STOP bằng GPIO rồi init lại ngoại vi. _scl/_sda là chân
 * của bus (sm_hal_io_init), có thể NULL nếu platform tự biết chân.
 * SM_ERR_UNSUPPORTED nếu platform không làm được. */
int32_t sm_hal_i2c_recover(sm_hal_i2c_t* _this, sm_hal_io_t* _scl, sm_hal_io_t* _sda);

#endif /* SDK_HAL_SM_HAL_I2C_H_ */
