/*
 * sm_hal_dshot.h — phát khung DShot (16 bit) ra nhiều kênh ESC.
 *
 * HAL chỉ serial hoá bit lên dây. Đóng gói giá trị 11 bit + bit
 * telemetry + CRC nằm ở drivers/esc_dshot (không phụ thuộc MCU).
 *
 * Mã hoá bit (mọi platform): chu kỳ bit T = 1 / _bitrate,
 *   bit 1 -> mức cao 75 % T, bit 0 -> mức cao 37.5 % T, MSB trước.
 * Sau khung, đường tín hiệu giữ mức thấp tới khung kế tiếp.
 *
 * _handle tuỳ platform:
 *   STM32 : TIM_HandleTypeDef*. CubeMX: CHx = PWM Generation, PSC sao
 *           cho _cnt_clock_hz >= 20 * _bitrate (khuyên PSC = 0), DMA
 *           request TIMx_UP: Memory To Peripheral, Normal, tăng địa chỉ
 *           memory, Word/Word, bật ngắt DMA (NVIC). Xem
 *           platforms/stm32/hal/sm_hal_dshot.c.
 *   ESP32 : NULL (mỗi kênh một kênh RMT TX). S3: tối đa 4 kênh,
 *           C3: tối đa 2 kênh (giới hạn RMT TX của chip).
 *   RA4M2 : chưa hỗ trợ, init trả NULL -> dùng sm_hal_pwm.
 *   host  : NULL (lưu khung cho unit test).
 * _cnt_clock_hz: tần số đếm của timer SAU prescaler (STM32). Platform
 *   khác bỏ qua (truyền 0).
 * _bitrate: 150000 / 300000 / 600000 (DShot150/300/600).
 */
#ifndef SDK_HAL_SM_HAL_DSHOT_H_
#define SDK_HAL_SM_HAL_DSHOT_H_
#include "sm_types.h"

#define SM_HAL_DSHOT_150        150000u
#define SM_HAL_DSHOT_300        300000u
#define SM_HAL_DSHOT_600        600000u

#define SM_HAL_DSHOT_CH_MAX     4u

typedef void sm_hal_dshot_t;

sm_hal_dshot_t* sm_hal_dshot_init(void* _handle, uint32_t _cnt_clock_hz, uint32_t _bitrate);
int32_t sm_hal_dshot_deinit(sm_hal_dshot_t* _this);

/* _channel tuỳ platform:
 *   STM32 : TIM_CHANNEL_1..4 (các kênh nằm giữa kênh thấp nhất và cao
 *           nhất đã add sẽ bị ghi CCR = 0, không dùng chúng việc khác)
 *   ESP32 : số GPIO
 * Trả về index (>=0) theo thứ tự add, hoặc <0 nếu lỗi. */
int32_t sm_hal_dshot_add_channel(sm_hal_dshot_t* _this, uint32_t _channel);

/* start: bật output, đường tín hiệu ở mức thấp. Gọi sau khi add đủ kênh. */
int32_t sm_hal_dshot_start(sm_hal_dshot_t* _this);
int32_t sm_hal_dshot_stop(sm_hal_dshot_t* _this);

/* Phát 1 khung cho mọi kênh cùng lúc. _frames[index] = khung 16 bit đã
 * có CRC, _count = số kênh đã add.
 * Trả SM_ERR_BUSY nếu khung trước chưa phát xong (bỏ qua chu kỳ này). */
int32_t sm_hal_dshot_write(sm_hal_dshot_t* _this, const uint16_t* _frames, uint8_t _count);

bool sm_hal_dshot_busy(sm_hal_dshot_t* _this);

#endif /* SDK_HAL_SM_HAL_DSHOT_H_ */
