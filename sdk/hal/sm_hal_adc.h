/*
 * sm_hal_adc.h — ADC đọc chậm (điện áp pin, nhiệt...).
 *
 * KHÁC loc_sdk: loc_sdk dùng ADC scan + DMA + trigger timer cho motor
 * control. Flight controller chỉ cần đọc vài kênh ở ~10 Hz nên API ở
 * đây là one-shot polling, gọn và chạy giống nhau trên mọi MCU.
 *
 * _adc_handle tuỳ platform:
 *   STM32 : ADC_HandleTypeDef* (single conversion, software trigger)
 *   ESP32 : (void*)(uintptr_t)adc_unit_t
 *   RA4M2 : adc_instance_t* (r_adc, single scan, software trigger)
 * _vref_mv: điện áp tham chiếu (STM32/RA4M2). ESP32 dùng calibration
 *   của chip, bỏ qua tham số này.
 */
#ifndef SDK_HAL_SM_HAL_ADC_H_
#define SDK_HAL_SM_HAL_ADC_H_
#include "sm_types.h"

typedef void sm_hal_adc_t;

sm_hal_adc_t* sm_hal_adc_init(void* _adc_handle, uint32_t _vref_mv);
int32_t sm_hal_adc_deinit(sm_hal_adc_t* _this);

/* _channel tuỳ platform: ADC_CHANNEL_x (STM32), adc_channel_t (ESP32),
 * ADC_CHANNEL_x (RA4M2). Trả về index >= 0. */
int32_t sm_hal_adc_add_channel(sm_hal_adc_t* _this, uint32_t _channel);
int32_t sm_hal_adc_start(sm_hal_adc_t* _this);

/* Đọc một mẫu, chặn tối đa vài chục µs. Trả mV tại chân hoặc <0. */
int32_t sm_hal_adc_read_mv(sm_hal_adc_t* _this, uint8_t _index);

#endif /* SDK_HAL_SM_HAL_ADC_H_ */
