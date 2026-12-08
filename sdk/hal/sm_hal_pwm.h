/*
 * sm_hal_pwm.h — PWM nhiều kênh trên một timer.
 *
 * Giữ tên hàm của loc_sdk; sửa kiểu tham số thành sm_hal_pwm_t* (loc_sdk
 * dùng nhầm sm_hal_timer_t*), set_duty nhận INDEX kênh trả về từ
 * add_channel. Thêm set_pulse_us cho ESC.
 *
 * _pwm_handle tuỳ platform:
 *   STM32 : TIM_HandleTypeDef* (PWM mode 1, CubeMX đã cấu hình chân)
 *   ESP32 : sm_hal_pwm_esp32_cfg_t* (LEDC timer + speed mode)
 *   RA4M2 : timer_instance_t* (r_gpt, chế độ PWM)
 * _cnt_clock_hz: tần số đếm của timer SAU prescaler.
 *   STM32 : bắt buộc (ví dụ 1000000 khi PSC chia về 1 MHz)
 *   ESP32/RA4M2 : bỏ qua (truyền 0), platform tự tính
 */
#ifndef SDK_HAL_SM_HAL_PWM_H_
#define SDK_HAL_SM_HAL_PWM_H_
#include "sm_types.h"

typedef void sm_hal_pwm_t;

sm_hal_pwm_t* sm_hal_pwm_init(void* _pwm_handle, uint32_t _cnt_clock_hz,
                              float _max_duty, float _min_duty);
int32_t sm_hal_pwm_deinit(sm_hal_pwm_t* _this);

/* _channel tuỳ platform:
 *   STM32 : TIM_CHANNEL_1..4
 *   ESP32 : (ledc_channel << 8) | gpio_num
 *   RA4M2 : GPT_IO_PIN_GTIOCA / GPT_IO_PIN_GTIOCB
 * Trả về index (>=0) dùng cho set_duty/set_pulse_us, hoặc <0 nếu lỗi. */
int32_t sm_hal_pwm_add_channel(sm_hal_pwm_t* _this, uint32_t _channel);

int32_t sm_hal_pwm_start(sm_hal_pwm_t* _this);
int32_t sm_hal_pwm_stop(sm_hal_pwm_t* _this);

int32_t sm_hal_pwm_set_frequency(sm_hal_pwm_t* _this, uint32_t _frequency);
/* Chỉ timer advanced (STM32 TIM1/TIM8...). Khác -> SM_ERR_UNSUPPORTED. */
int32_t sm_hal_pwm_set_deadtime(sm_hal_pwm_t* _this, uint32_t _deadtime_ns);

/* duty 0..1, bị kẹp vào [min_duty, max_duty]. */
int32_t sm_hal_pwm_set_duty(sm_hal_pwm_t* _this, uint8_t _index, float _duty);
/* Độ rộng xung tuyệt đối (µs), KHÔNG kẹp theo min/max duty. */
int32_t sm_hal_pwm_set_pulse_us(sm_hal_pwm_t* _this, uint8_t _index, uint32_t _pulse_us);

#endif /* SDK_HAL_SM_HAL_PWM_H_ */
