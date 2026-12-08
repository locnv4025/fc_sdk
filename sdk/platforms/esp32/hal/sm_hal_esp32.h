/*
 * sm_hal_esp32.h — phần riêng platform ESP32-S3 / ESP32-C3 (ESP-IDF).
 *
 * Giả định ESP-IDF >= v5.1 (driver/gptimer, esp_adc/adc_oneshot,
 * uart_get_tx_buffer_free_size). Kiểm tra lại nếu dùng bản khác.
 *
 * Khác biệt cần nhớ:
 *   - C3 không có MCPWM -> PWM dùng LEDC (có trên cả S3 và C3).
 *   - Input capture dùng GPIO ISR + esp_timer (jitter vài µs), không
 *     dùng MCPWM capture để chạy được trên C3.
 *   - S3 hai nhân: rc_ppm dùng seqlock không khoá nên an toàn khi ISR và
 *     task FC chạy ở hai nhân khác nhau.
 */
#ifndef SDK_PLATFORMS_ESP32_SM_HAL_ESP32_H_
#define SDK_PLATFORMS_ESP32_SM_HAL_ESP32_H_

#include "sm_types.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "sm_hal_uart.h"

#ifndef SM_HAL_IO_MAX
#define SM_HAL_IO_MAX       8
#endif
#ifndef SM_HAL_SPI_MAX
#define SM_HAL_SPI_MAX      4
#endif
#ifndef SM_HAL_UART_MAX
#define SM_HAL_UART_MAX     2
#endif
#ifndef SM_HAL_PWM_MAX
#define SM_HAL_PWM_MAX      2
#endif
#ifndef SM_HAL_DSHOT_MAX
#define SM_HAL_DSHOT_MAX    1
#endif
#ifndef SM_HAL_TIMER_MAX
#define SM_HAL_TIMER_MAX    2
#endif
#ifndef SM_HAL_CAPTURE_MAX
#define SM_HAL_CAPTURE_MAX  2
#endif
#ifndef SM_HAL_ADC_MAX
#define SM_HAL_ADC_MAX      1
#endif
#ifndef SM_HAL_UART_TX_SIZE
#define SM_HAL_UART_TX_SIZE 1024
#endif
#ifndef SM_HAL_UART_RX_SIZE
#define SM_HAL_UART_RX_SIZE 256
#endif

/* Bus SPI: truyền con trỏ struct này làm _bus_handle của sm_hal_spi_init.
 * SDK tự spi_bus_initialize ở thiết bị đầu tiên. */
typedef struct {
    spi_host_device_t host;     /* SPI2_HOST (S3 có thêm SPI3_HOST) */
    int sclk_io;
    int mosi_io;
    int miso_io;
    bool initialized;           /* SDK quản lý, khởi tạo = false */
} sm_hal_spi_esp32_bus_t;

/* PWM: truyền con trỏ struct này làm _pwm_handle của sm_hal_pwm_init. */
typedef struct {
    ledc_mode_t speed_mode;     /* S3/C3: LEDC_LOW_SPEED_MODE */
    ledc_timer_t timer;         /* LEDC_TIMER_0..3 */
    ledc_timer_bit_t resolution;/* ví dụ LEDC_TIMER_14_BIT */
} sm_hal_pwm_esp32_cfg_t;

/* Kênh PWM: (ledc_channel << 8) | gpio */
#define SM_HAL_PWM_ESP32_CH(ledc_ch, gpio)   ((((uint32_t)(ledc_ch)) << 8) | (uint32_t)(gpio))

/* UART: chọn chân trước sm_hal_uart_start. */
int32_t sm_hal_uart_esp32_set_pins(sm_hal_uart_t *_this, int tx_io, int rx_io);

#endif /* SDK_PLATFORMS_ESP32_SM_HAL_ESP32_H_ */
