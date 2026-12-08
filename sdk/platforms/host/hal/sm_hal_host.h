/*
 * sm_hal_host.h — platform giả lập trên PC để chạy unit test.
 *
 * Thời gian do test điều khiển; SPI chuyển tiếp tới hàm mô phỏng thiết
 * bị; UART là 2 ring buffer test đọc/ghi được; PWM/ADC/IO lưu giá trị.
 */
#ifndef SDK_PLATFORMS_HOST_SM_HAL_HOST_H_
#define SDK_PLATFORMS_HOST_SM_HAL_HOST_H_
#include "sm_types.h"
#include "sm_hal_io.h"
#include "sm_hal_spi.h"
#include "sm_hal_uart.h"
#include "sm_hal_pwm.h"
#include "sm_hal_dshot.h"
#include "sm_hal_adc.h"

/* ---- thời gian ---- */
void     host_sys_set_us(uint32_t us);
void     host_sys_advance_us(uint32_t us);

/* ---- SPI: bus_handle truyền vào sm_hal_spi_init ---- */
typedef int32_t (*host_spi_xfer_fn)(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t len);
typedef struct {
    host_spi_xfer_fn xfer;
    void *ctx;
} host_spi_bus_t;

/* ---- UART: phía "đầu kia" của dây ---- */
uint32_t host_uart_inject_rx(sm_hal_uart_t *u, const uint8_t *data, uint32_t len);
uint32_t host_uart_take_tx(sm_hal_uart_t *u, uint8_t *data, uint32_t max_len);

/* ---- PWM / ADC / IO ---- */
uint32_t host_pwm_get_pulse_us(sm_hal_pwm_t *p, uint8_t index);
bool     host_pwm_running(sm_hal_pwm_t *p);
/* DShot: khung 16 bit cuối cùng của kênh index, số lần write thành công */
uint16_t host_dshot_get_frame(sm_hal_dshot_t *d, uint8_t index);
bool     host_dshot_running(sm_hal_dshot_t *d);
uint32_t host_dshot_writes(sm_hal_dshot_t *d);
void     host_adc_set_mv(sm_hal_adc_t *a, uint8_t index, int32_t mv);
int32_t  host_io_get(sm_hal_io_t *io);

#endif /* SDK_PLATFORMS_HOST_SM_HAL_HOST_H_ */
