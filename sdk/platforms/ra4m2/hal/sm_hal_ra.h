/*
 * sm_hal_ra.h — phần riêng platform Renesas RA4M2 (FSP).
 *
 * Mọi handle là instance FSP do FSP Configurator sinh ra (g_spi0, g_uart0,
 * g_timer0...). SDK tự gọi p_api->open() và callbackSet(), nên trong
 * Configurator chỉ cần khai báo instance; ô Callback đặt tên bất kỳ
 * (ví dụ NULL hoặc sm_unused_cb) vì SDK sẽ ghi đè bằng callbackSet.
 *
 * Giả định FSP >= 4.0 (có callbackSet cho r_spi, r_sci_uart, r_gpt).
 * Callback FSP chạy trong ISR.
 */
#ifndef SDK_PLATFORMS_RA4M2_SM_HAL_RA_H_
#define SDK_PLATFORMS_RA4M2_SM_HAL_RA_H_

#include "hal_data.h"
#include "sm_types.h"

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
#define SM_HAL_UART_TX_SIZE 512
#endif
#ifndef SM_HAL_UART_RX_SIZE
#define SM_HAL_UART_RX_SIZE 256
#endif

static inline uint32_t sm_hal_ra_irq_save(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void sm_hal_ra_irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/* Mở instance timer nếu chưa mở (nhiều module có thể dùng chung). */
int32_t sm_hal_ra_timer_open(timer_instance_t const *t);

#endif /* SDK_PLATFORMS_RA4M2_SM_HAL_RA_H_ */
