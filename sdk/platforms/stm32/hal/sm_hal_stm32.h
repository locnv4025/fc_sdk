/*
 * sm_hal_stm32.h — phần riêng của platform STM32 (F4: F401/F405/F411,
 * G4: G431/G474...). Dùng STM32Cube HAL do CubeMX sinh ra.
 *
 * Platform include "main.h" của project CubeMX nên cùng một bộ file chạy
 * được cho cả họ F4 và G4 (main.h kéo đúng stm32xxxx_hal.h).
 *
 * Các callback HAL là hàm weak dùng chung toàn project, nên SDK KHÔNG tự
 * định nghĩa chúng. Thêm vào USER CODE của main.c (hoặc file bất kỳ):
 *
 *   void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
 *       sm_hal_stm32_tim_period_elapsed(htim);
 *       // ... nếu CubeMX dùng TIMx làm HAL timebase, giữ dòng HAL_IncTick
 *   }
 *   void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim) {
 *       sm_hal_stm32_tim_ic_capture(htim);
 *   }
 *   void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
 *       sm_hal_stm32_uart_rx_cplt(huart);
 *   }
 *   void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
 *       sm_hal_stm32_uart_tx_cplt(huart);
 *   }
 *   void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
 *       sm_hal_stm32_uart_error(huart);
 *   }
 */
#ifndef SDK_PLATFORMS_STM32_SM_HAL_STM32_H_
#define SDK_PLATFORMS_STM32_SM_HAL_STM32_H_

#include "main.h"
#include "sm_types.h"

/* Số object tối đa mỗi loại (pool tĩnh). */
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

/* Kích thước ring buffer UART (luỹ thừa của 2). */
#ifndef SM_HAL_UART_TX_SIZE
#define SM_HAL_UART_TX_SIZE 512
#endif
#ifndef SM_HAL_UART_RX_SIZE
#define SM_HAL_UART_RX_SIZE 256
#endif

/* Dispatch từ callback HAL tới object sm_hal tương ứng. */
void sm_hal_stm32_tim_period_elapsed(TIM_HandleTypeDef *htim);
void sm_hal_stm32_tim_ic_capture(TIM_HandleTypeDef *htim);
void sm_hal_stm32_uart_rx_cplt(UART_HandleTypeDef *huart);
void sm_hal_stm32_uart_tx_cplt(UART_HandleTypeDef *huart);
void sm_hal_stm32_uart_error(UART_HandleTypeDef *huart);

/* Critical section dùng nội bộ platform. */
static inline uint32_t sm_hal_stm32_irq_save(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void sm_hal_stm32_irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

#endif /* SDK_PLATFORMS_STM32_SM_HAL_STM32_H_ */
