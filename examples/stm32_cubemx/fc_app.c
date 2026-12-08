/*
 * fc_app.c — ví dụ tích hợp fc_sdk vào project STM32CubeMX (F401/F405/G431).
 *
 * Thêm file này vào Core/Src, rồi trong main.c:
 *   USER CODE BEGIN 2:      fc_app_init();
 *   USER CODE BEGIN WHILE:  while (1) { fc_app_loop(); }
 *   + 5 callback HAL trong sm_hal_stm32.h (USER CODE BEGIN 4)
 *
 * Cấu hình CubeMX tham khảo (đổi macro bên dưới theo board của bạn):
 *   TIM2  : PSC -> 1 MHz, ARR 0xFFFFFFFF, CH1 Input Capture (PPM, PA0),
 *           global interrupt. Dùng chung làm bộ đếm µs.
 *   TIM3  : PSC -> 1 MHz, ARR 3999 (250 Hz), CH1..CH4 PWM -> 4 ESC.
 *           DShot (APP_MOTOR_DSHOT 1): PSC = 0, thêm DMA TIM3_UP
 *           (Memory->Peripheral, Normal, Word/Word), xem
 *           sdk/platforms/stm32/hal/sm_hal_dshot.c.
 *   TIMx  : timer tick vòng lặp, global interrupt (F401: TIM4/TIM9,
 *           G431: TIM6). PSC -> 1 MHz, SDK đặt ARR theo FC_LOOP_HZ.
 *   SPI1  : Master, mode 3, NSS software. CS ICM-20602 và BMP388 là GPIO.
 *   USART1: 115200 8N1, global interrupt (telemetry BLE).
 *   USART2: 115200 8N1, global interrupt — UART điều khiển (rc_link) nối
 *           chéo với bộ điều khiển. Chọn bằng APP_RC_UART_MODE bên dưới.
 *   ADC1  : 1 kênh chia áp pin, software trigger, không DMA.
 *   Ưu tiên ngắt: TIM2 (PPM) cao hơn TIM tick; USART thấp nhất.
 */
#include "main.h"
#include "sm_hal_stm32.h"
#include "sm_hal_sys.h"
#include "sm_hal_io.h"
#include "sm_hal_spi.h"
#include "sm_hal_pwm.h"
#include "sm_hal_dshot.h"
#include "sm_hal_uart.h"
#include "sm_hal_adc.h"
#include "sm_hal_time.h"
#include "sm_hal_capture.h"
#include "fc.h"

/* ---- ánh xạ phần cứng: chỉnh theo board ---- */
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern SPI_HandleTypeDef hspi1;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern ADC_HandleTypeDef hadc1;

#define APP_TICK_HTIM       (&htim4)
#define APP_TICK_IRQ        TIM4_IRQn
#define APP_IMU_CS_PORT     GPIOA
#define APP_IMU_CS_PIN      GPIO_PIN_4
#define APP_BARO_CS_PORT    GPIOA
#define APP_BARO_CS_PIN     GPIO_PIN_3
#define APP_LED_G_PORT      GPIOB
#define APP_LED_G_PIN       GPIO_PIN_3
#define APP_LED_R_PORT      GPIOB
#define APP_LED_R_PIN       GPIO_PIN_4
#define APP_VBAT_CHANNEL    ADC_CHANNEL_8
#define APP_ESC_HZ          250u
/* 0 = không điều khiển qua UART, 1 = USART2 riêng, 2 = chung USART1 */
#define APP_RC_UART_MODE    1
/* 1 = ESC chạy DShot600 (BLHeli_S/Bluejay/AM32...), 0 = PWM APP_ESC_HZ */
#define APP_MOTOR_DSHOT     0
#define APP_DSHOT_CLK_HZ    84000000u   /* clock TIM3 khi PSC = 0 (F401/F405) */

static fc_board_t s_board;
static volatile uint32_t s_ticks;
static uint32_t s_done;

static void on_tick(void *arg)
{
    (void)arg;
    s_ticks++;
}

static void fail(void)
{
    /* Lỗi cấu hình phần cứng: dừng hẳn, motor chưa bao giờ được bật. */
    __disable_irq();
    while (1) {
    }
}

void fc_app_init(void)
{
    if (sm_hal_sys_init(&htim2) != SM_OK) fail();

    sm_hal_io_t *cs_imu = sm_hal_io_init(APP_IMU_CS_PORT, APP_IMU_CS_PIN);
    sm_hal_io_t *cs_baro = sm_hal_io_init(APP_BARO_CS_PORT, APP_BARO_CS_PIN);
    s_board.imu_spi = sm_hal_spi_init(&hspi1, cs_imu, SM_HAL_SPI_MODE_3, 1000000u);
    s_board.baro_spi = sm_hal_spi_init(&hspi1, cs_baro, SM_HAL_SPI_MODE_3, 8000000u);

    static const uint32_t ch[4] = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4 };
#if APP_MOTOR_DSHOT
    sm_hal_dshot_t *dshot = sm_hal_dshot_init(&htim3, APP_DSHOT_CLK_HZ, SM_HAL_DSHOT_600);
    if (!dshot) fail();
    for (int i = 0; i < 4; i++) {
        const int32_t idx = sm_hal_dshot_add_channel(dshot, ch[i]);
        if (idx < 0) fail();
        s_board.motor_index[i] = (uint8_t)idx;
    }
    s_board.motor_dshot = dshot;
#else
    sm_hal_pwm_t *pwm = sm_hal_pwm_init(&htim3, 1000000u, 1.0f, 0.0f);
    if (!pwm || sm_hal_pwm_set_frequency(pwm, APP_ESC_HZ) != SM_OK) fail();
    for (int i = 0; i < 4; i++) {
        const int32_t idx = sm_hal_pwm_add_channel(pwm, ch[i]);
        if (idx < 0) fail();
        s_board.motor_pwm[i] = pwm;
        s_board.motor_index[i] = (uint8_t)idx;
    }

#endif
    s_board.tlm_uart = sm_hal_uart_init(&huart1, 115200u, 1, 8);
#if APP_RC_UART_MODE == 1
    s_board.rc_uart = sm_hal_uart_init(&huart2, 115200u, 1, 8);
#elif APP_RC_UART_MODE == 2
    s_board.rc_uart = s_board.tlm_uart;                   /* chung 1 UART */
#endif

    s_board.vbat_adc = sm_hal_adc_init(&hadc1, 3300u);
    if (s_board.vbat_adc) {
        s_board.vbat_index = (uint8_t)sm_hal_adc_add_channel(s_board.vbat_adc, APP_VBAT_CHANNEL);
        sm_hal_adc_start(s_board.vbat_adc);
    }

    s_board.led_green = sm_hal_io_init(APP_LED_G_PORT, APP_LED_G_PIN);
    s_board.led_red = sm_hal_io_init(APP_LED_R_PORT, APP_LED_R_PIN);
    sm_hal_io_open(s_board.led_green, SM_HAL_IO_OUTPUT_PP);
    sm_hal_io_open(s_board.led_red, SM_HAL_IO_OUTPUT_PP);

    /* fc_init đưa motor về mức tắt (1000 µs / DShot 0) rồi mới bật output. IMU lỗi -> FAULT,
     * vẫn chạy loop để nháy LED và giữ motor tắt. */
    fc_init(&s_board);

    sm_hal_capture_t *ppm = sm_hal_capture_init(&htim2, TIM_CHANNEL_1, SM_HAL_CAPTURE_RISING);
    if (!ppm) fail();
    sm_hal_capture_set_callback(ppm, rc_ppm_on_edge, NULL);
    sm_hal_capture_start(ppm);

    sm_hal_timer_t *tick = sm_hal_timer_init(APP_TICK_HTIM, APP_TICK_IRQ, 2);
    if (!tick) fail();
    sm_hal_timer_set_cnt_clock(tick, 1000000u);
    sm_hal_timer_set_frequency(tick, FC_LOOP_HZ);
    sm_hal_timer_set_callback(tick, on_tick, NULL);
    sm_hal_timer_start(tick);
}

void fc_app_loop(void)
{
    /* Chạy 1 lần fc_step cho mỗi tick. Nếu trễ nhiều tick (debugger
     * dừng...), bỏ tick cũ thay vì chạy dồn. */
    const uint32_t t = s_ticks;
    if (t != s_done) {
        s_done = t;
        fc_step();
    }
}
