/*
 * hal_entry.c — ví dụ fc_sdk trên RA4M2 (FSP, bare-metal).
 *
 * Instance trong FSP Configurator (tên ví dụ, đổi theo project):
 *   g_timer_us   : GPT32 (ch0), Periodic, period tối đa — bộ đếm µs
 *   g_timer_ppm  : GPT32 (ch1), Periodic, period tối đa, Capture A =
 *                  GTIOC1A rising, interrupt capture A
 *   g_timer_esc0 : GPT (ch4), PWM 250 Hz, GTIOC4A = M1, GTIOC4B = M2
 *   g_timer_esc1 : GPT (ch5), PWM 250 Hz, GTIOC5A = M3, GTIOC5B = M4
 *   g_timer_tick : AGT hoặc GPT, Periodic, interrupt overflow
 *   g_spi0       : r_spi Master, 8 bit, SSL không dùng
 *   g_uart0      : r_sci_uart 115200 8N1 (telemetry)
 *   g_uart1      : r_sci_uart 115200 8N1 (rc_link, nối chéo bộ điều khiển;
 *                  không có thì đặt USE_RC_UART 0 -> dùng chung g_uart0)
 *   g_adc0       : r_adc single scan, software trigger
 * Chân CS/LED dưới đây là ví dụ.
 */
#include "hal_data.h"
#include "sm_hal_ra.h"
#include "sm_hal_sys.h"
#include "sm_hal_io.h"
#include "sm_hal_spi.h"
#include "sm_hal_pwm.h"
#include "sm_hal_uart.h"
#include "sm_hal_adc.h"
#include "sm_hal_time.h"
#include "sm_hal_capture.h"
#include "fc.h"

#define PIN_CS_IMU      BSP_IO_PORT_01_PIN_03
#define PIN_CS_BARO     BSP_IO_PORT_01_PIN_04
#define PIN_LED_G       BSP_IO_PORT_04_PIN_00
#define PIN_LED_R       BSP_IO_PORT_04_PIN_01
#define VBAT_CHANNEL    ADC_CHANNEL_0
#define USE_RC_UART     1

static fc_board_t s_board;
static volatile uint32_t s_ticks;

static void on_tick(void *arg)
{
    (void)arg;
    s_ticks++;
}

void hal_entry(void)
{
    sm_hal_sys_init((void *)&g_timer_us);

    sm_hal_io_t *cs_imu = sm_hal_io_init(NULL, PIN_CS_IMU);
    sm_hal_io_t *cs_baro = sm_hal_io_init(NULL, PIN_CS_BARO);
    s_board.imu_spi = sm_hal_spi_init((void *)&g_spi0, cs_imu, SM_HAL_SPI_MODE_3, 1000000u);
    s_board.baro_spi = sm_hal_spi_init((void *)&g_spi0, cs_baro, SM_HAL_SPI_MODE_3, 8000000u);

    sm_hal_pwm_t *esc0 = sm_hal_pwm_init((void *)&g_timer_esc0, 0, 1.0f, 0.0f);
    sm_hal_pwm_t *esc1 = sm_hal_pwm_init((void *)&g_timer_esc1, 0, 1.0f, 0.0f);
    sm_hal_pwm_set_frequency(esc0, 250u);
    sm_hal_pwm_set_frequency(esc1, 250u);
    s_board.motor_pwm[0] = esc0;
    s_board.motor_index[0] = (uint8_t)sm_hal_pwm_add_channel(esc0, GPT_IO_PIN_GTIOCA);
    s_board.motor_pwm[1] = esc0;
    s_board.motor_index[1] = (uint8_t)sm_hal_pwm_add_channel(esc0, GPT_IO_PIN_GTIOCB);
    s_board.motor_pwm[2] = esc1;
    s_board.motor_index[2] = (uint8_t)sm_hal_pwm_add_channel(esc1, GPT_IO_PIN_GTIOCA);
    s_board.motor_pwm[3] = esc1;
    s_board.motor_index[3] = (uint8_t)sm_hal_pwm_add_channel(esc1, GPT_IO_PIN_GTIOCB);

    s_board.tlm_uart = sm_hal_uart_init((void *)&g_uart0, 115200u, 1, 8);
#if USE_RC_UART
    s_board.rc_uart = sm_hal_uart_init((void *)&g_uart1, 115200u, 1, 8);
#else
    s_board.rc_uart = s_board.tlm_uart;
#endif

    s_board.vbat_adc = sm_hal_adc_init((void *)&g_adc0, 3300u);
    if (s_board.vbat_adc) {
        s_board.vbat_index = (uint8_t)sm_hal_adc_add_channel(s_board.vbat_adc, VBAT_CHANNEL);
        sm_hal_adc_start(s_board.vbat_adc);
    }

    s_board.led_green = sm_hal_io_init(NULL, PIN_LED_G);
    s_board.led_red = sm_hal_io_init(NULL, PIN_LED_R);
    sm_hal_io_open(s_board.led_green, SM_HAL_IO_OUTPUT_PP);
    sm_hal_io_open(s_board.led_red, SM_HAL_IO_OUTPUT_PP);

    fc_init(&s_board);

    sm_hal_capture_t *ppm = sm_hal_capture_init((void *)&g_timer_ppm, 0, SM_HAL_CAPTURE_RISING);
    sm_hal_capture_set_callback(ppm, rc_ppm_on_edge, NULL);
    sm_hal_capture_start(ppm);

    sm_hal_timer_t *tick = sm_hal_timer_init((void *)&g_timer_tick, 0, 0);
    sm_hal_timer_set_frequency(tick, FC_LOOP_HZ);
    sm_hal_timer_set_callback(tick, on_tick, NULL);
    sm_hal_timer_start(tick);

    uint32_t done = 0;
    while (1) {
        const uint32_t t = s_ticks;
        if (t != done) {
            done = t;
            fc_step();
        } else {
            __WFI();
        }
    }
}
