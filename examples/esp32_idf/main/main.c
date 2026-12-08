/*
 * main.c — ví dụ fc_sdk trên ESP32-S3 / ESP32-C3 (ESP-IDF >= v5.1).
 *
 * Task FC ưu tiên cao, được gptimer đánh thức ở FC_LOOP_HZ. Trên S3 ghim
 * task vào core 1 để Wi-Fi/BLE ở core 0 không làm trễ vòng lặp.
 * Chân dưới đây là ví dụ — đổi theo board.
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "soc/soc_caps.h"

#include "sm_hal_esp32.h"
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

#define PIN_SPI_SCLK    12
#define PIN_SPI_MOSI    11
#define PIN_SPI_MISO    13
#define PIN_CS_IMU      10
#define PIN_CS_BARO     9
#define PIN_PPM         4
#define PIN_M1          5
#define PIN_M2          6
#define PIN_M3          7
#define PIN_M4          15
/* 1 = ESC chạy DShot600 qua RMT. Chỉ S3 đủ 4 kênh RMT TX (C3 có 2). */
#define USE_DSHOT       0
#define PIN_TLM_TX      17
#define PIN_TLM_RX      18
#define PIN_RC_TX       39      /* UART điều khiển (rc_link), nối chéo bộ điều khiển */
#define PIN_RC_RX       40
#define PIN_LED_G       2
#define PIN_LED_R       1
#define VBAT_ADC_CH     ADC_CHANNEL_7      /* tuỳ chip: xem bảng GPIO-ADC */

static const char *TAG = "fc";
static TaskHandle_t s_fc_task;
static fc_board_t s_board;

static sm_hal_spi_esp32_bus_t s_spi_bus = {
    .host = SPI2_HOST,
    .sclk_io = PIN_SPI_SCLK,
    .mosi_io = PIN_SPI_MOSI,
    .miso_io = PIN_SPI_MISO,
};

#if !USE_DSHOT
static sm_hal_pwm_esp32_cfg_t s_pwm_cfg = {
    .speed_mode = LEDC_LOW_SPEED_MODE,
    .timer = LEDC_TIMER_0,
    .resolution = LEDC_TIMER_14_BIT,
};
#endif

static void on_tick(void *arg)
{
    (void)arg;
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_fc_task, &woken);
    portYIELD_FROM_ISR(woken);
}

static void fc_task(void *arg)
{
    (void)arg;
    sm_hal_sys_init(NULL);

    sm_hal_io_t *cs_imu = sm_hal_io_init(NULL, PIN_CS_IMU);
    sm_hal_io_t *cs_baro = sm_hal_io_init(NULL, PIN_CS_BARO);
    s_board.imu_spi = sm_hal_spi_init(&s_spi_bus, cs_imu, SM_HAL_SPI_MODE_3, 1000000u);
    s_board.baro_spi = sm_hal_spi_init(&s_spi_bus, cs_baro, SM_HAL_SPI_MODE_3, 8000000u);

#if USE_DSHOT
    sm_hal_dshot_t *dshot = sm_hal_dshot_init(NULL, 0, SM_HAL_DSHOT_600);
    const uint32_t mpin[4] = { PIN_M1, PIN_M2, PIN_M3, PIN_M4 };
    for (int i = 0; i < 4; i++) {
        const int32_t idx = sm_hal_dshot_add_channel(dshot, mpin[i]);
        if (idx < 0) {
            ESP_LOGE(TAG, "khong du kenh RMT cho motor %d", i + 1);
            vTaskDelete(NULL);
        }
        s_board.motor_index[i] = (uint8_t)idx;
    }
    s_board.motor_dshot = dshot;
#else
    sm_hal_pwm_t *pwm = sm_hal_pwm_init(&s_pwm_cfg, 0, 1.0f, 0.0f);
    sm_hal_pwm_set_frequency(pwm, 250u);
    const uint32_t ch[4] = {
        SM_HAL_PWM_ESP32_CH(LEDC_CHANNEL_0, PIN_M1),
        SM_HAL_PWM_ESP32_CH(LEDC_CHANNEL_1, PIN_M2),
        SM_HAL_PWM_ESP32_CH(LEDC_CHANNEL_2, PIN_M3),
        SM_HAL_PWM_ESP32_CH(LEDC_CHANNEL_3, PIN_M4),
    };
    for (int i = 0; i < 4; i++) {
        s_board.motor_pwm[i] = pwm;
        s_board.motor_index[i] = (uint8_t)sm_hal_pwm_add_channel(pwm, ch[i]);
    }

#endif
    s_board.tlm_uart = sm_hal_uart_init((void *)(uintptr_t)UART_NUM_1, 115200u, 1, 8);
    sm_hal_uart_esp32_set_pins(s_board.tlm_uart, PIN_TLM_TX, PIN_TLM_RX);
#if SOC_UART_NUM > 2
    /* S3 có UART2: dành riêng cho rc_link */
    s_board.rc_uart = sm_hal_uart_init((void *)(uintptr_t)UART_NUM_2, 115200u, 1, 8);
    sm_hal_uart_esp32_set_pins(s_board.rc_uart, PIN_RC_TX, PIN_RC_RX);
#else
    /* C3 chỉ có UART0 (console) + UART1: rc_link đi chung với telemetry */
    s_board.rc_uart = s_board.tlm_uart;
#endif

    s_board.vbat_adc = sm_hal_adc_init((void *)(uintptr_t)ADC_UNIT_1, 0);
    if (s_board.vbat_adc) {
        s_board.vbat_index = (uint8_t)sm_hal_adc_add_channel(s_board.vbat_adc, VBAT_ADC_CH);
    }

    s_board.led_green = sm_hal_io_init(NULL, PIN_LED_G);
    s_board.led_red = sm_hal_io_init(NULL, PIN_LED_R);
    sm_hal_io_open(s_board.led_green, SM_HAL_IO_OUTPUT_PP);
    sm_hal_io_open(s_board.led_red, SM_HAL_IO_OUTPUT_PP);

    if (fc_init(&s_board) != SM_OK) {
        ESP_LOGE(TAG, "fc_init loi (IMU?) - motor giu o muc tat");
    }

    sm_hal_capture_t *ppm = sm_hal_capture_init(NULL, PIN_PPM, SM_HAL_CAPTURE_RISING);
    sm_hal_capture_set_callback(ppm, rc_ppm_on_edge, NULL);
    sm_hal_capture_start(ppm);

    sm_hal_timer_t *tick = sm_hal_timer_init(NULL, 0, 0);
    sm_hal_timer_set_frequency(tick, FC_LOOP_HZ);
    sm_hal_timer_set_callback(tick, on_tick, NULL);
    sm_hal_timer_start(tick);

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);    /* gộp tick trễ thành 1 */
        fc_step();
    }
}

void app_main(void)
{
#if CONFIG_FREERTOS_UNICORE
    xTaskCreate(fc_task, "fc", 6144, NULL, configMAX_PRIORITIES - 2, &s_fc_task);
#else
    xTaskCreatePinnedToCore(fc_task, "fc", 6144, NULL, configMAX_PRIORITIES - 2, &s_fc_task, 1);
#endif
}
