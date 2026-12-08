/*
 * main.c — ví dụ BỘ ĐIỀU KHIỂN gửi lệnh cho FC qua UART (rc_link).
 * Chạy trên ESP32-C3 / ESP32-S3 (ESP-IDF >= v5.1); đổi platform bằng
 * cách dùng sm_hal của MCU khác, code rc_ctrl giữ nguyên.
 *
 * Phần cứng (ví dụ):
 *   - 2 joystick analog: 4 trục vào ADC1 (GPIO0..3 trên C3)
 *   - 2 công tắc gạt: kênh 5 (alt hold) và kênh 6 (ARM), nối xuống GND,
 *     dùng pull-up trong (gạt lên = hở = mức 1 = 2000 µs)
 *   - UART1: TX -> RX của FC, RX <- TX của FC, chung GND
 *
 * Trước khi dùng: đo mV của từng trục ở hai đầu hành trình, điền vào
 * STICK_MIN_MV / STICK_MAX_MV. Trục nào ngược chiều thì đặt invert.
 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"

#include "sm_hal_esp32.h"
#include "sm_hal_sys.h"
#include "sm_hal_io.h"
#include "sm_hal_uart.h"
#include "sm_hal_adc.h"
#include "rc_ctrl.h"

#define PIN_UART_TX     21
#define PIN_UART_RX     20
#define PIN_SW_ALTHOLD  6
#define PIN_SW_ARM      7

static const char *TAG = "ctrl";

/* Kênh ADC1 của 4 trục: roll, pitch, throttle, yaw */
static const uint32_t STICK_ADC_CH[RC_CTRL_STICKS] = {
    ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_2, ADC_CHANNEL_3
};
static const int32_t STICK_MIN_MV[RC_CTRL_STICKS] = { 150, 150, 150, 150 };
static const int32_t STICK_MAX_MV[RC_CTRL_STICKS] = { 3000, 3000, 3000, 3000 };

void app_main(void)
{
    sm_hal_sys_init(NULL);

    rc_ctrl_cfg_t cfg = { 0 };
    cfg.uart = sm_hal_uart_init((void *)(uintptr_t)UART_NUM_1, 115200u, 1, 8);
    sm_hal_uart_esp32_set_pins(cfg.uart, PIN_UART_TX, PIN_UART_RX);

    cfg.adc = sm_hal_adc_init((void *)(uintptr_t)ADC_UNIT_1, 0);
    for (int i = 0; i < RC_CTRL_STICKS; i++) {
        cfg.adc_index[i] = (uint8_t)sm_hal_adc_add_channel(cfg.adc, STICK_ADC_CH[i]);
        cfg.stick_min_mv[i] = STICK_MIN_MV[i];
        cfg.stick_max_mv[i] = STICK_MAX_MV[i];
    }
    cfg.stick_invert[1] = true;                    /* pitch: đẩy cần lên = mũi chúi */

    cfg.sw[0] = sm_hal_io_init(NULL, PIN_SW_ALTHOLD);   /* kênh 5 */
    cfg.sw[1] = sm_hal_io_init(NULL, PIN_SW_ARM);       /* kênh 6 */

    if (rc_ctrl_init(&cfg) != SM_OK) {
        ESP_LOGE(TAG, "khong mo duoc UART");
        return;
    }

    TickType_t last = xTaskGetTickCount();
    uint32_t n = 0;
    for (;;) {
        rc_ctrl_step();                            /* 50 Hz */

        if (++n % 25u == 0u) {                     /* 2 Hz: in trạng thái FC */
            rcl_status_t st;
            uint32_t age = 0;
            if (rc_ctrl_fc_status(&st, &age) && age < 200u) {
                ESP_LOGI(TAG, "FC state=%u roll=%d pitch=%d alt=%ldcm vbat=%umV src=%s",
                         st.state, st.roll_cdeg / 100, st.pitch_cdeg / 100,
                         (long)st.alt_cm, st.vbat_mv,
                         (st.flags & RCL_ST_SRC_UART) ? "UART" : "PPM");
            } else {
                ESP_LOGW(TAG, "mat lien lac voi FC");
            }
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20));
    }
}
