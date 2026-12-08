/* rc_ppm.h — giải mã PPM và tiện ích cần điều khiển.
 *
 * rc_ppm_on_edge() có đúng chữ ký sm_hal_capture_cb_fn_t: đăng ký thẳng
 * làm callback của sm_hal_capture (cạnh lên). Chạy trong ISR, không
 * khoá: frame hoàn chỉnh được công bố qua double buffer + số thứ tự
 * (seqlock), nên task đọc không cần tắt ngắt và an toàn trên ESP32-S3
 * hai nhân. */
#ifndef FC_RC_PPM_H
#define FC_RC_PPM_H

#include <stdbool.h>
#include <stdint.h>
#include "fc_config.h"

#define RC_MAX_CH  8

typedef struct {
    uint16_t ch_us[RC_MAX_CH];
    uint8_t  count;            /* số kênh trong frame cuối */
} rc_frame_t;

void rc_init(void);

/* ISR: gọi ở mỗi cạnh LÊN của PPM. */
void FC_ISR_FUNC rc_ppm_on_edge(uint32_t t_us, void *arg);

/* Task: lấy frame mới nhất. Trả về true nếu có frame MỚI kể từ lần
 * gọi trước. *out luôn chứa frame mới nhất đã nhận (nếu có). */
bool rc_poll(rc_frame_t *out);

/* Số frame lỗi (khoảng xung ngoài dải) — chẩn đoán. */
uint32_t rc_error_count(void);

/* Cần -> -1..1, deadband quanh giữa, bù lại để liên tục ở mép deadband. */
float rc_stick_norm(uint16_t us, float deadband);
/* Đường cong expo: e*x^3 + (1-e)*x. */
float rc_expo(float x, float expo);
/* Ga 1000..2000 -> 0..1 (kẹp). */
float rc_throttle_norm(uint16_t us);

#endif /* FC_RC_PPM_H */
