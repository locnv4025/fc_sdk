/* vibe.h — ghi gyro thô khi bay và phân tích phổ (Goertzel) để chọn
 * tần số notch.
 *
 * Khác V1:
 *  - Quét tới 0.48·fs (V1 quét tới 200 Hz ở fs = 250 Hz -> phần trên
 *    125 Hz là ảnh alias).
 *  - Mẫu lấy TRƯỚC bộ lọc phần mềm nhưng SAU DLPF phần cứng đã sửa
 *    (V1 bị DLPF 10 Hz che mất rung).
 *  - Phân tích trải ra nhiều vòng (mỗi vòng 1 tần số) nên không làm
 *    đứng vòng lặp; chỉ chạy khi disarm. */
#ifndef FC_VIBE_H
#define FC_VIBE_H

#include <stdbool.h>
#include <stdint.h>

void vibe_init(float fs_hz);
/* Ghi 1 mẫu gyro (°/s) của trục đang chọn. */
void vibe_push(float rate_dps);
void vibe_select_axis(uint8_t axis);     /* 0 roll, 1 pitch, 2 yaw */
uint8_t vibe_axis(void);
bool vibe_has_data(void);

/* Bắt đầu phân tích (trả false nếu chưa đủ mẫu). */
bool vibe_start(void);
bool vibe_busy(void);
/* Gọi mỗi vòng: tính 1 tần số, gửi "V,<Hz>,<biên độ °/s>"; xong gửi
 * "VPEAK,<Hz>,<biên độ>". */
void vibe_step(void);

#endif /* FC_VIBE_H */
