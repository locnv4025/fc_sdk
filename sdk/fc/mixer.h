/* mixer.h — mixer quad X có xử lý bão hoà (ưu tiên điều khiển tư thế).
 *
 * Bảng mặc định giữ dấu của V1:
 *   M1 = T - R - P - Y   (trước phải)
 *   M2 = T - R + P + Y   (sau phải)
 *   M3 = T + R + P - Y   (sau trái)
 *   M4 = T + R - P + Y   (trước trái)
 *
 * Khác V1: V1 cộng rồi kẹp từng motor -> motor bị kẹp mất lệnh roll/
 * pitch. Ở đây phần tư thế được giữ nguyên dải (thu nhỏ nếu vượt), rồi
 * ga được dịch cho vừa [idle, max]. */
#ifndef FC_MIXER_H
#define FC_MIXER_H

#include <stdint.h>

#define MIXER_MOTORS 4

typedef struct {
    float roll[MIXER_MOTORS];
    float pitch[MIXER_MOTORS];
    float yaw[MIXER_MOTORS];
    float idle_us;
    float max_us;
} mixer_t;

void mixer_init_quadx(mixer_t *m, float idle_us, float max_us);
void mixer_mix(const mixer_t *m, float throttle_us, float roll, float pitch,
               float yaw, uint16_t out_us[MIXER_MOTORS]);

#endif /* FC_MIXER_H */
