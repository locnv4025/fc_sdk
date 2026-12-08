/* attitude.h — ước lượng góc nghiêng roll/pitch bằng Kalman 1D/trục
 * (gyro dự đoán, góc từ accel sửa) + yaw tích phân chỉ để hiển thị.
 *
 * Quy ước dấu giữ như V1: roll = atan(ay / sqrt(ax²+az²)),
 * pitch = -atan(ax / sqrt(ay²+az²)), đơn vị độ. */
#ifndef FC_ATTITUDE_H
#define FC_ATTITUDE_H

#include "fc_math.h"

typedef struct {
    float angle_deg;
    float var;
} kalman1d_t;

typedef struct {
    kalman1d_t roll;
    kalman1d_t pitch;
    float yaw_deg;          /* tích phân gyro Z, sẽ trôi, chỉ hiển thị */
    float q_sd_dps;         /* nhiễu quá trình */
    float r_sd_deg;         /* nhiễu đo */
} attitude_t;

void  attitude_init(attitude_t *a, float q_sd_dps, float r_sd_deg);
/* Đặt góc ban đầu từ accel (gọi khi xong calib) thay vì bắt đầu từ 0. */
void  attitude_seed(attitude_t *a, const fc_vec3_t *acc_g);
void  attitude_update(attitude_t *a, const fc_vec3_t *gyro_dps,
                      const fc_vec3_t *acc_g, float dt_s);

/* Góc từ accel (độ). */
void  attitude_acc_angles(const fc_vec3_t *acc_g, float *roll_deg, float *pitch_deg);

/* Gia tốc theo trục Z thế giới, đã trừ 1 g, đơn vị cm/s². */
float attitude_acc_z_earth_cms2(const attitude_t *a, const fc_vec3_t *acc_g);

#endif /* FC_ATTITUDE_H */
