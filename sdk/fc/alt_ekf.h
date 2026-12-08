/* alt_ekf.h — bộ lọc độ cao 3 trạng thái x = [h cm, v cm/s, bias cm/s²].
 *
 * Mô hình: h' = v, v' = a_đo - bias, bias' = 0 (+ random walk).
 * Đo: z = h (baro). Mô hình tuyến tính nên đây là Kalman 3 trạng thái
 * thường; giữ tên "EKF" như V1.
 *
 * Khác V1: predict chạy mỗi vòng, update CHỈ khi có mẫu baro mới
 * (V1 dùng lại cùng một mẫu baro 5 lần). */
#ifndef FC_ALT_EKF_H
#define FC_ALT_EKF_H

typedef struct {
    float x[3];
    float P[3][3];
    float acc_var;
    float bias_var;
    float baro_var;
    float bias_limit;
} alt_ekf_t;

void alt_ekf_init(alt_ekf_t *e, float acc_var, float bias_var,
                  float baro_var, float bias_limit);
void alt_ekf_reset(alt_ekf_t *e, float h0_cm);
void alt_ekf_predict(alt_ekf_t *e, float acc_z_cms2, float dt_s);
void alt_ekf_update_baro(alt_ekf_t *e, float baro_cm);

static inline float alt_ekf_alt_cm(const alt_ekf_t *e)   { return e->x[0]; }
static inline float alt_ekf_vel_cms(const alt_ekf_t *e)  { return e->x[1]; }
static inline float alt_ekf_bias(const alt_ekf_t *e)     { return e->x[2]; }

#endif /* FC_ALT_EKF_H */
