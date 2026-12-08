/* params.h — tham số runtime (gain PID), sửa được qua telemetry.
 *
 * Giá trị mặc định = bộ đã tune của FC_F405_V1. Lưu ý: SDK đổi D sang
 * tính trên giá trị đo và mặc định chạy 500 Hz, nên cần tune lại. */
#ifndef FC_PARAMS_H
#define FC_PARAMS_H

#include <stdbool.h>
#include <stddef.h>

typedef struct {
    /* rate (vòng trong) — output đơn vị µs */
    float rate_roll_p, rate_roll_i, rate_roll_d;
    float rate_pitch_p, rate_pitch_i, rate_pitch_d;
    float rate_yaw_p, rate_yaw_i, rate_yaw_d;
    /* angle (vòng ngoài) — output đơn vị °/s */
    float angle_roll_p, angle_roll_i, angle_roll_d;
    float angle_pitch_p, angle_pitch_i, angle_pitch_d;
    /* altitude — output cm/s */
    float alt_p, alt_i, alt_d;
    /* vận tốc đứng — output µs */
    float vel_p, vel_i, vel_d;
} fc_params_t;

typedef struct {
    const char *name;       /* tên giữ như V1 để tool web dùng lại */
    float *value;
    float *link;            /* != NULL: gán cùng giá trị (Roll -> Pitch như V1) */
    float min;
    float max;
} fc_param_desc_t;

extern fc_params_t g_fc_params;

void fc_params_set_defaults(fc_params_t *p);

size_t fc_params_count(void);
const fc_param_desc_t *fc_params_at(size_t index);
const fc_param_desc_t *fc_params_find(const char *name);

typedef enum {
    FC_PARAM_OK = 0,
    FC_PARAM_UNKNOWN,
    FC_PARAM_RANGE,
    FC_PARAM_NAN
} fc_param_result_t;

/* Kiểm tra tên, NaN và dải trước khi gán. */
fc_param_result_t fc_params_set(const char *name, float value);

#endif /* FC_PARAMS_H */
