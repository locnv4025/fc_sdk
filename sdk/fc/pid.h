/* pid.h — PID dùng chung cho mọi tầng cascade.
 *
 *  - Gain đọc qua con trỏ tới bảng tham số (params.c) => đổi bằng
 *    telemetry có hiệu lực ngay vòng sau.
 *  - P, I trên sai số; I tích phân hình thang, kẹp +-i_limit.
 *  - D trên GIÁ TRỊ ĐO (không trên sai số) -> không bị derivative kick
 *    khi setpoint nhảy; có PT1 lọc D.
 *  - Output kẹp +-out_limit.
 */
#ifndef FC_PID_H
#define FC_PID_H

#include <stdbool.h>
#include "filters.h"

typedef struct {
    const float *kp;
    const float *ki;
    const float *kd;
    float i_limit;
    float out_limit;
    /* trạng thái */
    float integ;
    float prev_err;
    float prev_meas;
    bool  primed;
    pt1_t dterm_lpf;
} fc_pid_t;

void  pid_init(fc_pid_t *p, const float *kp, const float *ki, const float *kd,
               float i_limit, float out_limit,
               float dterm_lpf_hz, float fs_hz);
float pid_update(fc_pid_t *p, float setpoint, float measurement, float dt_s);
/* Xoá toàn bộ trạng thái (I, D, lịch sử). */
void  pid_reset(fc_pid_t *p);
/* Chỉ xoá I — dùng khi ở mặt đất ga thấp. */
void  pid_reset_integral(fc_pid_t *p);

#endif /* FC_PID_H */
