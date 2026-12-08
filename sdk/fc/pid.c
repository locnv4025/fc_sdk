/* pid.c — xem pid.h */
#include "pid.h"
#include "fc_math.h"

void pid_init(fc_pid_t *p, const float *kp, const float *ki, const float *kd,
              float i_limit, float out_limit,
              float dterm_lpf_hz, float fs_hz)
{
    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->i_limit = i_limit;
    p->out_limit = out_limit;
    pt1_init(&p->dterm_lpf, dterm_lpf_hz, fs_hz);
    pid_reset(p);
}

void pid_reset(fc_pid_t *p)
{
    p->integ = 0.0f;
    p->prev_err = 0.0f;
    p->prev_meas = 0.0f;
    p->primed = false;
    pt1_reset(&p->dterm_lpf, 0.0f);
}

void pid_reset_integral(fc_pid_t *p)
{
    p->integ = 0.0f;
}

float pid_update(fc_pid_t *p, float setpoint, float measurement, float dt_s)
{
    const float err = setpoint - measurement;

    if (!p->primed) {
        p->prev_err = err;
        p->prev_meas = measurement;
        p->primed = true;
    }

    const float p_term = (*p->kp) * err;

    p->integ += (*p->ki) * (err + p->prev_err) * 0.5f * dt_s;
    p->integ = fc_clampf(p->integ, -p->i_limit, p->i_limit);

    float d_term = 0.0f;
    if (dt_s > 0.0f) {
        const float d_raw = -(*p->kd) * (measurement - p->prev_meas) / dt_s;
        d_term = pt1_apply(&p->dterm_lpf, d_raw);
    }

    p->prev_err = err;
    p->prev_meas = measurement;

    return fc_clampf(p_term + p->integ + d_term, -p->out_limit, p->out_limit);
}
