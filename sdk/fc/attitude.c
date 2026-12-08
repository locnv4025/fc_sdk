/* attitude.c — xem attitude.h */
#include "attitude.h"

static void kalman1d_init(kalman1d_t *k, float angle0, float var0)
{
    k->angle_deg = angle0;
    k->var = var0;
}

static void kalman1d_update(kalman1d_t *k, float rate_dps, float meas_deg,
                            float dt_s, float q_sd, float r_sd)
{
    /* dự đoán */
    k->angle_deg += dt_s * rate_dps;
    k->var += dt_s * dt_s * q_sd * q_sd;
    /* sửa */
    const float gain = k->var / (k->var + r_sd * r_sd);
    k->angle_deg += gain * (meas_deg - k->angle_deg);
    k->var *= (1.0f - gain);
}

void attitude_init(attitude_t *a, float q_sd_dps, float r_sd_deg)
{
    kalman1d_init(&a->roll, 0.0f, 4.0f);
    kalman1d_init(&a->pitch, 0.0f, 4.0f);
    a->yaw_deg = 0.0f;
    a->q_sd_dps = q_sd_dps;
    a->r_sd_deg = r_sd_deg;
}

void attitude_acc_angles(const fc_vec3_t *acc_g, float *roll_deg, float *pitch_deg)
{
    *roll_deg = atan2f(acc_g->y, sqrtf(acc_g->x * acc_g->x + acc_g->z * acc_g->z))
                * FC_RAD2DEG_F;
    *pitch_deg = -atan2f(acc_g->x, sqrtf(acc_g->y * acc_g->y + acc_g->z * acc_g->z))
                 * FC_RAD2DEG_F;
}

void attitude_seed(attitude_t *a, const fc_vec3_t *acc_g)
{
    float r, p;
    attitude_acc_angles(acc_g, &r, &p);
    kalman1d_init(&a->roll, r, 4.0f);
    kalman1d_init(&a->pitch, p, 4.0f);
    a->yaw_deg = 0.0f;
}

void attitude_update(attitude_t *a, const fc_vec3_t *gyro_dps,
                     const fc_vec3_t *acc_g, float dt_s)
{
    float acc_roll, acc_pitch;
    attitude_acc_angles(acc_g, &acc_roll, &acc_pitch);

    kalman1d_update(&a->roll, gyro_dps->x, acc_roll, dt_s, a->q_sd_dps, a->r_sd_deg);
    kalman1d_update(&a->pitch, gyro_dps->y, acc_pitch, dt_s, a->q_sd_dps, a->r_sd_deg);

    a->yaw_deg += gyro_dps->z * dt_s;
    if (a->yaw_deg > 180.0f) {
        a->yaw_deg -= 360.0f;
    } else if (a->yaw_deg < -180.0f) {
        a->yaw_deg += 360.0f;
    }
}

float attitude_acc_z_earth_cms2(const attitude_t *a, const fc_vec3_t *acc_g)
{
    const float rr = a->roll.angle_deg * FC_DEG2RAD_F;
    const float pr = a->pitch.angle_deg * FC_DEG2RAD_F;
    const float sr = sinf(rr), cr = cosf(rr);
    const float sp = sinf(pr), cp = cosf(pr);

    const float az = -sp * acc_g->x + cp * sr * acc_g->y + cp * cr * acc_g->z;
    return (az - 1.0f) * FC_G_CMS2;
}
