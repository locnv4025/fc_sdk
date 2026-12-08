/* alt_ekf.c — xem alt_ekf.h */
#include "alt_ekf.h"
#include "fc_math.h"

void alt_ekf_init(alt_ekf_t *e, float acc_var, float bias_var,
                  float baro_var, float bias_limit)
{
    e->acc_var = acc_var;
    e->bias_var = bias_var;
    e->baro_var = baro_var;
    e->bias_limit = bias_limit;
    alt_ekf_reset(e, 0.0f);
}

void alt_ekf_reset(alt_ekf_t *e, float h0_cm)
{
    e->x[0] = h0_cm;
    e->x[1] = 0.0f;
    e->x[2] = 0.0f;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            e->P[i][j] = 0.0f;
        }
    }
    e->P[0][0] = 100.0f;
    e->P[1][1] = 100.0f;
    e->P[2][2] = 25.0f;
}

void alt_ekf_predict(alt_ekf_t *e, float acc_z_cms2, float dt_s)
{
    const float dt = dt_s;
    const float dt2 = dt * dt;
    const float acc = acc_z_cms2 - e->x[2];

    e->x[0] += e->x[1] * dt + 0.5f * dt2 * acc;
    e->x[1] += dt * acc;

    const float F[3][3] = {
        {1.0f, dt,   -0.5f * dt2},
        {0.0f, 1.0f, -dt},
        {0.0f, 0.0f, 1.0f}
    };
    float FP[3][3];
    float Pn[3][3];

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            FP[i][j] = F[i][0] * e->P[0][j] + F[i][1] * e->P[1][j] + F[i][2] * e->P[2][j];
        }
    }
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            Pn[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];
        }
    }

    const float av = e->acc_var;
    Pn[0][0] += 0.25f * dt2 * dt2 * av;
    Pn[0][1] += 0.5f * dt2 * dt * av;
    Pn[1][0] += 0.5f * dt2 * dt * av;
    Pn[1][1] += dt2 * av;
    Pn[2][2] += dt * e->bias_var;

    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            e->P[i][j] = Pn[i][j];
        }
    }
}

void alt_ekf_update_baro(alt_ekf_t *e, float baro_cm)
{
    const float s = e->P[0][0] + e->baro_var;
    const float k0 = e->P[0][0] / s;
    const float k1 = e->P[1][0] / s;
    const float k2 = e->P[2][0] / s;
    const float y = baro_cm - e->x[0];

    e->x[0] += k0 * y;
    e->x[1] += k1 * y;
    e->x[2] += k2 * y;

    /* P = (I - K H) P, H = [1 0 0] */
    const float p0[3] = { e->P[0][0], e->P[0][1], e->P[0][2] };
    for (int j = 0; j < 3; j++) {
        e->P[0][j] -= k0 * p0[j];
        e->P[1][j] -= k1 * p0[j];
        e->P[2][j] -= k2 * p0[j];
    }

    e->x[2] = fc_clampf(e->x[2], -e->bias_limit, e->bias_limit);
}
