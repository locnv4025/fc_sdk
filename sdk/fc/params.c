/* params.c — xem params.h */
#include "params.h"
#include <string.h>

fc_params_t g_fc_params;

void fc_params_set_defaults(fc_params_t *p)
{
    p->rate_roll_p = 1.4f;   p->rate_roll_i = 3.5f;   p->rate_roll_d = 0.04f;
    p->rate_pitch_p = 1.4f;  p->rate_pitch_i = 3.5f;  p->rate_pitch_d = 0.04f;
    p->rate_yaw_p = 4.4f;    p->rate_yaw_i = 16.2f;   p->rate_yaw_d = 0.0f;

    p->angle_roll_p = 1.7f;  p->angle_roll_i = 1.0f;  p->angle_roll_d = 0.0f;
    p->angle_pitch_p = 1.7f; p->angle_pitch_i = 0.5f; p->angle_pitch_d = 0.0f;

    /* V1 để 0/0/0 nên vòng ngoài độ cao không hoạt động. P = 1.0 nghĩa
     * là sai 1 m -> lệnh 100 cm/s (bị kẹp FC_ALT_VEL_MAX_CMS). */
    p->alt_p = 1.0f;         p->alt_i = 0.0f;         p->alt_d = 0.0f;

    p->vel_p = 3.0f;         p->vel_i = 0.005f;       p->vel_d = 0.08f;
}

#define P(field) (&g_fc_params.field)

static const fc_param_desc_t s_table[] = {
    /* name                 value                   link                  min    max  */
    { "PRateRoll",          P(rate_roll_p),         P(rate_pitch_p),      0.0f,  10.0f },
    { "PRatePitch",         P(rate_pitch_p),        NULL,                 0.0f,  10.0f },
    { "PRateYaw",           P(rate_yaw_p),          NULL,                 0.0f,  20.0f },
    { "IRateRoll",          P(rate_roll_i),         P(rate_pitch_i),      0.0f,  50.0f },
    { "IRatePitch",         P(rate_pitch_i),        NULL,                 0.0f,  50.0f },
    { "IRateYaw",           P(rate_yaw_i),          NULL,                 0.0f,  50.0f },
    { "DRateRoll",          P(rate_roll_d),         P(rate_pitch_d),      0.0f,  1.0f  },
    { "DRatePitch",         P(rate_pitch_d),        NULL,                 0.0f,  1.0f  },
    { "DRateYaw",           P(rate_yaw_d),          NULL,                 0.0f,  1.0f  },
    { "PAngleRoll",         P(angle_roll_p),        P(angle_pitch_p),     0.0f,  10.0f },
    { "PAnglePitch",        P(angle_pitch_p),       NULL,                 0.0f,  10.0f },
    { "IAngleRoll",         P(angle_roll_i),        P(angle_pitch_i),     0.0f,  10.0f },
    { "IAnglePitch",        P(angle_pitch_i),       NULL,                 0.0f,  10.0f },
    { "DAngleRoll",         P(angle_roll_d),        P(angle_pitch_d),     0.0f,  1.0f  },
    { "DAnglePitch",        P(angle_pitch_d),       NULL,                 0.0f,  1.0f  },
    { "PAltitude",          P(alt_p),               NULL,                 0.0f,  5.0f  },
    { "IAltitude",          P(alt_i),               NULL,                 0.0f,  2.0f  },
    { "DAltitude",          P(alt_d),               NULL,                 0.0f,  2.0f  },
    { "PVelocityVertical",  P(vel_p),               NULL,                 0.0f,  20.0f },
    { "IVelocityVertical",  P(vel_i),               NULL,                 0.0f,  5.0f  },
    { "DVelocityVertical",  P(vel_d),               NULL,                 0.0f,  2.0f  },
};

#undef P

size_t fc_params_count(void)
{
    return sizeof(s_table) / sizeof(s_table[0]);
}

const fc_param_desc_t *fc_params_at(size_t index)
{
    return (index < fc_params_count()) ? &s_table[index] : NULL;
}

const fc_param_desc_t *fc_params_find(const char *name)
{
    for (size_t i = 0; i < fc_params_count(); i++) {
        if (strcmp(s_table[i].name, name) == 0) {
            return &s_table[i];
        }
    }
    return NULL;
}

fc_param_result_t fc_params_set(const char *name, float value)
{
    const fc_param_desc_t *d = fc_params_find(name);
    if (!d) {
        return FC_PARAM_UNKNOWN;
    }
    if (value != value) {                       /* NaN */
        return FC_PARAM_NAN;
    }
    if (value < d->min || value > d->max) {
        return FC_PARAM_RANGE;
    }
    *d->value = value;
    if (d->link) {
        *d->link = value;
    }
    return FC_PARAM_OK;
}
