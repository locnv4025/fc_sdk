/* mixer.c — xem mixer.h */
#include "mixer.h"
#include "fc_math.h"

void mixer_init_quadx(mixer_t *m, float idle_us, float max_us)
{
    static const float r[MIXER_MOTORS] = { -1.0f, -1.0f, 1.0f,  1.0f };
    static const float p[MIXER_MOTORS] = { -1.0f,  1.0f, 1.0f, -1.0f };
    static const float y[MIXER_MOTORS] = { -1.0f,  1.0f, -1.0f, 1.0f };

    for (int i = 0; i < MIXER_MOTORS; i++) {
        m->roll[i] = r[i];
        m->pitch[i] = p[i];
        m->yaw[i] = y[i];
    }
    m->idle_us = idle_us;
    m->max_us = max_us;
}

void mixer_mix(const mixer_t *m, float throttle_us, float roll, float pitch,
               float yaw, uint16_t out_us[MIXER_MOTORS])
{
    float a[MIXER_MOTORS];
    float amin = 0.0f, amax = 0.0f;

    for (int i = 0; i < MIXER_MOTORS; i++) {
        a[i] = m->roll[i] * roll + m->pitch[i] * pitch + m->yaw[i] * yaw;
        if (i == 0 || a[i] < amin) {
            amin = a[i];
        }
        if (i == 0 || a[i] > amax) {
            amax = a[i];
        }
    }

    /* Tư thế cần dải lớn hơn khoảng [idle, max] -> thu nhỏ đều. */
    const float avail = m->max_us - m->idle_us;
    const float span = amax - amin;
    if (span > avail && span > 0.0f) {
        const float k = avail / span;
        for (int i = 0; i < MIXER_MOTORS; i++) {
            a[i] *= k;
        }
        amin *= k;
        amax *= k;
    }

    /* Dịch ga để mọi motor nằm trong dải. */
    const float t = fc_clampf(throttle_us, m->idle_us - amin, m->max_us - amax);

    for (int i = 0; i < MIXER_MOTORS; i++) {
        const float v = fc_clampf(t + a[i], m->idle_us, m->max_us);
        out_us[i] = (uint16_t)(v + 0.5f);
    }
}
