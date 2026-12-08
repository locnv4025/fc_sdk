/* filters.c — xem filters.h */
#include "filters.h"
#include "fc_math.h"

static void biquad_passthrough(biquad_t *f)
{
    f->b0 = 1.0f;
    f->b1 = f->b2 = f->a1 = f->a2 = 0.0f;
    biquad_reset(f);
}

void biquad_reset(biquad_t *f)
{
    f->x1 = f->x2 = f->y1 = f->y2 = 0.0f;
}

void biquad_init_lpf(biquad_t *f, float fc_hz, float fs_hz)
{
    if (fc_hz <= 0.0f || fs_hz <= 0.0f) {
        biquad_passthrough(f);
        return;
    }
    if (fc_hz > 0.45f * fs_hz) {
        fc_hz = 0.45f * fs_hz;
    }
    const float w0 = 2.0f * FC_PI_F * fc_hz / fs_hz;
    const float cw = cosf(w0);
    const float sw = sinf(w0);
    const float q = 0.70710678f;                 /* Butterworth */
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;

    f->b0 = ((1.0f - cw) * 0.5f) / a0;
    f->b1 = (1.0f - cw) / a0;
    f->b2 = f->b0;
    f->a1 = (-2.0f * cw) / a0;
    f->a2 = (1.0f - alpha) / a0;
    biquad_reset(f);
}

void biquad_init_notch(biquad_t *f, float fc_hz, float bw_hz, float fs_hz)
{
    if (fc_hz <= 0.0f || fs_hz <= 0.0f) {
        biquad_passthrough(f);
        return;
    }
    if (fc_hz > 0.45f * fs_hz) {
        fc_hz = 0.45f * fs_hz;
    }
    if (bw_hz < 1.0f) {
        bw_hz = 1.0f;
    }
    const float w0 = 2.0f * FC_PI_F * fc_hz / fs_hz;
    const float cw = cosf(w0);
    const float sw = sinf(w0);
    const float q = fc_hz / bw_hz;
    const float alpha = sw / (2.0f * q);
    const float a0 = 1.0f + alpha;

    f->b0 = 1.0f / a0;
    f->b1 = (-2.0f * cw) / a0;
    f->b2 = 1.0f / a0;
    f->a1 = (-2.0f * cw) / a0;
    f->a2 = (1.0f - alpha) / a0;
    biquad_reset(f);
}

float biquad_apply(biquad_t *f, float x)
{
    const float y = f->b0 * x + f->b1 * f->x1 + f->b2 * f->x2
                  - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = x;
    f->y2 = f->y1;
    f->y1 = y;
    return y;
}

void pt1_init(pt1_t *f, float fc_hz, float fs_hz)
{
    if (fc_hz <= 0.0f || fs_hz <= 0.0f) {
        f->k = 1.0f;
    } else {
        const float rc = 1.0f / (2.0f * FC_PI_F * fc_hz);
        const float dt = 1.0f / fs_hz;
        f->k = dt / (rc + dt);
    }
    f->y = 0.0f;
}

void pt1_reset(pt1_t *f, float y0)
{
    f->y = y0;
}

float pt1_apply(pt1_t *f, float x)
{
    f->y += f->k * (x - f->y);
    return f->y;
}
