/* vibe.c — xem vibe.h */
#include "vibe.h"
#include "fc_config.h"
#include "fc_math.h"
#include "telemetry.h"

#if FC_VIBE_ENABLE

#define VIBE_SCALE  16.0f          /* int16 = °/s * 16, dải +-2047 °/s */

static int16_t  s_buf[FC_VIBE_SAMPLES];
static uint32_t s_idx;
static uint32_t s_count;
static uint8_t  s_axis;
static float    s_fs;

static bool  s_busy;
static float s_mean;
static float s_freq;
static float s_best_f;
static float s_best_amp;

void vibe_init(float fs_hz)
{
    s_fs = fs_hz;
    s_idx = 0;
    s_count = 0;
    s_axis = 0;
    s_busy = false;
}

void vibe_select_axis(uint8_t axis)
{
    if (axis <= 2u && axis != s_axis) {
        s_axis = axis;
        s_idx = 0;
        s_count = 0;
    }
}

uint8_t vibe_axis(void)
{
    return s_axis;
}

void vibe_push(float rate_dps)
{
    if (s_busy) {
        return;                         /* không ghi đè khi đang phân tích */
    }
    const float v = fc_clampf(rate_dps * VIBE_SCALE, -32767.0f, 32767.0f);
    s_buf[s_idx] = (int16_t)v;
    s_idx = (s_idx + 1u) % FC_VIBE_SAMPLES;
    if (s_count < FC_VIBE_SAMPLES) {
        s_count++;
    }
}

bool vibe_has_data(void)
{
    return s_count >= FC_VIBE_SAMPLES;
}

bool vibe_busy(void)
{
    return s_busy;
}

bool vibe_start(void)
{
    if (!vibe_has_data() || s_busy) {
        return false;
    }
    float sum = 0.0f;
    for (uint32_t i = 0; i < FC_VIBE_SAMPLES; i++) {
        sum += (float)s_buf[i];
    }
    s_mean = sum / (float)FC_VIBE_SAMPLES;
    s_freq = (float)FC_VIBE_FMIN_HZ;
    s_best_f = 0.0f;
    s_best_amp = 0.0f;
    s_busy = true;
    return true;
}

/* Biên độ (°/s) của thành phần tần số f. */
static float goertzel_amp(float f)
{
    const float w = 2.0f * FC_PI_F * f / s_fs;
    const float coeff = 2.0f * cosf(w);
    float s1 = 0.0f, s2 = 0.0f;
    /* duyệt theo thứ tự thời gian: mẫu cũ nhất nằm ở s_idx */
    for (uint32_t i = 0; i < FC_VIBE_SAMPLES; i++) {
        const float x = (float)s_buf[(s_idx + i) % FC_VIBE_SAMPLES] - s_mean;
        const float s0 = x + coeff * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    float power = s1 * s1 + s2 * s2 - coeff * s1 * s2;
    if (power < 0.0f) {
        power = 0.0f;
    }
    return 2.0f * sqrtf(power) / (float)FC_VIBE_SAMPLES / VIBE_SCALE;
}

void vibe_step(void)
{
    if (!s_busy) {
        return;
    }
    tlm_line_t l;
    const float fmax = 0.48f * s_fs;

    if (s_freq > fmax) {
        tlm_line_begin(&l);
        tlm_line_str(&l, "VPEAK,");
        tlm_line_float(&l, s_best_f, 0);
        tlm_line_char(&l, ',');
        tlm_line_float(&l, s_best_amp, 2);
        if (tlm_line_send(&l)) {
            s_busy = false;
            s_count = 0;                /* lần đo sau ghi lại từ đầu */
            s_idx = 0;
        }
        return;
    }

    const float amp = goertzel_amp(s_freq);
    tlm_line_begin(&l);
    tlm_line_str(&l, "V,");
    tlm_line_float(&l, s_freq, 0);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, amp, 2);
    if (!tlm_line_send(&l)) {
        return;                         /* TX đầy: tính lại vòng sau */
    }
    if (amp > s_best_amp) {
        s_best_amp = amp;
        s_best_f = s_freq;
    }
    s_freq += (float)FC_VIBE_FSTEP_HZ;
}

#else  /* FC_VIBE_ENABLE == 0 */

void vibe_init(float fs_hz) { (void)fs_hz; }
void vibe_push(float rate_dps) { (void)rate_dps; }
void vibe_select_axis(uint8_t axis) { (void)axis; }
uint8_t vibe_axis(void) { return 0; }
bool vibe_has_data(void) { return false; }
bool vibe_start(void) { return false; }
bool vibe_busy(void) { return false; }
void vibe_step(void) { }

#endif
