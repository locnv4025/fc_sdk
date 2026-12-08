/* rc_ppm.c — xem rc_ppm.h */
#include "rc_ppm.h"
#include "fc_math.h"

/* ---- trạng thái phía ISR ---- */
static uint32_t s_last_edge_us;
static bool     s_have_edge;
static uint8_t  s_idx;
static bool     s_synced;
static bool     s_frame_bad;
static uint16_t s_work[RC_MAX_CH];

/* ---- công bố ---- */
static rc_frame_t s_buf[2];
static volatile uint32_t s_pub;      /* (seq << 1) | index buffer */
static volatile uint32_t s_errors;

/* ---- phía task ---- */
static uint32_t   s_seen_pub;
static rc_frame_t s_latest;

void rc_init(void)
{
    s_have_edge = false;
    s_synced = false;
    s_frame_bad = false;
    s_idx = 0;
    s_pub = 0;
    s_seen_pub = 0;
    s_errors = 0;
    s_latest.count = 0;
    for (int i = 0; i < RC_MAX_CH; i++) {
        s_latest.ch_us[i] = 0;
    }
}

static void publish_frame(void)
{
    const uint32_t pub = __atomic_load_n(&s_pub, __ATOMIC_RELAXED);
    const uint32_t w = (pub & 1u) ^ 1u;            /* buffer không được công bố */
    rc_frame_t *f = &s_buf[w];

    for (uint8_t i = 0; i < RC_MAX_CH; i++) {
        f->ch_us[i] = (i < s_idx) ? s_work[i] : 0u;
    }
    f->count = s_idx;
    __atomic_store_n(&s_pub, (((pub >> 1) + 1u) << 1) | w, __ATOMIC_RELEASE);
}

void FC_ISR_FUNC rc_ppm_on_edge(uint32_t t_us, void *arg)
{
    (void)arg;
    if (!s_have_edge) {
        s_have_edge = true;
        s_last_edge_us = t_us;
        return;
    }
    const uint32_t d = t_us - s_last_edge_us;
    s_last_edge_us = t_us;

    if (d > FC_RC_PPM_SYNC_US) {
        if (s_synced && !s_frame_bad && s_idx >= 4u) {
            publish_frame();
        } else if (s_synced && s_frame_bad) {
            s_errors++;
        }
        s_synced = true;
        s_frame_bad = false;
        s_idx = 0;
        return;
    }
    if (!s_synced) {
        return;
    }
    if (d < FC_RC_PPM_MIN_US || d > FC_RC_PPM_MAX_US) {
        s_frame_bad = true;      /* bỏ cả frame thay vì lệch kênh */
        return;
    }
    if (s_idx < RC_MAX_CH) {
        s_work[s_idx++] = (uint16_t)d;
    }
}

bool rc_poll(rc_frame_t *out)
{
    bool fresh = false;

    for (int attempt = 0; attempt < 3; attempt++) {
        const uint32_t p1 = __atomic_load_n(&s_pub, __ATOMIC_ACQUIRE);
        if (p1 == s_seen_pub) {
            break;                                  /* không có frame mới */
        }
        rc_frame_t tmp = s_buf[p1 & 1u];
        const uint32_t p2 = __atomic_load_n(&s_pub, __ATOMIC_ACQUIRE);
        if (p1 == p2) {
            s_latest = tmp;
            s_seen_pub = p1;
            fresh = true;
            break;
        }
    }
    if (out) {
        *out = s_latest;
    }
    return fresh;
}

uint32_t rc_error_count(void)
{
    return s_errors;
}

float rc_stick_norm(uint16_t us, float deadband)
{
    float x = ((float)us - 1500.0f) / 500.0f;
    x = fc_clampf(x, -1.0f, 1.0f);
    if (deadband <= 0.0f) {
        return x;
    }
    if (fc_absf(x) <= deadband) {
        return 0.0f;
    }
    const float s = (x > 0.0f) ? 1.0f : -1.0f;
    return s * (fc_absf(x) - deadband) / (1.0f - deadband);
}

float rc_expo(float x, float expo)
{
    return expo * x * x * x + (1.0f - expo) * x;
}

float rc_throttle_norm(uint16_t us)
{
    return fc_clampf(((float)us - 1000.0f) / 1000.0f, 0.0f, 1.0f);
}
