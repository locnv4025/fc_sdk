/* fc_math.h — tiện ích số học single-precision dùng chung. */
#ifndef FC_MATH_H
#define FC_MATH_H

#include <math.h>
#include <stdint.h>

#define FC_PI_F         3.14159265f
#define FC_DEG2RAD_F    (FC_PI_F / 180.0f)
#define FC_RAD2DEG_F    (180.0f / FC_PI_F)
#define FC_G_CMS2       981.0f

typedef struct {
    float x, y, z;
} fc_vec3_t;

static inline float fc_clampf(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static inline float fc_absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static inline float fc_minf(float a, float b) { return (a < b) ? a : b; }
static inline float fc_maxf(float a, float b) { return (a > b) ? a : b; }

/* Hiệu thời gian wrap-safe (uint32 µs hoặc ms). */
static inline uint32_t fc_elapsed(uint32_t now, uint32_t since)
{
    return (uint32_t)(now - since);
}

#endif /* FC_MATH_H */
