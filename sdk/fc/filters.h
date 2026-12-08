/* filters.h — biquad (LPF Butterworth, notch) và PT1.
 * Công thức RBJ Audio EQ Cookbook, Direct Form I. */
#ifndef FC_FILTERS_H
#define FC_FILTERS_H

typedef struct {
    float b0, b1, b2, a1, a2;
    float x1, x2, y1, y2;
} biquad_t;

typedef struct {
    float k;
    float y;
} pt1_t;

/* fc_hz <= 0 -> bộ lọc thành passthrough. fc bị kẹp <= 0.45 fs. */
void  biquad_init_lpf(biquad_t *f, float fc_hz, float fs_hz);
/* Q = fc / bw. bw tối thiểu 1 Hz. */
void  biquad_init_notch(biquad_t *f, float fc_hz, float bw_hz, float fs_hz);
void  biquad_reset(biquad_t *f);
float biquad_apply(biquad_t *f, float x);

/* fc_hz <= 0 -> passthrough. */
void  pt1_init(pt1_t *f, float fc_hz, float fs_hz);
void  pt1_reset(pt1_t *f, float y0);
float pt1_apply(pt1_t *f, float x);

#endif /* FC_FILTERS_H */
