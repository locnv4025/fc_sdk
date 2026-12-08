/*
 * bmp388.h — driver BMP388 qua sm_hal_spi (mode 0 hoặc 3).
 *
 * Cấu hình: pressure OSR x8, temperature x1, ODR 50 Hz, IIR coef 3,
 * normal mode. Bù nhiệt theo công thức float trong datasheet Bosch.
 */
#ifndef SDK_DRIVERS_BMP388_H_
#define SDK_DRIVERS_BMP388_H_
#include "sm_types.h"
#include "sm_hal_spi.h"

#define BMP388_SPI_HZ   8000000u

typedef struct {
    float t1, t2, t3;
    float p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11;
} bmp388_calib_t;

typedef struct {
    sm_hal_spi_t *spi;
    bmp388_calib_t cal;
    float t_lin;
} bmp388_t;

int32_t bmp388_init(bmp388_t *dev, sm_hal_spi_t *spi);

/* Đọc STATUS + dữ liệu trong 1 giao dịch.
 * Trả 1 nếu có mẫu áp suất MỚI, 0 nếu chưa, <0 nếu lỗi bus. */
int32_t bmp388_poll(bmp388_t *dev, float *pressure_pa, float *temp_c);

/* Công thức khí quyển chuẩn, trả mét. */
float bmp388_altitude_m(float pressure_pa, float sea_level_hpa);

#endif /* SDK_DRIVERS_BMP388_H_ */
