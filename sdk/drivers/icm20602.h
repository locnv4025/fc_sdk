/*
 * icm20602.h — driver ICM-20602 qua sm_hal_spi (mode 3).
 *
 * Cấu hình cố định: gyro +-500 °/s (65.5 LSB/°/s), accel +-8 g
 * (4096 LSB/g), SMPLRT_DIV = 0. DLPF chọn lúc init.
 * Thanh ghi/giá trị theo datasheet ICM-20602 — đối chiếu lại đúng rev.
 */
#ifndef SDK_DRIVERS_ICM20602_H_
#define SDK_DRIVERS_ICM20602_H_
#include "sm_types.h"
#include "sm_hal_spi.h"

#define ICM20602_SPI_SLOW_HZ    1000000u   /* ghi thanh ghi cấu hình */
#define ICM20602_SPI_FAST_HZ    8000000u   /* đọc dữ liệu (max 10 MHz) */

typedef struct {
    sm_hal_spi_t *spi;
    bool fast_ok;           /* platform đổi được tốc độ */
} icm20602_t;

typedef struct {
    float gyro_dps[3];      /* X, Y, Z */
    float acc_g[3];
    float temp_c;
} icm20602_data_t;

/* gyro_dlpf_cfg -> CONFIG[2:0], accel_dlpf_cfg -> ACCEL_CONFIG2[2:0].
 * Trả SM_OK, SM_ERR (WHO_AM_I sai / đọc lại cấu hình sai). */
int32_t icm20602_init(icm20602_t *dev, sm_hal_spi_t *spi,
                      uint8_t gyro_dlpf_cfg, uint8_t accel_dlpf_cfg);

/* Đọc burst 14 byte. */
int32_t icm20602_read(icm20602_t *dev, icm20602_data_t *out);

#endif /* SDK_DRIVERS_ICM20602_H_ */
