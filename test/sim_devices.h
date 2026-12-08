/* sim_devices.h — mô phỏng ICM-20602 và BMP388 ở mức thanh ghi SPI. */
#ifndef TEST_SIM_DEVICES_H
#define TEST_SIM_DEVICES_H

#include "sm_hal_host.h"

typedef struct {
    uint8_t regs[128];
    bool fail;              /* trả toàn 0xFF như bus đứt */
} sim_icm_t;

typedef struct {
    uint8_t regs[128];
    uint32_t polls;
    uint32_t drdy_every;    /* số lần poll STATUS giữa 2 mẫu mới */
} sim_bmp_t;

void    sim_icm_init(sim_icm_t *d);
void    sim_icm_set(sim_icm_t *d, float ax_g, float ay_g, float az_g,
                    float gx_dps, float gy_dps, float gz_dps);
int32_t sim_icm_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t len);

void    sim_bmp_init(sim_bmp_t *d, uint32_t drdy_every);
/* Áp suất (Pa) với bộ calib giả: P = raw * 0.0125 */
void    sim_bmp_set_pressure(sim_bmp_t *d, float pa);
int32_t sim_bmp_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t len);

#endif
