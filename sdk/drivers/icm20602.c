/*
 * icm20602.c — xem icm20602.h
 */
#include "icm20602.h"
#include "sm_hal_system.h"
#include "sm_hal_delay.h"

#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_CONFIG2   0x1D
#define REG_ACCEL_XOUT_H    0x3B
#define REG_SIGPATH_RESET   0x68
#define REG_USER_CTRL       0x6A
#define REG_PWR_MGMT_1      0x6B
#define REG_PWR_MGMT_2      0x6C
#define REG_WHO_AM_I        0x75

#define ICM20602_WHOAMI     0x12

#define GYRO_FS_500DPS      0x08
#define ACCEL_FS_8G         0x10
#define GYRO_LSB_PER_DPS    65.5f
#define ACCEL_LSB_PER_G     4096.0f

#define SPI_TIMEOUT_MS      2u

static int32_t reg_write(icm20602_t *dev, uint8_t reg, uint8_t val)
{
    const uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    const int32_t r = sm_hal_spi_transfer(dev->spi, tx, NULL, 2u, SPI_TIMEOUT_MS);
    sm_hal_delay_us(20u);
    return r;
}

static int32_t reg_read(icm20602_t *dev, uint8_t reg, uint8_t *val)
{
    const uint8_t tx[2] = { (uint8_t)(reg | 0x80u), 0x00u };
    uint8_t rx[2] = { 0u, 0u };
    const int32_t r = sm_hal_spi_transfer(dev->spi, tx, rx, 2u, SPI_TIMEOUT_MS);
    *val = rx[1];
    return r;
}

static int32_t write_verify(icm20602_t *dev, uint8_t reg, uint8_t val)
{
    uint8_t rb = 0u;
    if (reg_write(dev, reg, val) != SM_OK) {
        return SM_ERR;
    }
    if (reg_read(dev, reg, &rb) != SM_OK || rb != val) {
        return SM_ERR;
    }
    return SM_OK;
}

int32_t icm20602_init(icm20602_t *dev, sm_hal_spi_t *spi,
                      uint8_t gyro_dlpf_cfg, uint8_t accel_dlpf_cfg)
{
    if (!dev || !spi) {
        return SM_ERR_PARAM;
    }
    dev->spi = spi;
    sm_hal_spi_set_speed(spi, ICM20602_SPI_SLOW_HZ);

    reg_write(dev, REG_PWR_MGMT_1, 0x80u);          /* device reset */
    sm_hal_delay_ms(100u);
    reg_write(dev, REG_SIGPATH_RESET, 0x03u);       /* accel + temp path */
    sm_hal_delay_ms(100u);
    reg_write(dev, REG_USER_CTRL, 0x10u);           /* giữ như V1 */
    reg_write(dev, REG_PWR_MGMT_1, 0x01u);          /* clock PLL */
    reg_write(dev, REG_PWR_MGMT_2, 0x00u);          /* bật mọi trục */
    sm_hal_delay_ms(20u);

    uint8_t who = 0u;
    if (reg_read(dev, REG_WHO_AM_I, &who) != SM_OK || who != ICM20602_WHOAMI) {
        return SM_ERR;
    }

    if (write_verify(dev, REG_SMPLRT_DIV, 0x00u) != SM_OK ||
        write_verify(dev, REG_CONFIG, (uint8_t)(gyro_dlpf_cfg & 0x07u)) != SM_OK ||
        write_verify(dev, REG_GYRO_CONFIG, GYRO_FS_500DPS) != SM_OK ||
        write_verify(dev, REG_ACCEL_CONFIG, ACCEL_FS_8G) != SM_OK ||
        write_verify(dev, REG_ACCEL_CONFIG2, (uint8_t)(accel_dlpf_cfg & 0x07u)) != SM_OK) {
        return SM_ERR;
    }
    sm_hal_delay_ms(20u);

    dev->fast_ok = (sm_hal_spi_set_speed(spi, ICM20602_SPI_FAST_HZ) == SM_OK);
    return SM_OK;
}

static inline int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

int32_t icm20602_read(icm20602_t *dev, icm20602_data_t *out)
{
    uint8_t tx[15] = { (uint8_t)(REG_ACCEL_XOUT_H | 0x80u) };
    uint8_t rx[15];

    if (sm_hal_spi_transfer(dev->spi, tx, rx, sizeof(tx), SPI_TIMEOUT_MS) != SM_OK) {
        return SM_ERR;
    }
    const uint8_t *b = &rx[1];

    out->acc_g[0] = (float)be16(&b[0]) / ACCEL_LSB_PER_G;
    out->acc_g[1] = (float)be16(&b[2]) / ACCEL_LSB_PER_G;
    out->acc_g[2] = (float)be16(&b[4]) / ACCEL_LSB_PER_G;
    out->temp_c   = (float)be16(&b[6]) / 326.8f + 25.0f;
    out->gyro_dps[0] = (float)be16(&b[8]) / GYRO_LSB_PER_DPS;
    out->gyro_dps[1] = (float)be16(&b[10]) / GYRO_LSB_PER_DPS;
    out->gyro_dps[2] = (float)be16(&b[12]) / GYRO_LSB_PER_DPS;

    /* Bus treo/đứt dây thường trả toàn 0x00 hoặc 0xFF. */
    bool all_same = true;
    for (int i = 1; i < 14; i++) {
        if (b[i] != b[0]) {
            all_same = false;
            break;
        }
    }
    if (all_same && (b[0] == 0x00u || b[0] == 0xFFu)) {
        return SM_ERR;
    }
    return SM_OK;
}
