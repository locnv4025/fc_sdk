/*
 * bmp388.c — xem bmp388.h
 */
#include "bmp388.h"
#include "sm_hal_sys.h"
#include <math.h>

#define REG_CHIP_ID     0x00
#define REG_ERR         0x02
#define REG_STATUS      0x03
#define REG_DATA_0      0x04
#define REG_PWR_CTRL    0x1B
#define REG_OSR         0x1C
#define REG_ODR         0x1D
#define REG_CONFIG      0x1F
#define REG_CALIB       0x31
#define REG_CMD         0x7E

#define BMP388_ID       0x50
#define CMD_SOFTRESET   0xB6
#define STATUS_DRDY_P   0x20
#define ERR_MASK        0x07

#define SPI_TIMEOUT_MS  2u

static int32_t reg_write(bmp388_t *dev, uint8_t reg, uint8_t val)
{
    const uint8_t tx[2] = { (uint8_t)(reg & 0x7Fu), val };
    return sm_hal_spi_transfer(dev->spi, tx, NULL, 2u, SPI_TIMEOUT_MS);
}

/* SPI read của BMP388 có 1 byte dummy sau địa chỉ. */
static int32_t reg_read(bmp388_t *dev, uint8_t reg, uint8_t *data, uint8_t len)
{
    uint8_t tx[2u + 24u] = { (uint8_t)(reg | 0x80u) };
    uint8_t rx[2u + 24u];
    if (len > 24u) {
        return SM_ERR_PARAM;
    }
    if (sm_hal_spi_transfer(dev->spi, tx, rx, 2u + len, SPI_TIMEOUT_MS) != SM_OK) {
        return SM_ERR;
    }
    memcpy(data, &rx[2], len);
    return SM_OK;
}

static void parse_calib(bmp388_calib_t *c, const uint8_t *d)
{
    const uint16_t t1 = (uint16_t)(d[1] << 8 | d[0]);
    const uint16_t t2 = (uint16_t)(d[3] << 8 | d[2]);
    const int8_t   t3 = (int8_t)d[4];
    const int16_t  p1 = (int16_t)(d[6] << 8 | d[5]);
    const int16_t  p2 = (int16_t)(d[8] << 8 | d[7]);
    const int8_t   p3 = (int8_t)d[9];
    const int8_t   p4 = (int8_t)d[10];
    const uint16_t p5 = (uint16_t)(d[12] << 8 | d[11]);
    const uint16_t p6 = (uint16_t)(d[14] << 8 | d[13]);
    const int8_t   p7 = (int8_t)d[15];
    const int8_t   p8 = (int8_t)d[16];
    const int16_t  p9 = (int16_t)(d[18] << 8 | d[17]);
    const int8_t   p10 = (int8_t)d[19];
    const int8_t   p11 = (int8_t)d[20];

    c->t1 = (float)t1 / 0.00390625f;
    c->t2 = (float)t2 / 1073741824.0f;
    c->t3 = (float)t3 / 281474976710656.0f;
    c->p1 = ((float)p1 - 16384.0f) / 1048576.0f;
    c->p2 = ((float)p2 - 16384.0f) / 536870912.0f;
    c->p3 = (float)p3 / 4294967296.0f;
    c->p4 = (float)p4 / 137438953472.0f;
    c->p5 = (float)p5 / 0.125f;
    c->p6 = (float)p6 / 64.0f;
    c->p7 = (float)p7 / 256.0f;
    c->p8 = (float)p8 / 32768.0f;
    c->p9 = (float)p9 / 281474976710656.0f;
    c->p10 = (float)p10 / 281474976710656.0f;
    c->p11 = (float)p11 / 36893488147419103232.0f;
}

static float comp_temp(bmp388_t *dev, uint32_t raw)
{
    const float d1 = (float)raw - dev->cal.t1;
    const float d2 = d1 * dev->cal.t2;
    dev->t_lin = d2 + d1 * d1 * dev->cal.t3;
    return dev->t_lin;
}

static float comp_press(const bmp388_t *dev, uint32_t raw)
{
    const bmp388_calib_t *c = &dev->cal;
    const float t = dev->t_lin;
    const float r = (float)raw;

    const float o1 = c->p5 + c->p6 * t + c->p7 * t * t + c->p8 * t * t * t;
    const float o2 = r * (c->p1 + c->p2 * t + c->p3 * t * t + c->p4 * t * t * t);
    const float d3 = r * r * (c->p9 + c->p10 * t);
    const float d4 = d3 + r * r * r * c->p11;
    return o1 + o2 + d4;
}

int32_t bmp388_init(bmp388_t *dev, sm_hal_spi_t *spi)
{
    if (!dev || !spi) {
        return SM_ERR_PARAM;
    }
    dev->spi = spi;
    sm_hal_spi_set_speed(spi, BMP388_SPI_HZ);

    uint8_t id = 0u;
    reg_read(dev, REG_CHIP_ID, &id, 1u);            /* cạnh CS đầu: chuyển sang SPI */
    reg_write(dev, REG_CMD, CMD_SOFTRESET);
    sm_hal_sys_delay_ms(10u);
    reg_read(dev, REG_CHIP_ID, &id, 1u);            /* reset đưa về I2C, chuyển lại */
    if (reg_read(dev, REG_CHIP_ID, &id, 1u) != SM_OK || id != BMP388_ID) {
        return SM_ERR;
    }

    uint8_t cal[21];
    if (reg_read(dev, REG_CALIB, cal, sizeof(cal)) != SM_OK) {
        return SM_ERR;
    }
    parse_calib(&dev->cal, cal);

    reg_write(dev, REG_OSR, 0x03u);                 /* press x8, temp x1 */
    reg_write(dev, REG_ODR, 0x02u);                 /* 200/4 = 50 Hz */
    reg_write(dev, REG_CONFIG, (uint8_t)(0x02u << 1));  /* IIR coef 3 */
    reg_write(dev, REG_PWR_CTRL, 0x33u);            /* normal, press + temp */
    sm_hal_sys_delay_ms(50u);

    uint8_t err = 0u;
    if (reg_read(dev, REG_ERR, &err, 1u) != SM_OK || (err & ERR_MASK) != 0u) {
        return SM_ERR;
    }
    dev->t_lin = 0.0f;
    return SM_OK;
}

int32_t bmp388_poll(bmp388_t *dev, float *pressure_pa, float *temp_c)
{
    uint8_t d[7];                                    /* STATUS + 6 byte data */
    if (reg_read(dev, REG_STATUS, d, sizeof(d)) != SM_OK) {
        return SM_ERR;
    }
    if ((d[0] & STATUS_DRDY_P) == 0u) {
        return 0;
    }
    const uint32_t rp = (uint32_t)d[3] << 16 | (uint32_t)d[2] << 8 | d[1];
    const uint32_t rt = (uint32_t)d[6] << 16 | (uint32_t)d[5] << 8 | d[4];
    const float t = comp_temp(dev, rt);
    const float p = comp_press(dev, rp);
    if (temp_c) {
        *temp_c = t;
    }
    if (pressure_pa) {
        *pressure_pa = p;
    }
    return 1;
}

float bmp388_altitude_m(float pressure_pa, float sea_level_hpa)
{
    return 44330.0f * (1.0f - powf((pressure_pa * 0.01f) / sea_level_hpa, 0.1903f));
}
