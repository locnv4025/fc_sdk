/* sim_devices.c — xem sim_devices.h */
#include "sim_devices.h"

static void put16(uint8_t *p, int32_t v)
{
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    p[0] = (uint8_t)(((uint16_t)(int16_t)v) >> 8);
    p[1] = (uint8_t)((uint16_t)(int16_t)v & 0xFFu);
}

void sim_icm_init(sim_icm_t *d)
{
    memset(d, 0, sizeof(*d));
    d->regs[0x75] = 0x12;
}

void sim_icm_set(sim_icm_t *d, float ax, float ay, float az,
                 float gx, float gy, float gz)
{
    put16(&d->regs[0x3B], (int32_t)(ax * 4096.0f));
    put16(&d->regs[0x3D], (int32_t)(ay * 4096.0f));
    put16(&d->regs[0x3F], (int32_t)(az * 4096.0f));
    put16(&d->regs[0x41], 0);
    put16(&d->regs[0x43], (int32_t)(gx * 65.5f));
    put16(&d->regs[0x45], (int32_t)(gy * 65.5f));
    put16(&d->regs[0x47], (int32_t)(gz * 65.5f));
}

int32_t sim_icm_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t len)
{
    sim_icm_t *d = (sim_icm_t *)ctx;
    if (d->fail) {
        memset(rx, 0xFF, len);
        return SM_OK;
    }
    const uint8_t reg = tx[0] & 0x7Fu;
    rx[0] = 0;
    if (tx[0] & 0x80u) {
        for (uint32_t i = 1; i < len; i++) {
            rx[i] = d->regs[(reg + i - 1u) & 0x7Fu];
        }
    } else if (len >= 2u) {
        if (reg == 0x6B && (tx[1] & 0x80u)) {          /* device reset */
            uint8_t keep[14];
            memcpy(keep, &d->regs[0x3B], sizeof(keep));
            memset(d->regs, 0, sizeof(d->regs));
            memcpy(&d->regs[0x3B], keep, sizeof(keep));
            d->regs[0x75] = 0x12;
        } else if (reg != 0x75) {
            d->regs[reg] = tx[1];
        }
    }
    return SM_OK;
}

void sim_bmp_init(sim_bmp_t *d, uint32_t drdy_every)
{
    memset(d, 0, sizeof(*d));
    d->drdy_every = drdy_every ? drdy_every : 1u;
    d->regs[0x00] = 0x50;
    /* calib: P1 = 29491 -> p1 = 0.0125, P2 = 16384 -> p2 = 0, còn lại 0 */
    d->regs[0x31 + 5] = 0x33;
    d->regs[0x31 + 6] = 0x73;
    d->regs[0x31 + 7] = 0x00;
    d->regs[0x31 + 8] = 0x40;
    sim_bmp_set_pressure(d, 101325.0f);
}

void sim_bmp_set_pressure(sim_bmp_t *d, float pa)
{
    const uint32_t raw = (uint32_t)(pa / 0.0125f);
    d->regs[0x04] = (uint8_t)(raw & 0xFFu);
    d->regs[0x05] = (uint8_t)((raw >> 8) & 0xFFu);
    d->regs[0x06] = (uint8_t)((raw >> 16) & 0xFFu);
}

int32_t sim_bmp_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t len)
{
    sim_bmp_t *d = (sim_bmp_t *)ctx;
    const uint8_t reg = tx[0] & 0x7Fu;
    memset(rx, 0, len);
    if (tx[0] & 0x80u) {
        if (reg == 0x03) {
            d->polls++;
            d->regs[0x03] = (d->polls % d->drdy_every == 0u) ? 0x30u : 0x10u;
        }
        for (uint32_t i = 2; i < len; i++) {
            rx[i] = d->regs[(reg + i - 2u) & 0x7Fu];
        }
    } else if (len >= 2u) {
        d->regs[reg] = tx[1];
    }
    return SM_OK;
}
