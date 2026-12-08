/*
 * sm_hal_host.c — cài đặt mọi sm_hal_* cho PC (unit test).
 */
#include "sm_hal_host.h"
#include "sm_hal_sys.h"
#include "sm_hal_time.h"
#include "sm_hal_capture.h"
#include "sm_ringbuf.h"

/* ================= sys ================= */

static uint32_t s_now_us;

int32_t sm_hal_sys_init(void *_tick_handle) { (void)_tick_handle; s_now_us = 0; return SM_OK; }
uint32_t sm_hal_sys_get_us(void) { return s_now_us; }
uint32_t sm_hal_sys_get_ms(void) { return s_now_us / 1000u; }
void sm_hal_sys_delay_ms(uint32_t _ms) { s_now_us += _ms * 1000u; }
void sm_hal_sys_delay_us(uint32_t _us) { s_now_us += _us; }
void host_sys_set_us(uint32_t us) { s_now_us = us; }
void host_sys_advance_us(uint32_t us) { s_now_us += us; }

/* ================= io ================= */

typedef struct {
    uint16_t pin;
    int32_t level;
} host_io_t;
SM_POOL_DEFINE(host_io_t, io, 16)

sm_hal_io_t* sm_hal_io_init(void* _handle, uint16_t _pin)
{
    (void)_handle;
    host_io_t *p = io_alloc();
    if (p) {
        p->pin = _pin;
    }
    return p;
}
int32_t sm_hal_io_deinit(sm_hal_io_t* _this) { io_free(_this); return SM_OK; }
int32_t sm_hal_io_read(sm_hal_io_t* _this) { return _this ? ((host_io_t*)_this)->level : SM_ERR; }
int32_t sm_hal_io_write(sm_hal_io_t* _this, sm_hal_io_status_t _s)
{
    if (!_this) return SM_ERR_PARAM;
    ((host_io_t*)_this)->level = (int32_t)_s;
    return SM_OK;
}
int32_t sm_hal_io_open(sm_hal_io_t* _this, sm_hal_io_mode_t _m) { (void)_m; return _this ? SM_OK : SM_ERR_PARAM; }
int32_t sm_hal_io_close(sm_hal_io_t* _this) { return _this ? SM_OK : SM_ERR_PARAM; }
int32_t host_io_get(sm_hal_io_t *io) { return io ? ((host_io_t*)io)->level : -1; }

/* ================= spi ================= */

typedef struct {
    host_spi_bus_t *bus;
    sm_hal_io_t *cs;
    uint32_t hz;
} host_spi_t;
SM_POOL_DEFINE(host_spi_t, spi, 4)

sm_hal_spi_t* sm_hal_spi_init(void* _bus, sm_hal_io_t* _cs, sm_hal_spi_mode_t _mode, uint32_t _hz)
{
    (void)_mode;
    if (!_bus) return NULL;
    host_spi_t *p = spi_alloc();
    if (!p) return NULL;
    p->bus = (host_spi_bus_t*)_bus;
    p->cs = _cs;
    p->hz = _hz;
    if (_cs) {
        sm_hal_io_open(_cs, SM_HAL_IO_OUTPUT_PP);
        sm_hal_io_write(_cs, SM_HAL_IO_SET);
    }
    return p;
}
int32_t sm_hal_spi_deinit(sm_hal_spi_t* _this) { spi_free(_this); return SM_OK; }
int32_t sm_hal_spi_set_speed(sm_hal_spi_t* _this, uint32_t _hz)
{
    if (!_this) return SM_ERR_PARAM;
    ((host_spi_t*)_this)->hz = _hz;
    return SM_OK;
}
int32_t sm_hal_spi_transfer(sm_hal_spi_t* _this, const uint8_t* _tx, uint8_t* _rx,
                            uint32_t _len, uint32_t _timeout_ms)
{
    (void)_timeout_ms;
    host_spi_t *p = (host_spi_t*)_this;
    if (!p || !_tx) return SM_ERR_PARAM;
    uint8_t dummy[64];
    if (!_rx) {
        if (_len > sizeof(dummy)) return SM_ERR_PARAM;
        _rx = dummy;
    }
    return p->bus->xfer(p->bus->ctx, _tx, _rx, _len);
}

/* ================= uart ================= */

typedef struct {
    sm_ringbuf_t tx, rx;
    uint8_t tx_mem[1024];
    uint8_t rx_mem[256];
    bool started;
} host_uart_t;
SM_POOL_DEFINE(host_uart_t, uart, 4)

sm_hal_uart_t* sm_hal_uart_init(void* _h, uint32_t _baud, uint8_t _sb, uint8_t _db)
{
    (void)_h; (void)_baud; (void)_sb; (void)_db;
    host_uart_t *u = uart_alloc();
    if (!u) return NULL;
    sm_ringbuf_init(&u->tx, u->tx_mem, sizeof(u->tx_mem));
    sm_ringbuf_init(&u->rx, u->rx_mem, sizeof(u->rx_mem));
    return u;
}
int32_t sm_hal_uart_deinit(sm_hal_uart_t* _this) { uart_free(_this); return SM_OK; }
int32_t sm_hal_uart_start(sm_hal_uart_t* _this) { ((host_uart_t*)_this)->started = true; return SM_OK; }
int32_t sm_hal_uart_stop(sm_hal_uart_t* _this) { ((host_uart_t*)_this)->started = false; return SM_OK; }
int32_t sm_hal_uart_write(sm_hal_uart_t* _this, const uint8_t* d, uint32_t n)
{
    return (int32_t)sm_ringbuf_write(&((host_uart_t*)_this)->tx, d, n);
}
int32_t sm_hal_uart_read(sm_hal_uart_t* _this, uint8_t* d, uint32_t n)
{
    return (int32_t)sm_ringbuf_read(&((host_uart_t*)_this)->rx, d, n);
}
int32_t sm_hal_uart_tx_free(sm_hal_uart_t* _this)
{
    return (int32_t)sm_ringbuf_free(&((host_uart_t*)_this)->tx);
}
int32_t sm_hal_uart_set_rx_cb(sm_hal_uart_t* _this, sm_hal_uart_rx_irq_fn_t _cb, void* _arg)
{ (void)_this; (void)_cb; (void)_arg; return SM_ERR_UNSUPPORTED; }
int32_t sm_hal_uart_set_tx_cb(sm_hal_uart_t* _this, sm_hal_uart_tx_irq_fn_t _cb, void* _arg)
{ (void)_this; (void)_cb; (void)_arg; return SM_ERR_UNSUPPORTED; }
void sm_hal_uart_rx_irq(sm_hal_uart_t* _this) { (void)_this; }
void sm_hal_uart_tx_irq(sm_hal_uart_t* _this) { (void)_this; }
int32_t sm_hal_uart_set_baud_rate(sm_hal_uart_t* _this, uint32_t _baud) { (void)_this; (void)_baud; return SM_OK; }

uint32_t host_uart_inject_rx(sm_hal_uart_t *u, const uint8_t *data, uint32_t len)
{
    return sm_ringbuf_write(&((host_uart_t*)u)->rx, data, len);
}
uint32_t host_uart_take_tx(sm_hal_uart_t *u, uint8_t *data, uint32_t max_len)
{
    return sm_ringbuf_read(&((host_uart_t*)u)->tx, data, max_len);
}

/* ================= pwm ================= */

typedef struct {
    uint32_t pulse[4];
    uint8_t n;
    bool running;
    float max_duty, min_duty;
    uint32_t freq;
} host_pwm_t;
SM_POOL_DEFINE(host_pwm_t, pwm, 4)

sm_hal_pwm_t* sm_hal_pwm_init(void* _h, uint32_t _clk, float _max, float _min)
{
    (void)_h; (void)_clk;
    host_pwm_t *p = pwm_alloc();
    if (p) { p->max_duty = _max; p->min_duty = _min; p->freq = 250; }
    return p;
}
int32_t sm_hal_pwm_deinit(sm_hal_pwm_t* _this) { pwm_free(_this); return SM_OK; }
int32_t sm_hal_pwm_add_channel(sm_hal_pwm_t* _this, uint32_t _ch)
{
    (void)_ch;
    host_pwm_t *p = (host_pwm_t*)_this;
    if (!p || p->n >= 4) return SM_ERR;
    return p->n++;
}
int32_t sm_hal_pwm_start(sm_hal_pwm_t* _this) { ((host_pwm_t*)_this)->running = true; return SM_OK; }
int32_t sm_hal_pwm_stop(sm_hal_pwm_t* _this) { ((host_pwm_t*)_this)->running = false; return SM_OK; }
int32_t sm_hal_pwm_set_frequency(sm_hal_pwm_t* _this, uint32_t f) { ((host_pwm_t*)_this)->freq = f; return SM_OK; }
int32_t sm_hal_pwm_set_deadtime(sm_hal_pwm_t* _this, uint32_t ns) { (void)_this; (void)ns; return SM_ERR_UNSUPPORTED; }
int32_t sm_hal_pwm_set_duty(sm_hal_pwm_t* _this, uint8_t i, float duty)
{
    host_pwm_t *p = (host_pwm_t*)_this;
    if (!p || i >= p->n) return SM_ERR_PARAM;
    duty = SAT(duty, p->max_duty, p->min_duty);
    p->pulse[i] = (uint32_t)(duty * 1000000.0f / (float)p->freq);
    return SM_OK;
}
int32_t sm_hal_pwm_set_pulse_us(sm_hal_pwm_t* _this, uint8_t i, uint32_t us)
{
    host_pwm_t *p = (host_pwm_t*)_this;
    if (!p || i >= p->n) return SM_ERR_PARAM;
    p->pulse[i] = us;
    return SM_OK;
}
uint32_t host_pwm_get_pulse_us(sm_hal_pwm_t *p, uint8_t i) { return ((host_pwm_t*)p)->pulse[i]; }
bool host_pwm_running(sm_hal_pwm_t *p) { return ((host_pwm_t*)p)->running; }

/* ================= dshot ================= */

typedef struct {
    uint16_t frame[SM_HAL_DSHOT_CH_MAX];
    uint8_t n;
    bool running;
    uint32_t writes;
} host_dshot_t;
SM_POOL_DEFINE(host_dshot_t, dshot, 2)

sm_hal_dshot_t* sm_hal_dshot_init(void* _h, uint32_t _clk, uint32_t _rate)
{
    (void)_h; (void)_clk;
    return (_rate == 0u) ? NULL : dshot_alloc();
}
int32_t sm_hal_dshot_deinit(sm_hal_dshot_t* _this) { dshot_free(_this); return SM_OK; }
int32_t sm_hal_dshot_add_channel(sm_hal_dshot_t* _this, uint32_t _ch)
{
    (void)_ch;
    host_dshot_t *p = (host_dshot_t*)_this;
    if (!p || p->n >= SM_HAL_DSHOT_CH_MAX) return SM_ERR_NO_MEM;
    return p->n++;
}
int32_t sm_hal_dshot_start(sm_hal_dshot_t* _this)
{
    host_dshot_t *p = (host_dshot_t*)_this;
    if (!p || p->n == 0u) return SM_ERR_PARAM;
    p->running = true;
    return SM_OK;
}
int32_t sm_hal_dshot_stop(sm_hal_dshot_t* _this) { ((host_dshot_t*)_this)->running = false; return SM_OK; }
int32_t sm_hal_dshot_write(sm_hal_dshot_t* _this, const uint16_t* _frames, uint8_t _count)
{
    host_dshot_t *p = (host_dshot_t*)_this;
    if (!p || !_frames) return SM_ERR_PARAM;
    if (!p->running) return SM_ERR;
    if (_count != p->n) return SM_ERR_PARAM;
    memcpy(p->frame, _frames, (size_t)_count * sizeof(uint16_t));
    p->writes++;
    return SM_OK;
}
bool sm_hal_dshot_busy(sm_hal_dshot_t* _this) { (void)_this; return false; }
uint16_t host_dshot_get_frame(sm_hal_dshot_t *d, uint8_t i) { return ((host_dshot_t*)d)->frame[i]; }
bool host_dshot_running(sm_hal_dshot_t *d) { return ((host_dshot_t*)d)->running; }
uint32_t host_dshot_writes(sm_hal_dshot_t *d) { return ((host_dshot_t*)d)->writes; }

/* ================= adc ================= */

typedef struct {
    int32_t mv[4];
    uint8_t n;
} host_adc_t;
SM_POOL_DEFINE(host_adc_t, adc, 2)

sm_hal_adc_t* sm_hal_adc_init(void* _h, uint32_t _vref) { (void)_h; (void)_vref; return adc_alloc(); }
int32_t sm_hal_adc_deinit(sm_hal_adc_t* _this) { adc_free(_this); return SM_OK; }
int32_t sm_hal_adc_add_channel(sm_hal_adc_t* _this, uint32_t _ch)
{
    (void)_ch;
    host_adc_t *a = (host_adc_t*)_this;
    if (!a || a->n >= 4) return SM_ERR;
    return a->n++;
}
int32_t sm_hal_adc_start(sm_hal_adc_t* _this) { return _this ? SM_OK : SM_ERR_PARAM; }
int32_t sm_hal_adc_read_mv(sm_hal_adc_t* _this, uint8_t i)
{
    host_adc_t *a = (host_adc_t*)_this;
    return (a && i < a->n) ? a->mv[i] : SM_ERR_PARAM;
}
void host_adc_set_mv(sm_hal_adc_t *a, uint8_t i, int32_t mv) { ((host_adc_t*)a)->mv[i] = mv; }

/* ================= timer / capture (không dùng trong test) ================= */

sm_hal_timer_t* sm_hal_timer_init(void* h, int32_t irq, uint8_t prio) { (void)h; (void)irq; (void)prio; return NULL; }
int32_t sm_hal_timer_deinit(sm_hal_timer_t* t) { (void)t; return SM_OK; }
int32_t sm_hal_timer_set_frequency(sm_hal_timer_t* t, uint32_t f) { (void)t; (void)f; return SM_OK; }
int32_t sm_hal_timer_set_cnt_clock(sm_hal_timer_t* t, uint32_t c) { (void)t; (void)c; return SM_OK; }
int32_t sm_hal_timer_start(sm_hal_timer_t* t) { (void)t; return SM_OK; }
int32_t sm_hal_timer_stop(sm_hal_timer_t* t) { (void)t; return SM_OK; }
void sm_hal_timer_irq(sm_hal_timer_t* t) { (void)t; }
int32_t sm_hal_timer_set_callback(sm_hal_timer_t* t, sm_hal_timer_cb_fn_t cb, void* a) { (void)t; (void)cb; (void)a; return SM_OK; }

sm_hal_capture_t* sm_hal_capture_init(void* h, uint32_t ch, sm_hal_capture_edge_t e) { (void)h; (void)ch; (void)e; return NULL; }
int32_t sm_hal_capture_deinit(sm_hal_capture_t* c) { (void)c; return SM_OK; }
int32_t sm_hal_capture_set_callback(sm_hal_capture_t* c, sm_hal_capture_cb_fn_t cb, void* a) { (void)c; (void)cb; (void)a; return SM_OK; }
int32_t sm_hal_capture_start(sm_hal_capture_t* c) { (void)c; return SM_OK; }
int32_t sm_hal_capture_stop(sm_hal_capture_t* c) { (void)c; return SM_OK; }
void sm_hal_capture_irq(sm_hal_capture_t* c) { (void)c; }
