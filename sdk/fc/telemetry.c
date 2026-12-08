/* telemetry.c — xem telemetry.h */
#include "telemetry.h"

static sm_hal_uart_t *s_uart;
static char     s_rx[TLM_RX_MAX];
static size_t   s_rx_len;
static bool     s_rx_overflow;
static bool     s_rx_binary;
static uint32_t s_drops;

void tlm_init(sm_hal_uart_t *uart)
{
    s_uart = uart;
    s_rx_len = 0;
    s_rx_overflow = false;
    s_rx_binary = false;
    s_drops = 0;
}

uint32_t tlm_drop_count(void)
{
    return s_drops;
}

void tlm_feed_rx(const uint8_t *data, size_t len,
                 tlm_line_handler_t handler, void *arg)
{
    for (size_t i = 0; i < len; i++) {
        const uint8_t c = data[i];
        if (c == '\n' || c == '\r') {
            if (s_rx_len > 0 && !s_rx_overflow && !s_rx_binary && handler) {
                s_rx[s_rx_len] = '\0';
                handler(s_rx, arg);
            }
            s_rx_len = 0;
            s_rx_overflow = false;
            s_rx_binary = false;
        } else if (c < 0x20u || c > 0x7Eu) {
            s_rx_binary = true;            /* byte nhị phân: bỏ cả dòng */
        } else if (s_rx_len < sizeof(s_rx) - 1u) {
            s_rx[s_rx_len++] = (char)c;
        } else {
            s_rx_overflow = true;          /* bỏ dòng quá dài */
        }
    }
}

void tlm_poll_rx(tlm_line_handler_t handler, void *arg)
{
    if (!s_uart) {
        return;
    }
    uint8_t chunk[32];
    int32_t n;
    while ((n = sm_hal_uart_read(s_uart, chunk, sizeof(chunk))) > 0) {
        tlm_feed_rx(chunk, (size_t)n, handler, arg);
    }
}

void tlm_line_begin(tlm_line_t *l)
{
    l->len = 0;
    l->overflow = false;
}

void tlm_line_char(tlm_line_t *l, char c)
{
    if (l->len < TLM_LINE_MAX - 1u) {      /* chừa chỗ cho '\n' */
        l->buf[l->len++] = c;
    } else {
        l->overflow = true;
    }
}

void tlm_line_str(tlm_line_t *l, const char *s)
{
    while (*s) {
        tlm_line_char(l, *s++);
    }
}

void tlm_line_uint(tlm_line_t *l, uint32_t v)
{
    char tmp[10];
    int n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v && n < (int)sizeof(tmp));
    while (n) {
        tlm_line_char(l, tmp[--n]);
    }
}

void tlm_line_int(tlm_line_t *l, int32_t v)
{
    if (v < 0) {
        tlm_line_char(l, '-');
        tlm_line_uint(l, (uint32_t)(-(v + 1)) + 1u);
    } else {
        tlm_line_uint(l, (uint32_t)v);
    }
}

void tlm_line_float(tlm_line_t *l, float v, uint8_t decimals)
{
    static const uint32_t pow10[] = { 1u, 10u, 100u, 1000u, 10000u };
    if (decimals > 4u) {
        decimals = 4u;
    }
    if (v != v) {
        tlm_line_str(l, "nan");
        return;
    }
    const bool neg = (v < 0.0f);
    float a = neg ? -v : v;
    const float scaled = a * (float)pow10[decimals] + 0.5f;
    if (scaled >= 4.0e9f) {
        tlm_line_str(l, neg ? "-ovf" : "ovf");
        return;
    }
    const uint32_t iv = (uint32_t)scaled;
    const uint32_t ip = iv / pow10[decimals];
    uint32_t fp = iv % pow10[decimals];

    if (neg && iv != 0u) {
        tlm_line_char(l, '-');
    }
    tlm_line_uint(l, ip);
    if (decimals) {
        tlm_line_char(l, '.');
        char tmp[4];
        for (int i = (int)decimals - 1; i >= 0; i--) {
            tmp[i] = (char)('0' + (fp % 10u));
            fp /= 10u;
        }
        for (uint8_t i = 0; i < decimals; i++) {
            tlm_line_char(l, tmp[i]);
        }
    }
}

bool tlm_line_send(tlm_line_t *l)
{
    if (!s_uart) {
        return false;
    }
    if (l->overflow) {
        s_drops++;
        return false;
    }
    l->buf[l->len++] = '\n';
    const int32_t free_bytes = sm_hal_uart_tx_free(s_uart);
    if (free_bytes < 0 || (size_t)free_bytes < l->len) {
        s_drops++;
        return false;
    }
    const int32_t n = sm_hal_uart_write(s_uart, (const uint8_t *)l->buf, (uint32_t)l->len);
    if (n != (int32_t)l->len) {
        s_drops++;
        return false;
    }
    return true;
}

bool tlm_send_text(const char *s)
{
    tlm_line_t l;
    tlm_line_begin(&l);
    tlm_line_str(&l, s);
    return tlm_line_send(&l);
}
