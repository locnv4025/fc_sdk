/* telemetry.h — truyền dòng text qua sm_hal_uart, không chặn.
 *
 *  - Chỉ gửi NGUYÊN dòng: thiếu chỗ trong ring TX thì bỏ cả dòng và
 *    tăng bộ đếm drop (V1 có thể làm Serial.print chặn vòng lặp).
 *  - Không dùng printf/%f (tránh -u _printf_float và double).
 *  - Nhận: gom byte thành dòng kết thúc '\n' hoặc '\r', gọi handler. */
#ifndef FC_TELEMETRY_H
#define FC_TELEMETRY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "sm_hal_uart.h"

#define TLM_LINE_MAX   112
#define TLM_RX_MAX     64

typedef struct {
    char   buf[TLM_LINE_MAX];
    size_t len;
    bool   overflow;
} tlm_line_t;

typedef void (*tlm_line_handler_t)(char *line, void *arg);

/* uart có thể NULL: mọi hàm thành no-op. */
void     tlm_init(sm_hal_uart_t *uart);
/* Đọc hết byte đang có, gọi handler cho mỗi dòng hoàn chỉnh. */
void     tlm_poll_rx(tlm_line_handler_t handler, void *arg);
/* Đưa byte đã đọc sẵn vào bộ gom dòng (khi UART dùng chung với rc_link
 * và fc.c tự đọc). Dòng chứa byte không in được bị bỏ im lặng, nên khung
 * nhị phân rc_link lẫn vào không sinh ra trả lời rác. */
void     tlm_feed_rx(const uint8_t *data, size_t len,
                     tlm_line_handler_t handler, void *arg);
uint32_t tlm_drop_count(void);

void tlm_line_begin(tlm_line_t *l);
void tlm_line_str(tlm_line_t *l, const char *s);
void tlm_line_char(tlm_line_t *l, char c);
void tlm_line_int(tlm_line_t *l, int32_t v);
void tlm_line_uint(tlm_line_t *l, uint32_t v);
void tlm_line_float(tlm_line_t *l, float v, uint8_t decimals);
/* Thêm '\n' và gửi. Trả false nếu bị drop (đầy hoặc dòng quá dài). */
bool tlm_line_send(tlm_line_t *l);

/* Tiện: gửi một chuỗi cố định + '\n'. */
bool tlm_send_text(const char *s);

#endif /* FC_TELEMETRY_H */
