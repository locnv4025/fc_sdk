/*
 * sm_ringbuf.h — ring buffer byte, 1 producer / 1 consumer, không khoá.
 *
 * An toàn khi một phía là ISR và phía kia là task/main loop (SPSC),
 * trên Cortex-M, Xtensa, RISC-V: head chỉ do producer ghi, tail chỉ do
 * consumer ghi, đọc/ghi index 32-bit có barrier acquire/release.
 * Dung lượng phải là luỹ thừa của 2.
 */
#ifndef SDK_UTILS_SM_RINGBUF_H_
#define SDK_UTILS_SM_RINGBUF_H_

#include "sm_types.h"

typedef struct {
    uint8_t *buf;
    uint32_t size;          /* luỹ thừa của 2 */
    volatile uint32_t head; /* producer ghi */
    volatile uint32_t tail; /* consumer ghi */
} sm_ringbuf_t;

/* Trả SM_ERR_PARAM nếu size không phải luỹ thừa của 2. */
int32_t  sm_ringbuf_init(sm_ringbuf_t *rb, uint8_t *storage, uint32_t size);
void     sm_ringbuf_reset(sm_ringbuf_t *rb);
uint32_t sm_ringbuf_count(const sm_ringbuf_t *rb);
uint32_t sm_ringbuf_free(const sm_ringbuf_t *rb);

/* Producer. Trả số byte đã ghi (có thể < len nếu đầy). */
uint32_t sm_ringbuf_write(sm_ringbuf_t *rb, const uint8_t *data, uint32_t len);
bool     sm_ringbuf_put(sm_ringbuf_t *rb, uint8_t byte);

/* Consumer. Trả số byte đã đọc. */
uint32_t sm_ringbuf_read(sm_ringbuf_t *rb, uint8_t *data, uint32_t len);
bool     sm_ringbuf_get(sm_ringbuf_t *rb, uint8_t *byte);

/* Consumer: lấy con trỏ tới đoạn liên tục kế tiếp (để DMA/IT gửi),
 * rồi sm_ringbuf_skip() khi gửi xong. */
uint32_t sm_ringbuf_peek_contig(const sm_ringbuf_t *rb, const uint8_t **ptr);
void     sm_ringbuf_skip(sm_ringbuf_t *rb, uint32_t len);

#endif /* SDK_UTILS_SM_RINGBUF_H_ */
