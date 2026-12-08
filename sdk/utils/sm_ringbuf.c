/*
 * sm_ringbuf.c — xem sm_ringbuf.h
 */
#include "sm_ringbuf.h"

static inline uint32_t load_acquire(const volatile uint32_t *p)
{
    return __atomic_load_n(p, __ATOMIC_ACQUIRE);
}

static inline void store_release(volatile uint32_t *p, uint32_t v)
{
    __atomic_store_n(p, v, __ATOMIC_RELEASE);
}

int32_t sm_ringbuf_init(sm_ringbuf_t *rb, uint8_t *storage, uint32_t size)
{
    if (!rb || !storage || size < 2u || (size & (size - 1u)) != 0u) {
        return SM_ERR_PARAM;
    }
    rb->buf = storage;
    rb->size = size;
    rb->head = 0u;
    rb->tail = 0u;
    return SM_OK;
}

void sm_ringbuf_reset(sm_ringbuf_t *rb)
{
    rb->head = 0u;
    rb->tail = 0u;
}

uint32_t sm_ringbuf_count(const sm_ringbuf_t *rb)
{
    return load_acquire(&rb->head) - load_acquire(&rb->tail);
}

uint32_t sm_ringbuf_free(const sm_ringbuf_t *rb)
{
    return rb->size - sm_ringbuf_count(rb);
}

uint32_t sm_ringbuf_write(sm_ringbuf_t *rb, const uint8_t *data, uint32_t len)
{
    const uint32_t head = rb->head;
    const uint32_t tail = load_acquire(&rb->tail);
    const uint32_t space = rb->size - (head - tail);
    const uint32_t n = (len < space) ? len : space;

    for (uint32_t i = 0; i < n; i++) {
        rb->buf[(head + i) & (rb->size - 1u)] = data[i];
    }
    store_release(&rb->head, head + n);
    return n;
}

bool sm_ringbuf_put(sm_ringbuf_t *rb, uint8_t byte)
{
    return sm_ringbuf_write(rb, &byte, 1u) == 1u;
}

uint32_t sm_ringbuf_read(sm_ringbuf_t *rb, uint8_t *data, uint32_t len)
{
    const uint32_t tail = rb->tail;
    const uint32_t head = load_acquire(&rb->head);
    const uint32_t avail = head - tail;
    const uint32_t n = (len < avail) ? len : avail;

    for (uint32_t i = 0; i < n; i++) {
        data[i] = rb->buf[(tail + i) & (rb->size - 1u)];
    }
    store_release(&rb->tail, tail + n);
    return n;
}

bool sm_ringbuf_get(sm_ringbuf_t *rb, uint8_t *byte)
{
    return sm_ringbuf_read(rb, byte, 1u) == 1u;
}

uint32_t sm_ringbuf_peek_contig(const sm_ringbuf_t *rb, const uint8_t **ptr)
{
    const uint32_t tail = rb->tail;
    const uint32_t head = load_acquire(&rb->head);
    const uint32_t avail = head - tail;
    const uint32_t idx = tail & (rb->size - 1u);
    const uint32_t to_end = rb->size - idx;

    *ptr = &rb->buf[idx];
    return (avail < to_end) ? avail : to_end;
}

void sm_ringbuf_skip(sm_ringbuf_t *rb, uint32_t len)
{
    store_release(&rb->tail, rb->tail + len);
}
