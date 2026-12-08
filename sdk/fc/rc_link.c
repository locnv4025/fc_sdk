/* rc_link.c — xem rc_link.h */
#include "rc_link.h"

enum {
    PH_SYNC0 = 0,
    PH_SYNC1,
    PH_TYPE,
    PH_LEN,
    PH_SEQ,
    PH_PAYLOAD,
    PH_CRC_LO,
    PH_CRC_HI
};

uint16_t rcl_crc16(const uint8_t *data, size_t len, uint16_t crc)
{
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static uint16_t get_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

size_t rcl_encode(uint8_t *buf, size_t cap, uint8_t type, uint8_t seq,
                  const uint8_t *payload, uint8_t len)
{
    const size_t total = RCL_HEADER_LEN + (size_t)len + 2u;
    if (len > RCL_MAX_PAYLOAD || cap < total || (len && !payload)) {
        return 0;
    }
    buf[0] = RCL_SYNC0;
    buf[1] = RCL_SYNC1;
    buf[2] = type;
    buf[3] = len;
    buf[4] = seq;
    for (uint8_t i = 0; i < len; i++) {
        buf[RCL_HEADER_LEN + i] = payload[i];
    }
    /* CRC trên type, len, seq, payload */
    const uint16_t crc = rcl_crc16(&buf[2], 3u + (size_t)len, 0xFFFFu);
    put_u16(&buf[RCL_HEADER_LEN + len], crc);
    return total;
}

size_t rcl_encode_rc(uint8_t *buf, size_t cap, uint8_t seq, const rcl_rc_t *rc)
{
    if (!rc || rc->count == 0u || rc->count > RC_MAX_CH) {
        return 0;
    }
    uint8_t p[2u + 2u * RC_MAX_CH];
    p[0] = rc->count;
    p[1] = rc->flags;
    for (uint8_t i = 0; i < rc->count; i++) {
        put_u16(&p[2u + 2u * i], rc->ch_us[i]);
    }
    return rcl_encode(buf, cap, RCL_MSG_RC, seq, p, (uint8_t)(2u + 2u * rc->count));
}

size_t rcl_encode_status(uint8_t *buf, size_t cap, uint8_t seq, const rcl_status_t *st)
{
    uint8_t p[14];
    p[0] = st->state;
    p[1] = st->flags;
    put_u16(&p[2], (uint16_t)st->roll_cdeg);
    put_u16(&p[4], (uint16_t)st->pitch_cdeg);
    put_u16(&p[6], (uint16_t)st->yaw_cdeg);
    put_u16(&p[8], (uint16_t)((uint32_t)st->alt_cm & 0xFFFFu));
    put_u16(&p[10], (uint16_t)((uint32_t)st->alt_cm >> 16));
    put_u16(&p[12], st->vbat_mv);
    return rcl_encode(buf, cap, RCL_MSG_STATUS, seq, p, sizeof(p));
}

void rcl_decoder_init(rcl_decoder_t *d)
{
    d->phase = PH_SYNC0;
    d->frames_ok = 0;
    d->crc_errors = 0;
    d->len_errors = 0;
    d->seq_lost = 0;
    d->have_seq = false;
    d->last_seq = 0;
    d->len = 0;
}

uint8_t rcl_decode_byte(rcl_decoder_t *d, uint8_t b)
{
    switch (d->phase) {
    case PH_SYNC0:
        if (b == RCL_SYNC0) {
            d->phase = PH_SYNC1;
        }
        break;
    case PH_SYNC1:
        if (b == RCL_SYNC1) {
            d->phase = PH_TYPE;
        } else if (b != RCL_SYNC0) {       /* A5 A5 5A vẫn bắt được */
            d->phase = PH_SYNC0;
        }
        break;
    case PH_TYPE:
        d->type = b;
        d->phase = PH_LEN;
        break;
    case PH_LEN:
        if (b > RCL_MAX_PAYLOAD) {
            d->len_errors++;
            d->phase = PH_SYNC0;
        } else {
            d->len = b;
            d->phase = PH_SEQ;
        }
        break;
    case PH_SEQ:
        d->seq = b;
        d->idx = 0;
        d->phase = (d->len > 0u) ? PH_PAYLOAD : PH_CRC_LO;
        break;
    case PH_PAYLOAD:
        d->payload[d->idx++] = b;
        if (d->idx >= d->len) {
            d->phase = PH_CRC_LO;
        }
        break;
    case PH_CRC_LO:
        d->crc_lo = b;
        d->phase = PH_CRC_HI;
        break;
    case PH_CRC_HI: {
        d->phase = PH_SYNC0;
        const uint8_t hdr[3] = { d->type, d->len, d->seq };
        uint16_t crc = rcl_crc16(hdr, 3u, 0xFFFFu);
        crc = rcl_crc16(d->payload, d->len, crc);
        if (crc != (uint16_t)(d->crc_lo | ((uint16_t)b << 8))) {
            d->crc_errors++;
            return 0;
        }
        if (d->have_seq) {
            d->seq_lost += (uint8_t)(d->seq - d->last_seq - 1u);
        }
        d->have_seq = true;
        d->last_seq = d->seq;
        d->frames_ok++;
        return d->type ? d->type : 0xFFu;
    }
    default:
        d->phase = PH_SYNC0;
        break;
    }
    return 0;
}

bool rcl_parse_rc(const rcl_decoder_t *d, rcl_rc_t *out)
{
    if (d->type != RCL_MSG_RC || d->len < 2u) {
        return false;
    }
    const uint8_t n = d->payload[0];
    if (n == 0u || n > RC_MAX_CH || d->len != (uint8_t)(2u + 2u * n)) {
        return false;
    }
    out->count = n;
    out->flags = d->payload[1];
    for (uint8_t i = 0; i < RC_MAX_CH; i++) {
        out->ch_us[i] = (i < n) ? get_u16(&d->payload[2u + 2u * i]) : 0u;
    }
    return true;
}

bool rcl_parse_status(const rcl_decoder_t *d, rcl_status_t *out)
{
    if (d->type != RCL_MSG_STATUS || d->len != 14u) {
        return false;
    }
    const uint8_t *p = d->payload;
    out->state = p[0];
    out->flags = p[1];
    out->roll_cdeg = (int16_t)get_u16(&p[2]);
    out->pitch_cdeg = (int16_t)get_u16(&p[4]);
    out->yaw_cdeg = (int16_t)get_u16(&p[6]);
    out->alt_cm = (int32_t)((uint32_t)get_u16(&p[8]) | ((uint32_t)get_u16(&p[10]) << 16));
    out->vbat_mv = get_u16(&p[12]);
    return true;
}
