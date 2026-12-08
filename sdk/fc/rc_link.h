/* =====================================================================
 *  rc_link.h — giao thức điều khiển qua UART giữa 2 thiết bị
 *
 *  Một đầu là FC, đầu kia là bộ điều khiển (tay cầm tự làm, ESP32,
 *  PC, module radio UART trong suốt...). Cả hai đầu dùng chung file
 *  này: encode để gửi, decoder để nhận.
 *
 *      Bộ điều khiển                         FC
 *      ─────────────  RCL_MSG_RC (50 Hz)  ─────────────
 *      UART TX  ───────────────────────────►  UART RX
 *      UART RX  ◄───────────────────────────  UART TX
 *                     RCL_MSG_STATUS (20 Hz)
 *
 *  Khung (little-endian):
 *      0xA5 0x5A | type | len | seq | payload[len] | crc16_lo crc16_hi
 *  CRC16-CCITT (poly 0x1021, init 0xFFFF) tính trên type..payload.
 *  0xA5 0x5A đều >= 0x80 nên không trùng dòng text ASCII của telemetry:
 *  hai giao thức đi chung một UART được.
 *
 *  Thuần C99, không gọi HAL -> unit test được và dùng trên mọi MCU.
 * =====================================================================
 */
#ifndef FC_RC_LINK_H
#define FC_RC_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "rc_ppm.h"          /* RC_MAX_CH */

#define RCL_SYNC0           0xA5u
#define RCL_SYNC1           0x5Au
#define RCL_HEADER_LEN      5u      /* sync0 sync1 type len seq */
#define RCL_MAX_PAYLOAD     32u
#define RCL_FRAME_MAX       (RCL_HEADER_LEN + RCL_MAX_PAYLOAD + 2u)

typedef enum {
    RCL_MSG_RC     = 0x01,   /* điều khiển -> FC: giá trị các kênh */
    RCL_MSG_STATUS = 0x81    /* FC -> điều khiển: trạng thái bay */
} rcl_msg_t;

/* ---- RCL_MSG_RC: count(1) flags(1) ch_us[count](2 mỗi kênh) ---- */
#define RCL_RC_FLAG_FAILSAFE  0x01u   /* bên gửi báo mất đầu vào -> FC coi như mất link */

typedef struct {
    uint8_t  count;              /* 4..RC_MAX_CH */
    uint8_t  flags;
    uint16_t ch_us[RC_MAX_CH];   /* cùng ánh xạ kênh với PPM (fc_config.h) */
} rcl_rc_t;

/* ---- RCL_MSG_STATUS: 14 byte ---- */
#define RCL_ST_LINK           0x01u   /* FC đang nhận lệnh từ nguồn nào đó */
#define RCL_ST_BARO           0x02u
#define RCL_ST_ALTHOLD        0x04u
#define RCL_ST_VBAT_LOW       0x08u
#define RCL_ST_SRC_UART       0x10u   /* nguồn đang dùng là UART */
#define RCL_ST_SRC_PPM        0x20u

typedef struct {
    uint8_t  state;              /* fc_state_t */
    uint8_t  flags;              /* RCL_ST_* */
    int16_t  roll_cdeg;          /* 0.01 độ */
    int16_t  pitch_cdeg;
    int16_t  yaw_cdeg;
    int32_t  alt_cm;
    uint16_t vbat_mv;
} rcl_status_t;

uint16_t rcl_crc16(const uint8_t *data, size_t len, uint16_t crc);

/* Ghi một khung vào buf. Trả số byte, 0 nếu buf nhỏ hoặc len quá lớn. */
size_t rcl_encode(uint8_t *buf, size_t cap, uint8_t type, uint8_t seq,
                  const uint8_t *payload, uint8_t len);
size_t rcl_encode_rc(uint8_t *buf, size_t cap, uint8_t seq, const rcl_rc_t *rc);
size_t rcl_encode_status(uint8_t *buf, size_t cap, uint8_t seq, const rcl_status_t *st);

/* ---- decoder theo byte ---- */
typedef struct {
    uint8_t  phase;
    uint8_t  type;
    uint8_t  len;
    uint8_t  seq;
    uint8_t  idx;
    uint8_t  payload[RCL_MAX_PAYLOAD];
    uint8_t  crc_lo;
    /* thống kê */
    uint32_t frames_ok;
    uint32_t crc_errors;
    uint32_t len_errors;
    uint32_t seq_lost;           /* số khung bị mất theo seq */
    bool     have_seq;
    uint8_t  last_seq;
} rcl_decoder_t;

void    rcl_decoder_init(rcl_decoder_t *d);
/* true nếu decoder đang ở ngoài khung (chờ byte sync đầu tiên). Dùng để
 * tách byte text ra khi rc_link đi chung UART với giao thức text. */
static inline bool rcl_decoder_idle(const rcl_decoder_t *d) { return d->phase == 0u; }
/* Đưa 1 byte vào. Trả type (!= 0) khi vừa nhận xong 1 khung hợp lệ;
 * nội dung nằm trong d->payload / d->len cho tới byte kế tiếp. */
uint8_t rcl_decode_byte(rcl_decoder_t *d, uint8_t byte);

/* Giải payload của khung vừa nhận. false nếu sai độ dài/nội dung. */
bool rcl_parse_rc(const rcl_decoder_t *d, rcl_rc_t *out);
bool rcl_parse_status(const rcl_decoder_t *d, rcl_status_t *out);

#endif /* FC_RC_LINK_H */
