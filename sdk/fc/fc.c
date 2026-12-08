/* =====================================================================
 *  fc.c — vòng điều khiển, state machine arm/failsafe, lệnh telemetry.
 *  Xem fc.h cho cách tích hợp.
 * =====================================================================
 */
#include "fc.h"

#include <stdlib.h>
#include <string.h>

#include "sm_hal_sys.h"
#include "icm20602.h"
#include "bmp388.h"
#include "fc_math.h"
#include "filters.h"
#include "pid.h"
#include "attitude.h"
#include "alt_ekf.h"
#include "mixer.h"
#include "params.h"
#include "telemetry.h"
#include "vibe.h"
#include "rc_link.h"
#include "esc_dshot.h"

/* Giới hạn từng tầng PID (V1 dùng chung 150/400 cho mọi tầng). */
#define RATE_I_LIMIT        150.0f    /* µs */
#define RATE_OUT_LIMIT      400.0f    /* µs */
#define ANGLE_I_LIMIT       150.0f    /* °/s */
#define ANGLE_OUT_LIMIT     400.0f    /* °/s */
#define ALT_I_LIMIT         50.0f     /* cm/s */
#define VEL_I_LIMIT         150.0f    /* µs */
#define VEL_OUT_LIMIT       300.0f    /* µs */

#define BARO_FAIL_LIMIT     50u       /* lần poll lỗi liên tiếp -> bỏ baro */
#define HOVER_VEL_GATE_CMS  30.0f
#define STICK_HIGH_US       1900u
#define STICK_LOW_US        1100u
#define ACCCAL_SAMPLES      1000u

typedef struct {
    const fc_board_t *b;
    fc_status_t st;

    /* cảm biến */
    icm20602_t imu;
    bmp388_t   baro;
    fc_vec3_t  gyro_raw;      /* đã dấu + trừ bias, chưa lọc */
    fc_vec3_t  gyro;          /* đã lọc */
    fc_vec3_t  acc;
    fc_vec3_t  acc_raw;       /* hệ trục cảm biến, chưa offset/dấu */
    fc_vec3_t  gyro_bias;
    biquad_t   lpf[3];
    biquad_t   notch[3];
    uint32_t   imu_fail_run;
    uint32_t   baro_fail_run;

    /* hiệu chuẩn */
    uint32_t   cal_n;
    float      cal_sum[3], cal_min[3], cal_max[3];
    bool       gyro_cal_done;
    uint32_t   gyro_cal_done_ms;
    uint32_t   baro_ref_n;
    float      baro_ref_sum_m;
    float      baro_ref_m;
    bool       baro_ref_done;

    /* ước lượng */
    attitude_t att;
    alt_ekf_t  ekf;

    /* điều khiển */
    fc_pid_t   pid_rate[3];
    fc_pid_t   pid_angle[2];
    fc_pid_t   pid_alt;
    fc_pid_t   pid_vel;
    mixer_t    mixer;
    float      alt_sp_cm;
    pt1_t      hover_lpf;

    /* RC: một bản ghi cho mỗi nguồn, s.rc = nguồn đang dùng */
    struct {
        rc_frame_t frame;
        bool       ever;
        bool       fs_flag;          /* bên gửi UART báo failsafe */
        uint32_t   last_ms;
    } src[3];
    rc_frame_t rc;
    rcl_decoder_t rcl;
    uint8_t    rcl_seq;
    uint32_t   rcl_bad;              /* khung đúng CRC nhưng nội dung sai */
    uint32_t   rcl_next_ms;
    bool       arm_sw_prev;
    bool       althold_sw_prev;
    uint32_t   stick_arm_since_ms;
    uint32_t   stick_disarm_since_ms;

    /* failsafe / an toàn */
    uint32_t   fs_start_ms;
    uint32_t   fs_link_since_ms;
    uint32_t   crash_since_ms;

    /* pin */
    pt1_t      vbat_lpf;
    uint32_t   vbat_next_ms;

    /* telemetry */
    uint32_t   tlm_next_ms;
    uint32_t   status_next_ms;
    int32_t    dump_idx;        /* >=0: đang gửi danh sách tham số */

    /* hiệu chuẩn accel (lệnh ACCCAL) */
    uint32_t   acccal_left;
    float      acccal_sum[3];

    /* nhịp */
    uint32_t   last_step_us;
    bool       stepped;
} fc_ctx_t;

static fc_ctx_t s;

/* ------------------------------------------------------------------ */
/*  tiện ích                                                           */
/* ------------------------------------------------------------------ */

static void led(sm_hal_io_t *io, bool on)
{
    if (io) {
        sm_hal_io_write(io, on ? SM_HAL_IO_SET : SM_HAL_IO_RESET);
    }
}

static void motors_write(const uint16_t us[4])
{
    for (int i = 0; i < 4; i++) {
        s.st.motor_us[i] = us[i];
    }
    if (s.b->motor_dshot) {
        /* Khung trước chưa phát xong (SM_ERR_BUSY): bỏ chu kỳ này, ESC giữ
         * giá trị cũ. Mỗi fc_step gửi đúng 1 khung, kể cả khi disarm (0). */
        (void)esc_dshot_write_us(s.b->motor_dshot, s.b->motor_index, us,
                                 FC_MOTOR_OFF_US, FC_MOTOR_MAX_US);
        return;
    }
    for (int i = 0; i < 4; i++) {
        if (s.b->motor_pwm[i]) {
            sm_hal_pwm_set_pulse_us(s.b->motor_pwm[i], s.b->motor_index[i], us[i]);
        }
    }
}

static void motors_off(void)
{
    static const uint16_t off[4] = {
        FC_MOTOR_OFF_US, FC_MOTOR_OFF_US, FC_MOTOR_OFF_US, FC_MOTOR_OFF_US
    };
    motors_write(off);
}

static uint16_t rc_ch(int idx)
{
    if (idx < 0 || idx >= RC_MAX_CH || idx >= (int)s.rc.count) {
        return 0u;
    }
    return s.rc.ch_us[idx];
}

static bool rc_switch(int idx)
{
    return rc_ch(idx) > FC_RC_SWITCH_ON_US;
}

static int rc_needed_channels(void)
{
    int n = FC_RC_CH_ROLL;
    n = (FC_RC_CH_PITCH > n) ? FC_RC_CH_PITCH : n;
    n = (FC_RC_CH_THROTTLE > n) ? FC_RC_CH_THROTTLE : n;
    n = (FC_RC_CH_YAW > n) ? FC_RC_CH_YAW : n;
    return n + 1;
}

static void reset_all_pids(void)
{
    for (int i = 0; i < 3; i++) {
        pid_reset(&s.pid_rate[i]);
    }
    pid_reset(&s.pid_angle[0]);
    pid_reset(&s.pid_angle[1]);
    pid_reset(&s.pid_alt);
    pid_reset(&s.pid_vel);
}

static void set_state(fc_state_t ns)
{
    if (ns == s.st.state) {
        return;
    }
    const uint32_t now = sm_hal_sys_get_ms();
    switch (ns) {
    case FC_STATE_ARMED:
        if (s.st.state == FC_STATE_DISARMED) {
            reset_all_pids();
            s.st.althold = false;
            s.althold_sw_prev = rc_switch(FC_RC_CH_ALTHOLD);
        }
        s.crash_since_ms = 0;
        break;
    case FC_STATE_FAILSAFE:
        s.fs_start_ms = now;
        s.fs_link_since_ms = 0;
        pid_reset(&s.pid_vel);
        break;
    case FC_STATE_DISARMED:
    case FC_STATE_FAULT:
        reset_all_pids();
        s.st.althold = false;
        break;
    default:
        break;
    }
    s.st.state = ns;
}

/* ------------------------------------------------------------------ */
/*  khởi tạo                                                           */
/* ------------------------------------------------------------------ */

static void filters_init(void)
{
    const float fs = (float)FC_LOOP_HZ;
    for (int i = 0; i < 3; i++) {
        biquad_init_lpf(&s.lpf[i], FC_GYRO_LPF_HZ, fs);
#if FC_GYRO_NOTCH_ENABLE
        biquad_init_notch(&s.notch[i], FC_GYRO_NOTCH_HZ, FC_GYRO_NOTCH_BW_HZ, fs);
#else
        biquad_init_lpf(&s.notch[i], 0.0f, fs);     /* passthrough */
#endif
    }
}

static void pids_init(void)
{
    fc_params_t *p = &g_fc_params;
    const float fs = (float)FC_LOOP_HZ;
    const float dl = FC_DTERM_LPF_HZ;

    pid_init(&s.pid_rate[0], &p->rate_roll_p, &p->rate_roll_i, &p->rate_roll_d,
             RATE_I_LIMIT, RATE_OUT_LIMIT, dl, fs);
    pid_init(&s.pid_rate[1], &p->rate_pitch_p, &p->rate_pitch_i, &p->rate_pitch_d,
             RATE_I_LIMIT, RATE_OUT_LIMIT, dl, fs);
    pid_init(&s.pid_rate[2], &p->rate_yaw_p, &p->rate_yaw_i, &p->rate_yaw_d,
             RATE_I_LIMIT, RATE_OUT_LIMIT, dl, fs);
    pid_init(&s.pid_angle[0], &p->angle_roll_p, &p->angle_roll_i, &p->angle_roll_d,
             ANGLE_I_LIMIT, ANGLE_OUT_LIMIT, dl, fs);
    pid_init(&s.pid_angle[1], &p->angle_pitch_p, &p->angle_pitch_i, &p->angle_pitch_d,
             ANGLE_I_LIMIT, ANGLE_OUT_LIMIT, dl, fs);
    pid_init(&s.pid_alt, &p->alt_p, &p->alt_i, &p->alt_d,
             ALT_I_LIMIT, FC_ALT_VEL_MAX_CMS, dl, fs);
    pid_init(&s.pid_vel, &p->vel_p, &p->vel_i, &p->vel_d,
             VEL_I_LIMIT, VEL_OUT_LIMIT, dl, fs);
}

int32_t fc_init(const fc_board_t *board)
{
    if (!board || !board->imu_spi) {
        return SM_ERR_PARAM;
    }
    memset(&s, 0, sizeof(s));
    s.b = board;
    s.dump_idx = -1;
    s.st.state = FC_STATE_CALIBRATING;
    /* Coi công tắc arm như đang BẬT: phải thấy nó TẮT rồi mới arm được,
     * tránh tự arm khi cấp nguồn lúc công tắc đang bật. */
    s.arm_sw_prev = true;

    /* Motor ra mức OFF trước mọi thứ khác. PWM: đặt 1000 µs rồi mới bật
     * timer. DShot: bật output (dây ở mức thấp) rồi gửi khung 0. */
    if (board->motor_dshot) {
        sm_hal_dshot_start(board->motor_dshot);
        motors_off();
    } else {
        motors_off();
        for (int i = 0; i < 4; i++) {
            bool seen = false;
            for (int j = 0; j < i; j++) {
                if (board->motor_pwm[j] == board->motor_pwm[i]) {
                    seen = true;
                }
            }
            if (board->motor_pwm[i] && !seen) {
                sm_hal_pwm_start(board->motor_pwm[i]);
            }
        }
    }

    led(board->led_red, true);
    led(board->led_green, false);

    fc_params_set_defaults(&g_fc_params);
    filters_init();
    pids_init();
    attitude_init(&s.att, FC_KF_GYRO_SD_DPS, FC_KF_ACC_SD_DEG);
    alt_ekf_init(&s.ekf, FC_EKF_ACC_VAR, FC_EKF_BIAS_VAR, FC_EKF_BARO_VAR,
                 FC_EKF_BIAS_LIMIT);
    mixer_init_quadx(&s.mixer, (float)FC_MOTOR_IDLE_US, (float)FC_MOTOR_MAX_US);
    pt1_init(&s.hover_lpf, FC_HOVER_EST_HZ, (float)FC_LOOP_HZ);
    pt1_reset(&s.hover_lpf, 0.5f * ((float)FC_MOTOR_IDLE_US + (float)FC_THROTTLE_MAX_US));
    pt1_init(&s.vbat_lpf, 1.0f, (float)FC_VBAT_RATE_HZ);
    rc_init();
    vibe_init((float)FC_LOOP_HZ);

    if (board->tlm_uart) {
        sm_hal_uart_start(board->tlm_uart);
    }
    if (board->rc_uart && board->rc_uart != board->tlm_uart) {
        sm_hal_uart_start(board->rc_uart);
    }
    tlm_init(board->tlm_uart);
    rcl_decoder_init(&s.rcl);

    for (int i = 0; i < 3; i++) {
        s.cal_min[i] = 1e9f;
        s.cal_max[i] = -1e9f;
    }

    if (icm20602_init(&s.imu, board->imu_spi, FC_ICM_GYRO_DLPF_CFG,
                      FC_ICM_ACCEL_DLPF_CFG) != SM_OK) {
        s.st.state = FC_STATE_FAULT;
        return SM_ERR;
    }

    s.st.baro_ok = false;
    if (board->baro_spi && bmp388_init(&s.baro, board->baro_spi) == SM_OK) {
        s.st.baro_ok = true;
    }
    return SM_OK;
}

/* ------------------------------------------------------------------ */
/*  cảm biến                                                           */
/* ------------------------------------------------------------------ */

static bool imu_update(void)
{
    icm20602_data_t d;
    if (icm20602_read(&s.imu, &d) != SM_OK) {
        s.st.imu_errors++;
        s.imu_fail_run++;
        return false;
    }
    s.imu_fail_run = 0;

    s.acc_raw.x = d.acc_g[0];
    s.acc_raw.y = d.acc_g[1];
    s.acc_raw.z = d.acc_g[2];
    s.acc.x = (d.acc_g[0] + FC_ACC_OFFSET_X_G) * FC_IMU_SIGN_X;
    s.acc.y = (d.acc_g[1] + FC_ACC_OFFSET_Y_G) * FC_IMU_SIGN_Y;
    s.acc.z = (d.acc_g[2] + FC_ACC_OFFSET_Z_G) * FC_IMU_SIGN_Z;

    const float g[3] = {
        d.gyro_dps[0] * FC_IMU_SIGN_X,
        d.gyro_dps[1] * FC_IMU_SIGN_Y,
        d.gyro_dps[2] * FC_IMU_SIGN_Z
    };

    if (!s.gyro_cal_done) {
        for (int i = 0; i < 3; i++) {
            s.cal_sum[i] += g[i];
            s.cal_min[i] = fc_minf(s.cal_min[i], g[i]);
            s.cal_max[i] = fc_maxf(s.cal_max[i], g[i]);
        }
        s.cal_n++;
        bool moved = false;
        for (int i = 0; i < 3; i++) {
            if (s.cal_max[i] - s.cal_min[i] > FC_GYRO_CAL_MOTION_DPS) {
                moved = true;
            }
        }
        if (moved) {                         /* bị động: làm lại */
            s.cal_n = 0;
            for (int i = 0; i < 3; i++) {
                s.cal_sum[i] = 0.0f;
                s.cal_min[i] = 1e9f;
                s.cal_max[i] = -1e9f;
            }
        } else if (s.cal_n >= (uint32_t)FC_GYRO_CAL_TIME_MS * FC_LOOP_HZ / 1000u) {
            s.gyro_bias.x = s.cal_sum[0] / (float)s.cal_n;
            s.gyro_bias.y = s.cal_sum[1] / (float)s.cal_n;
            s.gyro_bias.z = s.cal_sum[2] / (float)s.cal_n;
            s.gyro_cal_done = true;
            s.gyro_cal_done_ms = sm_hal_sys_get_ms();
            filters_init();
            attitude_seed(&s.att, &s.acc);
        }
    }

    s.gyro_raw.x = g[0] - s.gyro_bias.x;
    s.gyro_raw.y = g[1] - s.gyro_bias.y;
    s.gyro_raw.z = g[2] - s.gyro_bias.z;

    s.gyro.x = biquad_apply(&s.lpf[0], biquad_apply(&s.notch[0], s.gyro_raw.x));
    s.gyro.y = biquad_apply(&s.lpf[1], biquad_apply(&s.notch[1], s.gyro_raw.y));
    s.gyro.z = biquad_apply(&s.lpf[2], biquad_apply(&s.notch[2], s.gyro_raw.z));
    return true;
}

static void baro_update(void)
{
    if (!s.st.baro_ok) {
        return;
    }
    float pa = 0.0f;
    const int32_t r = bmp388_poll(&s.baro, &pa, NULL);
    if (r < 0) {
        if (++s.baro_fail_run >= BARO_FAIL_LIMIT) {
            s.st.baro_ok = false;              /* bỏ baro, tắt alt hold */
            s.st.althold = false;
        }
        return;
    }
    s.baro_fail_run = 0;

    if (s.baro_ref_done) {
        alt_ekf_predict(&s.ekf, attitude_acc_z_earth_cms2(&s.att, &s.acc), FC_DT_S);
    }
    if (r == 0) {
        return;
    }
    const float alt_m = bmp388_altitude_m(pa, FC_BARO_SEA_LEVEL_HPA);
    if (!s.baro_ref_done) {
        if (s.gyro_cal_done) {                 /* lấy mốc khi đã đứng yên */
            s.baro_ref_sum_m += alt_m;
            if (++s.baro_ref_n >= FC_BARO_REF_SAMPLES) {
                s.baro_ref_m = s.baro_ref_sum_m / (float)s.baro_ref_n;
                s.baro_ref_done = true;
                alt_ekf_reset(&s.ekf, 0.0f);
            }
        }
        return;
    }
    alt_ekf_update_baro(&s.ekf, (alt_m - s.baro_ref_m) * 100.0f);
}

static void vbat_update(uint32_t now_ms)
{
    if (!s.b->vbat_adc || (int32_t)(now_ms - s.vbat_next_ms) < 0) {
        return;
    }
    s.vbat_next_ms = now_ms + 1000u / FC_VBAT_RATE_HZ;
    const int32_t mv = sm_hal_adc_read_mv(s.b->vbat_adc, s.b->vbat_index);
    if (mv < 0) {
        return;
    }
    const float v = (float)mv * 0.001f * FC_VBAT_DIVIDER;
    if (s.st.vbat_v <= 0.0f) {
        pt1_reset(&s.vbat_lpf, v);
    }
    s.st.vbat_v = pt1_apply(&s.vbat_lpf, v);
    s.st.vbat_low = (s.st.vbat_v > 1.0f) &&
                    (s.st.vbat_v * 1000.0f < (float)FC_VBAT_LOW_MV);
}

/* ------------------------------------------------------------------ */
/*  RC + state machine                                                 */
/* ------------------------------------------------------------------ */

static void on_cmd(char *line, void *arg);

/* Đọc UART điều khiển (và UART telemetry nếu khác), tách khung rc_link
 * và dòng lệnh text. Một UART dùng chung được cho cả hai. */
static void uart_rx_pump(uint32_t now_ms)
{
    sm_hal_uart_t *ru = s.b->rc_uart;
    sm_hal_uart_t *tu = s.b->tlm_uart;
    uint8_t buf[64];
    int32_t n;

    if (ru) {
        while ((n = sm_hal_uart_read(ru, buf, sizeof(buf))) > 0) {
            uint8_t text[sizeof(buf)];
            size_t text_n = 0;
            for (int32_t i = 0; i < n; i++) {
                /* UART dùng chung: byte nằm ngoài khung rc_link là text. */
                if (ru == tu && rcl_decoder_idle(&s.rcl) && buf[i] != RCL_SYNC0) {
                    text[text_n++] = buf[i];
                    continue;
                }
                if (rcl_decode_byte(&s.rcl, buf[i]) != RCL_MSG_RC) {
                    continue;
                }
                rcl_rc_t m;
                bool ok = rcl_parse_rc(&s.rcl, &m);
                for (uint8_t c = 0; ok && c < m.count; c++) {
                    if (m.ch_us[c] < FC_RC_PPM_MIN_US || m.ch_us[c] > FC_RC_PPM_MAX_US) {
                        ok = false;           /* giá trị kênh vô lý: bỏ khung */
                    }
                }
                if (!ok) {
                    s.rcl_bad++;
                    continue;
                }
                s.src[FC_RC_SRC_UART].frame.count = m.count;
                for (int c = 0; c < RC_MAX_CH; c++) {
                    s.src[FC_RC_SRC_UART].frame.ch_us[c] = m.ch_us[c];
                }
                s.src[FC_RC_SRC_UART].fs_flag = (m.flags & RCL_RC_FLAG_FAILSAFE) != 0u;
                s.src[FC_RC_SRC_UART].ever = true;
                s.src[FC_RC_SRC_UART].last_ms = now_ms;
            }
            if (text_n > 0u) {
                tlm_feed_rx(text, text_n, on_cmd, NULL);
            }
        }
        s.st.rcl_frames = s.rcl.frames_ok;
        s.st.rcl_errors = s.rcl.crc_errors + s.rcl.len_errors + s.rcl_bad;
    }
    if (tu && tu != ru) {
        tlm_poll_rx(on_cmd, NULL);
    }
}

static bool src_alive(int idx, uint32_t now_ms)
{
    const rc_frame_t *f = &s.src[idx].frame;
    if (!s.src[idx].ever || s.src[idx].fs_flag ||
        (now_ms - s.src[idx].last_ms) >= FC_RC_TIMEOUT_MS ||
        (int)f->count < rc_needed_channels()) {
        return false;
    }
#if FC_RC_FS_THROTTLE_US > 0
    if (f->ch_us[FC_RC_CH_THROTTLE] < FC_RC_FS_THROTTLE_US) {
        return false;                          /* RX đang phát giá trị failsafe */
    }
#endif
    return true;
}

static bool src_arm_on(int idx)
{
#if FC_RC_CH_ARM >= 0
    const rc_frame_t *f = &s.src[idx].frame;
    return (int)f->count > FC_RC_CH_ARM && f->ch_us[FC_RC_CH_ARM] > FC_RC_SWITCH_ON_US;
#else
    (void)idx;
    return true;
#endif
}

static void rc_update(uint32_t now_ms)
{
    if (rc_poll(&s.src[FC_RC_SRC_PPM].frame)) {
        s.src[FC_RC_SRC_PPM].ever = true;
        s.src[FC_RC_SRC_PPM].last_ms = now_ms;
    }

    const int prim = FC_RC_PRIMARY;
    const int sec = (prim == FC_RC_SRC_UART) ? FC_RC_SRC_PPM : FC_RC_SRC_UART;
    const bool flying = (s.st.state == FC_STATE_ARMED || s.st.state == FC_STATE_FAILSAFE);
    int active = FC_RC_SRC_NONE;
    if (src_alive(prim, now_ms)) {
        active = prim;
    } else if ((FC_RC_FALLBACK || !s.src[prim].ever) && src_alive(sec, now_ms) &&
               (!flying || s.st.rc_source == sec || src_arm_on(sec))) {
        /* Fallback (hoặc board không có nguồn ưu tiên). Đang bay mà nguồn
         * dự phòng có công tắc arm TẮT thì không chuyển sang — nếu chuyển,
         * FC sẽ disarm giữa không trung; để FAILSAFE tự hạ thì an toàn hơn. */
        active = sec;
    }

    if (active != (int)s.st.rc_source) {
        /* Đổi nguồn: công tắc arm phải được thấy TẮT trên nguồn mới rồi
         * mới arm được — tránh arm theo vị trí công tắc của nguồn kia. */
        s.arm_sw_prev = true;
        s.st.rc_source = (uint8_t)active;
    }
    if (active != FC_RC_SRC_NONE) {
        s.rc = s.src[active].frame;
    }
    s.st.rc_link = (active != FC_RC_SRC_NONE);
}

static bool hold_for(bool cond, uint32_t *since, uint32_t now_ms, uint32_t ms)
{
    if (!cond) {
        *since = 0;
        return false;
    }
    if (*since == 0) {
        *since = now_ms ? now_ms : 1u;
        return false;
    }
    return (now_ms - *since) >= ms;
}

static uint32_t arm_block_flags(void)
{
    uint32_t f = 0;
    if (s.st.state != FC_STATE_DISARMED) {
        f |= FC_ARMBLOCK_NOT_READY;
    }
    if (!s.st.rc_link) {
        f |= FC_ARMBLOCK_NO_LINK;
    }
    if (rc_ch(FC_RC_CH_THROTTLE) >= FC_THROTTLE_LOW_US) {
        f |= FC_ARMBLOCK_THROTTLE;
    }
    if (FC_RC_CH_ALTHOLD >= 0 && rc_switch(FC_RC_CH_ALTHOLD)) {
        f |= FC_ARMBLOCK_ALTHOLD_SW;
    }
    if (fc_absf(s.att.roll.angle_deg) > FC_ARM_MAX_TILT_DEG ||
        fc_absf(s.att.pitch.angle_deg) > FC_ARM_MAX_TILT_DEG) {
        f |= FC_ARMBLOCK_TILT;
    }
    if (vibe_busy()) {
        f |= FC_ARMBLOCK_BUSY;
    }
#if FC_RC_CH_ARM >= 0
    if (s.arm_sw_prev && rc_switch(FC_RC_CH_ARM)) {
        f |= FC_ARMBLOCK_SWITCH_EDGE;
    }
#endif
    return f;
}

static void state_update(uint32_t now_ms)
{
    const bool link = s.st.rc_link;

    if (s.st.state != FC_STATE_FAULT && s.imu_fail_run >= FC_IMU_FAIL_LIMIT) {
        set_state(FC_STATE_FAULT);
    }

    switch (s.st.state) {
    case FC_STATE_FAULT:
        break;

    case FC_STATE_CALIBRATING:
        if (s.gyro_cal_done && s.st.baro_ok && !s.baro_ref_done &&
            (now_ms - s.gyro_cal_done_ms) >= FC_BARO_REF_TIMEOUT_MS) {
            s.st.baro_ok = false;              /* baro không ra mẫu mới */
        }
        if (s.gyro_cal_done && (s.baro_ref_done || !s.st.baro_ok)) {
            set_state(FC_STATE_DISARMED);
        }
        break;

    case FC_STATE_DISARMED: {
        const uint32_t block = arm_block_flags();
        s.st.arm_block = block;
#if FC_RC_CH_ARM >= 0
        const bool sw = link && rc_switch(FC_RC_CH_ARM);
        if (sw && !s.arm_sw_prev && block == 0u) {
            set_state(FC_STATE_ARMED);
        }
        if (link) {
            s.arm_sw_prev = sw;              /* chỉ cập nhật khi có link */
        }
#else
        const bool gesture = link && rc_ch(FC_RC_CH_THROTTLE) < FC_THROTTLE_LOW_US &&
                             rc_ch(FC_RC_CH_YAW) > STICK_HIGH_US;
        if (hold_for(gesture, &s.stick_arm_since_ms, now_ms, FC_ARM_STICK_HOLD_MS) &&
            (block & ~(uint32_t)FC_ARMBLOCK_THROTTLE) == 0u) {
            s.stick_arm_since_ms = 0;
            set_state(FC_STATE_ARMED);
        }
#endif
        break;
    }

    case FC_STATE_ARMED: {
        s.st.arm_block = 0;
        if (!link) {
            set_state(FC_STATE_FAILSAFE);
            break;
        }
#if FC_RC_CH_ARM >= 0
        const bool sw = rc_switch(FC_RC_CH_ARM);
        s.arm_sw_prev = sw;
        if (!sw) {
            set_state(FC_STATE_DISARMED);
            break;
        }
#else
        const bool gesture = rc_ch(FC_RC_CH_THROTTLE) < FC_THROTTLE_LOW_US &&
                             rc_ch(FC_RC_CH_YAW) < STICK_LOW_US && !s.st.althold;
        if (hold_for(gesture, &s.stick_disarm_since_ms, now_ms, FC_ARM_STICK_HOLD_MS)) {
            s.stick_disarm_since_ms = 0;
            set_state(FC_STATE_DISARMED);
            break;
        }
#endif
        const bool tilted = fc_absf(s.att.roll.angle_deg) > FC_CRASH_TILT_DEG ||
                            fc_absf(s.att.pitch.angle_deg) > FC_CRASH_TILT_DEG;
        if (hold_for(tilted, &s.crash_since_ms, now_ms, FC_CRASH_TIME_MS)) {
            set_state(FC_STATE_DISARMED);      /* lật / va chạm */
        }
        break;
    }

    case FC_STATE_FAILSAFE:
        if (hold_for(link, &s.fs_link_since_ms, now_ms, FC_FS_RECOVER_MS)) {
#if FC_RC_CH_ARM >= 0
            if (!rc_switch(FC_RC_CH_ARM)) {
                set_state(FC_STATE_DISARMED);
                break;
            }
#endif
            set_state(FC_STATE_ARMED);
            /* Công tắc giữ độ cao vẫn bật: giữ tại độ cao hiện tại với ga
             * hover đang dùng, tránh nhảy ga theo vị trí cần. */
            const bool hold = (FC_RC_CH_ALTHOLD >= 0) && rc_switch(FC_RC_CH_ALTHOLD) &&
                              s.st.baro_ok && s.baro_ref_done;
            s.althold_sw_prev = hold;
            s.st.althold = hold;
            if (hold) {
                s.alt_sp_cm = alt_ekf_alt_cm(&s.ekf);
                pid_reset(&s.pid_alt);
            }
            break;
        }
        if ((now_ms - s.fs_start_ms) >= FC_FS_DISARM_MS) {
            set_state(FC_STATE_DISARMED);
        }
        break;
    }
}

/* ------------------------------------------------------------------ */
/*  điều khiển                                                         */
/* ------------------------------------------------------------------ */

static void control_update(void)
{
    const bool armed = (s.st.state == FC_STATE_ARMED);
    const bool fs = (s.st.state == FC_STATE_FAILSAFE);

    if (!armed && !fs) {
        s.st.throttle_us = (float)FC_MOTOR_OFF_US;
        motors_off();
        return;
    }

    const float dt = FC_DT_S;
    const bool alt_valid = s.st.baro_ok && s.baro_ref_done;
    float roll_sp = 0.0f, pitch_sp = 0.0f, yaw_rate_sp = 0.0f;
    float thr;
    bool on_ground = false;

    if (armed) {
        roll_sp = rc_expo(rc_stick_norm(rc_ch(FC_RC_CH_ROLL), FC_STICK_DEADBAND),
                          FC_STICK_EXPO) * FC_MAX_ANGLE_DEG;
        pitch_sp = rc_expo(rc_stick_norm(rc_ch(FC_RC_CH_PITCH), FC_STICK_DEADBAND),
                           FC_STICK_EXPO) * FC_MAX_ANGLE_DEG;
        roll_sp = fc_clampf(roll_sp, -FC_MAX_TILT_DEG, FC_MAX_TILT_DEG);
        pitch_sp = fc_clampf(pitch_sp, -FC_MAX_TILT_DEG, FC_MAX_TILT_DEG);
        yaw_rate_sp = rc_stick_norm(rc_ch(FC_RC_CH_YAW), FC_STICK_DEADBAND) *
                      FC_YAW_RATE_MAX_DPS;

        const float thr_stick = (float)rc_ch(FC_RC_CH_THROTTLE);

        /* --- giữ độ cao --- */
        const bool sw = (FC_RC_CH_ALTHOLD >= 0) && rc_switch(FC_RC_CH_ALTHOLD) && alt_valid;
        if (sw && !s.althold_sw_prev) {
            s.st.althold = true;
            s.st.hover_us = fc_clampf(thr_stick, (float)FC_MOTOR_IDLE_US,
                                      (float)FC_THROTTLE_MAX_US);
            s.alt_sp_cm = alt_ekf_alt_cm(&s.ekf);
            pid_reset(&s.pid_alt);
            pid_reset(&s.pid_vel);
        }
        if (!sw) {
            s.st.althold = false;
        }
        s.althold_sw_prev = sw;

        if (s.st.althold) {
            const float alt = alt_ekf_alt_cm(&s.ekf);
            s.alt_sp_cm += rc_stick_norm((uint16_t)thr_stick, FC_STICK_DEADBAND) *
                           FC_ALT_STICK_RATE_CMS * dt;
            s.alt_sp_cm = fc_clampf(s.alt_sp_cm, alt - FC_ALT_SP_LEAD_CM,
                                    alt + FC_ALT_SP_LEAD_CM);
            const float v_sp = pid_update(&s.pid_alt, s.alt_sp_cm, alt, dt);
            thr = s.st.hover_us +
                  pid_update(&s.pid_vel, v_sp, alt_ekf_vel_cms(&s.ekf), dt);
        } else {
            thr = thr_stick;
            on_ground = thr_stick < (float)FC_THROTTLE_LOW_US;
        }
    } else {
        /* --- failsafe: giữ ngang, tự hạ --- */
        const float hover = s.st.althold ? s.st.hover_us : s.hover_lpf.y;
        if (alt_valid) {
            thr = hover + pid_update(&s.pid_vel, -FC_FS_DESCENT_CMS,
                                     alt_ekf_vel_cms(&s.ekf), dt);
        } else {
            thr = (FC_FS_THROTTLE_US > 0) ? (float)FC_FS_THROTTLE_US : hover;
        }
    }

    thr = fc_clampf(thr, (float)FC_MOTOR_IDLE_US, (float)FC_THROTTLE_MAX_US);
    s.st.throttle_us = thr;

    uint16_t out[4];
    if (on_ground) {
        /* Ga ở đáy, chưa cất cánh: motor idle, xoá tích phân (thay cho
         * "cắt motor" của V1 — giờ disarm bằng công tắc/cần). */
        for (int i = 0; i < 3; i++) {
            pid_reset(&s.pid_rate[i]);
        }
        pid_reset(&s.pid_angle[0]);
        pid_reset(&s.pid_angle[1]);
        for (int i = 0; i < 4; i++) {
            out[i] = FC_MOTOR_IDLE_US;
        }
        motors_write(out);
        return;
    }

    const float rate_sp_r = pid_update(&s.pid_angle[0], roll_sp, s.att.roll.angle_deg, dt);
    const float rate_sp_p = pid_update(&s.pid_angle[1], pitch_sp, s.att.pitch.angle_deg, dt);

    const float u_r = pid_update(&s.pid_rate[0], rate_sp_r, s.gyro.x, dt);
    const float u_p = pid_update(&s.pid_rate[1], rate_sp_p, s.gyro.y, dt);
    const float u_y = pid_update(&s.pid_rate[2], yaw_rate_sp, s.gyro.z, dt);

    mixer_mix(&s.mixer, thr, u_r, u_p, u_y, out);
    motors_write(out);

    /* Ước lượng ga hover cho failsafe khi đang bay ổn định. */
    if (armed && !s.st.althold &&
        (!alt_valid || fc_absf(alt_ekf_vel_cms(&s.ekf)) < HOVER_VEL_GATE_CMS)) {
        pt1_apply(&s.hover_lpf, thr);
    }
    if (!s.st.althold) {
        s.st.hover_us = s.hover_lpf.y;
    }
}

/* ------------------------------------------------------------------ */
/*  telemetry                                                          */
/* ------------------------------------------------------------------ */

static void send_param_line(const fc_param_desc_t *d)
{
    tlm_line_t l;
    tlm_line_begin(&l);
    tlm_line_str(&l, "P,");
    tlm_line_str(&l, d->name);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, *d->value, 4);
    tlm_line_send(&l);
}

static void send_reply(const char *tag, const char *a, const char *b)
{
    tlm_line_t l;
    tlm_line_begin(&l);
    tlm_line_str(&l, tag);
    if (a) {
        tlm_line_char(&l, ',');
        tlm_line_str(&l, a);
    }
    if (b) {
        tlm_line_char(&l, ',');
        tlm_line_str(&l, b);
    }
    tlm_line_send(&l);
}

static void send_status(void)
{
    tlm_line_t l;
    tlm_line_begin(&l);
    tlm_line_str(&l, "S,");
    tlm_line_uint(&l, (uint32_t)s.st.state);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.arm_block);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.rc_link ? 1u : 0u);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.baro_ok ? 1u : 0u);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.althold ? 1u : 0u);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.exec_max_us);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.period_max_us);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.overruns);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, rc_error_count());
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, tlm_drop_count());
    tlm_line_char(&l, ',');
    tlm_line_float(&l, s.st.acc_bias, 1);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, s.st.hover_us, 0);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.rc_source);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.rcl_frames);
    tlm_line_char(&l, ',');
    tlm_line_uint(&l, s.st.rcl_errors);
    tlm_line_send(&l);
}

static void send_flight(void)
{
    /* Giữ đúng 9 trường của V1 để web tune cũ dùng lại được. */
    tlm_line_t l;
    tlm_line_begin(&l);
    tlm_line_str(&l, "T,");
    tlm_line_float(&l, s.st.roll_deg, 1);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, s.st.pitch_deg, 1);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, s.st.yaw_deg, 1);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, s.st.rate_dps[0], 0);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, s.st.rate_dps[1], 0);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, s.st.rate_dps[2], 0);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, s.st.alt_cm, 0);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, s.st.vbat_v, 1);
    tlm_line_send(&l);
}

/* Tách token theo ',' (C99 thuần không có strtok_r). */
static char *next_tok(char **cursor)
{
    char *start = *cursor;
    if (!start || *start == '\0') {
        return NULL;
    }
    char *comma = strchr(start, ',');
    if (comma) {
        *comma = '\0';
        *cursor = comma + 1;
    } else {
        *cursor = start + strlen(start);
    }
    return start;
}

static void on_cmd(char *line, void *arg)
{
    (void)arg;
    char *cur = line;
    char *cmd = next_tok(&cur);
    if (!cmd) {
        return;
    }

    if (strcmp(cmd, "SET") == 0) {
        char *name = next_tok(&cur);
        char *val = next_tok(&cur);
        if (!name || !val) {
            send_reply("ERR", "FORMAT", NULL);
            return;
        }
        char *end = NULL;
        const float v = strtof(val, &end);
        if (end == val) {
            send_reply("ERR", "VALUE", name);
            return;
        }
        switch (fc_params_set(name, v)) {
        case FC_PARAM_OK: {
            tlm_line_t l;
            tlm_line_begin(&l);
            tlm_line_str(&l, "OK,");
            tlm_line_str(&l, name);
            tlm_line_char(&l, ',');
            tlm_line_float(&l, v, 4);
            tlm_line_send(&l);
            break;
        }
        case FC_PARAM_UNKNOWN: send_reply("ERR", "UNKNOWN", name); break;
        case FC_PARAM_RANGE:   send_reply("ERR", "RANGE", name);   break;
        default:               send_reply("ERR", "VALUE", name);   break;
        }
    } else if (strcmp(cmd, "GET") == 0) {
        char *name = next_tok(&cur);
        const fc_param_desc_t *d = name ? fc_params_find(name) : NULL;
        if (d) {
            send_param_line(d);
        } else {
            send_reply("ERR", "UNKNOWN", name);
        }
    } else if (strcmp(cmd, "SAVE") == 0 || strcmp(cmd, "DUMP") == 0) {
        s.dump_idx = 0;                       /* gửi dần, 1 dòng/vòng */
    } else if (strcmp(cmd, "VIBE") == 0) {
        char *axis = next_tok(&cur);
        if (s.st.state == FC_STATE_ARMED || s.st.state == FC_STATE_FAILSAFE) {
            send_reply("ERR", "ARMED", NULL);
        } else if (axis) {
            vibe_select_axis((uint8_t)atoi(axis));
            send_reply("OK", "VIBE_AXIS", axis);
        } else if (!vibe_start()) {
            send_reply("ERR", "NODATA", NULL);
        }
    } else if (strcmp(cmd, "ACCCAL") == 0) {
        if (s.st.state != FC_STATE_DISARMED) {
            send_reply("ERR", "STATE", NULL);
        } else {
            s.acccal_left = ACCCAL_SAMPLES;
            s.acccal_sum[0] = s.acccal_sum[1] = s.acccal_sum[2] = 0.0f;
            send_reply("OK", "ACCCAL", NULL);
        }
    } else if (strcmp(cmd, "STATUS") == 0) {
        char *opt = next_tok(&cur);
        if (opt && strcmp(opt, "RESET") == 0) {
            fc_reset_stats();
        }
        send_status();
    } else {
        send_reply("ERR", "CMD", cmd);
    }
}

/* Đo offset accel khi drone nằm phẳng: offset = kỳ vọng - trung bình,
 * kỳ vọng (0, 0, dấu_Z * 1 g) trong hệ trục cảm biến. In ra dòng
 * "ACC,<x>,<y>,<z>,<|g|>" để chép vào FC_ACC_OFFSET_*_G. */
static void acccal_update(void)
{
    if (s.acccal_left == 0u) {
        return;
    }
    if (s.st.state != FC_STATE_DISARMED) {
        s.acccal_left = 0u;
        send_reply("ERR", "ACCCAL", "ABORT");
        return;
    }
    s.acccal_sum[0] += s.acc_raw.x;
    s.acccal_sum[1] += s.acc_raw.y;
    s.acccal_sum[2] += s.acc_raw.z;
    if (--s.acccal_left > 0u) {
        return;
    }
    const float n = (float)ACCCAL_SAMPLES;
    const float mx = s.acccal_sum[0] / n;
    const float my = s.acccal_sum[1] / n;
    const float mz = s.acccal_sum[2] / n;
    tlm_line_t l;
    tlm_line_begin(&l);
    tlm_line_str(&l, "ACC,");
    tlm_line_float(&l, -mx, 4);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, -my, 4);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, FC_IMU_SIGN_Z - mz, 4);
    tlm_line_char(&l, ',');
    tlm_line_float(&l, sqrtf(mx * mx + my * my + mz * mz), 4);
    tlm_line_send(&l);
}

static void rcl_status_update(uint32_t now_ms)
{
#if FC_RCL_STATUS_HZ > 0
    sm_hal_uart_t *ru = s.b->rc_uart;
    if (!ru || (int32_t)(now_ms - s.rcl_next_ms) < 0) {
        return;
    }
    s.rcl_next_ms = now_ms + 1000u / FC_RCL_STATUS_HZ;

    rcl_status_t st;
    st.state = (uint8_t)s.st.state;
    st.flags = (uint8_t)((s.st.rc_link ? RCL_ST_LINK : 0u) |
                         (s.st.baro_ok ? RCL_ST_BARO : 0u) |
                         (s.st.althold ? RCL_ST_ALTHOLD : 0u) |
                         (s.st.vbat_low ? RCL_ST_VBAT_LOW : 0u) |
                         (s.st.rc_source == FC_RC_SRC_UART ? RCL_ST_SRC_UART : 0u) |
                         (s.st.rc_source == FC_RC_SRC_PPM ? RCL_ST_SRC_PPM : 0u));
    st.roll_cdeg = (int16_t)fc_clampf(s.st.roll_deg * 100.0f, -32767.0f, 32767.0f);
    st.pitch_cdeg = (int16_t)fc_clampf(s.st.pitch_deg * 100.0f, -32767.0f, 32767.0f);
    st.yaw_cdeg = (int16_t)fc_clampf(s.st.yaw_deg * 100.0f, -32767.0f, 32767.0f);
    st.alt_cm = (int32_t)s.st.alt_cm;
    st.vbat_mv = (uint16_t)fc_clampf(s.st.vbat_v * 1000.0f, 0.0f, 65535.0f);

    uint8_t frame[RCL_FRAME_MAX];
    const size_t n = rcl_encode_status(frame, sizeof(frame), s.rcl_seq, &st);
    const int32_t free_bytes = sm_hal_uart_tx_free(ru);
    if (n > 0u && free_bytes >= (int32_t)n) {          /* đủ chỗ mới gửi, không cắt khung */
        sm_hal_uart_write(ru, frame, (uint32_t)n);
        s.rcl_seq++;
    }
#else
    (void)now_ms;
#endif
}

static void telemetry_update(uint32_t now_ms)
{
    rcl_status_update(now_ms);

    if (s.dump_idx >= 0) {
        const fc_param_desc_t *d = fc_params_at((size_t)s.dump_idx);
        if (d) {
            send_param_line(d);
            s.dump_idx++;
        } else {
            send_reply("P", "END", NULL);
            s.dump_idx = -1;
        }
    }

    if ((int32_t)(now_ms - s.tlm_next_ms) >= 0) {
        s.tlm_next_ms = now_ms + 1000u / FC_TLM_RATE_HZ;
        send_flight();
    }
    if ((int32_t)(now_ms - s.status_next_ms) >= 0) {
        s.status_next_ms = now_ms + 1000u / FC_TLM_STATUS_RATE_HZ;
        send_status();
    }

    if (s.st.state != FC_STATE_ARMED && s.st.state != FC_STATE_FAILSAFE) {
        vibe_step();
    }
}

/* ------------------------------------------------------------------ */
/*  LED                                                                */
/* ------------------------------------------------------------------ */

static void leds_update(uint32_t now_ms)
{
    const bool blink_fast = ((now_ms / 100u) & 1u) != 0u;   /* 5 Hz */
    const bool blink_slow = ((now_ms / 500u) & 1u) != 0u;   /* 1 Hz */
    bool g = false, r = false;

    switch (s.st.state) {
    case FC_STATE_FAULT:       g = false;      r = blink_fast;        break;
    case FC_STATE_CALIBRATING: g = false;      r = true;              break;
    case FC_STATE_DISARMED:    g = blink_slow; r = !s.st.rc_link;     break;
    case FC_STATE_ARMED:       g = true;       r = s.st.vbat_low && blink_slow; break;
    case FC_STATE_FAILSAFE:    g = true;       r = blink_fast;        break;
    }
    led(s.b->led_green, g);
    led(s.b->led_red, r);
}

/* ------------------------------------------------------------------ */
/*  fc_step                                                            */
/* ------------------------------------------------------------------ */

void fc_step(void)
{
    if (!s.b) {
        return;
    }
    const uint32_t t0 = sm_hal_sys_get_us();
    const uint32_t now_ms = sm_hal_sys_get_ms();

    if (s.stepped) {
        const uint32_t period = t0 - s.last_step_us;
        if (period > s.st.period_max_us) {
            s.st.period_max_us = period;
        }
        if (period > (FC_LOOP_PERIOD_US * 3u) / 2u) {
            s.st.overruns++;
        }
    }
    s.last_step_us = t0;
    s.stepped = true;

    if (s.st.state != FC_STATE_FAULT) {
        if (imu_update()) {
            if (s.gyro_cal_done) {
                attitude_update(&s.att, &s.gyro, &s.acc, FC_DT_S);
                if (s.st.state == FC_STATE_ARMED) {
                    const float axis_val[3] = { s.gyro_raw.x, s.gyro_raw.y, s.gyro_raw.z };
                    vibe_push(axis_val[vibe_axis()]);
                }
            }
        }
        baro_update();
    }
    uart_rx_pump(now_ms);
    rc_update(now_ms);
    vbat_update(now_ms);
    state_update(now_ms);
    control_update();

    /* trạng thái công khai */
    s.st.roll_deg = s.att.roll.angle_deg;
    s.st.pitch_deg = s.att.pitch.angle_deg;
    s.st.yaw_deg = s.att.yaw_deg;
    s.st.rate_dps[0] = s.gyro.x;
    s.st.rate_dps[1] = s.gyro.y;
    s.st.rate_dps[2] = s.gyro.z;
    s.st.alt_cm = alt_ekf_alt_cm(&s.ekf);
    s.st.vel_cms = alt_ekf_vel_cms(&s.ekf);
    s.st.acc_bias = alt_ekf_bias(&s.ekf);

    acccal_update();
    telemetry_update(now_ms);
    leds_update(now_ms);

    const uint32_t exec = sm_hal_sys_get_us() - t0;
    if (exec > s.st.exec_max_us) {
        s.st.exec_max_us = exec;
    }
}

fc_state_t fc_get_state(void)
{
    return s.st.state;
}

const fc_status_t *fc_get_status(void)
{
    return &s.st;
}

void fc_reset_stats(void)
{
    s.st.exec_max_us = 0;
    s.st.period_max_us = 0;
    s.st.overruns = 0;
}
