/* test_main.c — unit test + test tích hợp fc_sdk trên PC. */
#include <stdio.h>
#include <math.h>
#include <string.h>

#include "sm_hal_host.h"
#include "sm_hal_sys.h"
#include "sm_ringbuf.h"
#include "filters.h"
#include "pid.h"
#include "alt_ekf.h"
#include "rc_ppm.h"
#include "mixer.h"
#include "params.h"
#include "telemetry.h"
#include "fc.h"
#include "rc_link.h"
#include "rc_ctrl.h"
#include "esc_dshot.h"
#include "sim_devices.h"

static int g_fail, g_pass;
#define CHECK(c) do { if (c) { g_pass++; } else { g_fail++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)
#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (float)(tol))

/* ------------------------------------------------------------------ */

static float sine_gain(biquad_t *f, float freq, float fs)
{
    float peak = 0.0f;
    for (int i = 0; i < 4000; i++) {
        const float y = biquad_apply(f, sinf(2.0f * 3.14159265f * freq * (float)i / fs));
        if (i > 3000 && fabsf(y) > peak) peak = fabsf(y);
    }
    return peak;
}

static void test_filters(void)
{
    printf("filters\n");
    biquad_t f;
    biquad_init_lpf(&f, 100.0f, 500.0f);
    float y = 0.0f;
    for (int i = 0; i < 500; i++) y = biquad_apply(&f, 1.0f);
    CHECK_NEAR(y, 1.0f, 1e-3f);
    biquad_init_lpf(&f, 100.0f, 500.0f);
    CHECK(sine_gain(&f, 200.0f, 500.0f) < 0.35f);
    biquad_init_lpf(&f, 100.0f, 500.0f);
    CHECK(sine_gain(&f, 10.0f, 500.0f) > 0.95f);

    biquad_init_notch(&f, 150.0f, 40.0f, 500.0f);
    CHECK(sine_gain(&f, 150.0f, 500.0f) < 0.05f);
    biquad_init_notch(&f, 150.0f, 40.0f, 500.0f);
    CHECK(sine_gain(&f, 30.0f, 500.0f) > 0.9f);

    biquad_init_lpf(&f, 0.0f, 500.0f);            /* passthrough */
    CHECK_NEAR(biquad_apply(&f, 0.7f), 0.7f, 1e-6f);
}

static void test_pid(void)
{
    printf("pid\n");
    float kp = 2.0f, ki = 0.0f, kd = 0.0f;
    fc_pid_t p;
    pid_init(&p, &kp, &ki, &kd, 10.0f, 100.0f, 0.0f, 500.0f);
    CHECK_NEAR(pid_update(&p, 5.0f, 0.0f, 0.002f), 10.0f, 1e-5f);
    CHECK_NEAR(pid_update(&p, 500.0f, 0.0f, 0.002f), 100.0f, 1e-5f);   /* kẹp out */

    ki = 1000.0f; kp = 0.0f;
    pid_reset(&p);
    for (int i = 0; i < 100; i++) pid_update(&p, 1.0f, 0.0f, 0.002f);
    CHECK_NEAR(p.integ, 10.0f, 1e-4f);                                  /* kẹp I */

    /* D trên giá trị đo: nhảy setpoint không tạo xung D */
    ki = 0.0f; kp = 0.0f; kd = 1.0f;
    pid_reset(&p);
    pid_update(&p, 0.0f, 0.0f, 0.002f);
    CHECK_NEAR(pid_update(&p, 50.0f, 0.0f, 0.002f), 0.0f, 1e-6f);
    CHECK(pid_update(&p, 50.0f, 1.0f, 0.002f) < 0.0f);                 /* đo tăng -> D âm */
}

static void test_ekf(void)
{
    printf("alt_ekf\n");
    alt_ekf_t e;
    alt_ekf_init(&e, 900.0f, 0.09f, 900.0f, 60.0f);
    const float bias = 20.0f;              /* accel lệch 20 cm/s², drone đứng yên */
    for (int i = 0; i < 500 * 120; i++) {
        alt_ekf_predict(&e, bias, 0.002f);
        if (i % 10 == 0) alt_ekf_update_baro(&e, 0.0f);
    }
    CHECK_NEAR(alt_ekf_bias(&e), bias, 2.0f);
    CHECK_NEAR(alt_ekf_vel_cms(&e), 0.0f, 3.0f);
    CHECK_NEAR(alt_ekf_alt_cm(&e), 0.0f, 10.0f);

    alt_ekf_init(&e, 900.0f, 0.09f, 900.0f, 60.0f);
    for (int i = 0; i < 500 * 60; i++) {   /* baro hỏng báo leo dốc: bias bị kẹp */
        alt_ekf_predict(&e, 0.0f, 0.002f);
        if (i % 10 == 0) alt_ekf_update_baro(&e, (float)i * 10.0f);
    }
    CHECK(fabsf(alt_ekf_bias(&e)) <= 60.0f);
}

/* ---- RC ---- */
static uint32_t g_ppm_t;

static void ppm_start(void)
{
    g_ppm_t = 1000;
    rc_ppm_on_edge(g_ppm_t, NULL);
    g_ppm_t += 6000;
    rc_ppm_on_edge(g_ppm_t, NULL);
}

static void ppm_frame(const uint16_t ch[8])
{
    for (int i = 0; i < 8; i++) {
        g_ppm_t += ch[i];
        rc_ppm_on_edge(g_ppm_t, NULL);
    }
    g_ppm_t += 6000;
    rc_ppm_on_edge(g_ppm_t, NULL);           /* sync: công bố frame */
}

static void test_rc(void)
{
    printf("rc_ppm\n");
    rc_init();
    rc_frame_t f;
    CHECK(!rc_poll(&f));
    ppm_start();
    const uint16_t ch[8] = { 1500, 1600, 1000, 1400, 2000, 1000, 1500, 1500 };
    ppm_frame(ch);
    CHECK(rc_poll(&f));
    CHECK(f.count == 8);
    CHECK(f.ch_us[1] == 1600 && f.ch_us[4] == 2000);
    CHECK(!rc_poll(&f));                     /* không có frame mới */

    uint16_t bad[8];
    memcpy(bad, ch, sizeof(bad));
    bad[3] = 500;                            /* xung ngoài dải -> bỏ cả frame */
    ppm_frame(bad);
    CHECK(!rc_poll(&f));
    CHECK(rc_error_count() == 1);
    CHECK(f.ch_us[3] == 1400);

    CHECK_NEAR(rc_stick_norm(1500, 0.03f), 0.0f, 1e-6f);
    CHECK_NEAR(rc_stick_norm(1510, 0.03f), 0.0f, 1e-6f);
    CHECK_NEAR(rc_stick_norm(2000, 0.03f), 1.0f, 1e-6f);
    CHECK(rc_stick_norm(1520, 0.03f) > 0.0f && rc_stick_norm(1520, 0.03f) < 0.02f);
    CHECK_NEAR(rc_expo(0.5f, 0.5f) * 55.0f, 17.19f, 0.05f);
}

static void test_mixer(void)
{
    printf("mixer\n");
    mixer_t m;
    uint16_t o[4];
    mixer_init_quadx(&m, 1180.0f, 2000.0f);
    mixer_mix(&m, 1500.0f, 0.0f, 0.0f, 0.0f, o);
    CHECK(o[0] == 1500 && o[1] == 1500 && o[2] == 1500 && o[3] == 1500);

    mixer_mix(&m, 1500.0f, 100.0f, 0.0f, 0.0f, o);      /* roll +: M3, M4 tăng */
    CHECK(o[0] == 1400 && o[1] == 1400 && o[2] == 1600 && o[3] == 1600);

    mixer_mix(&m, 1200.0f, 100.0f, 0.0f, 0.0f, o);      /* ga thấp: dịch lên, giữ chênh lệch */
    CHECK(o[0] == 1180 && o[2] == 1380);

    mixer_mix(&m, 1500.0f, 600.0f, 0.0f, 0.0f, o);      /* vượt dải: thu nhỏ */
    CHECK(o[0] == 1180 && o[2] == 2000);
}

static void test_params_tlm(void)
{
    printf("params + telemetry format\n");
    fc_params_set_defaults(&g_fc_params);
    CHECK(fc_params_set("PRateRoll", 1.6f) == FC_PARAM_OK);
    CHECK_NEAR(g_fc_params.rate_pitch_p, 1.6f, 1e-6f);   /* liên kết như V1 */
    CHECK(fc_params_set("PRatePitch", 1.2f) == FC_PARAM_OK);
    CHECK_NEAR(g_fc_params.rate_roll_p, 1.6f, 1e-6f);
    CHECK(fc_params_set("PRateRoll", 99.0f) == FC_PARAM_RANGE);
    CHECK(fc_params_set("Nope", 1.0f) == FC_PARAM_UNKNOWN);
    CHECK(fc_params_set("PRateRoll", NAN) == FC_PARAM_NAN);

    tlm_line_t l;
    tlm_line_begin(&l);
    tlm_line_float(&l, -12.345f, 2); tlm_line_char(&l, '|');
    tlm_line_float(&l, -0.04f, 1);   tlm_line_char(&l, '|');
    tlm_line_float(&l, 7.0f, 0);     tlm_line_char(&l, '|');
    tlm_line_int(&l, -2147483647 - 1);
    l.buf[l.len] = 0;
    CHECK(strcmp(l.buf, "-12.35|0.0|7|-2147483648") == 0);
}

static void test_dshot(void)
{
    printf("dshot\n");
    CHECK(esc_dshot_frame(1046, false) == 0x82C6u);           /* ví dụ chuẩn */
    CHECK(esc_dshot_frame(0, false) == 0x0000u);
    CHECK((esc_dshot_frame(ESC_DSHOT_CMD_BEEP1, true) >> 4) == 0x003u);
    CHECK(esc_dshot_frame(5000, false) == esc_dshot_frame(2047, false));
    CHECK(esc_dshot_from_us(900, 1000, 2000) == 0u);
    CHECK(esc_dshot_from_us(1000, 1000, 2000) == 0u);
    CHECK(esc_dshot_from_us(1001, 1000, 2000) == 50u);
    CHECK(esc_dshot_from_us(1180, 1000, 2000) == 408u);
    CHECK(esc_dshot_from_us(1500, 1000, 2000) == 1048u);
    CHECK(esc_dshot_from_us(2000, 1000, 2000) == 2047u);
    CHECK(esc_dshot_from_us(2200, 1000, 2000) == 2047u);

    sm_hal_dshot_t *d = sm_hal_dshot_init(NULL, 0, SM_HAL_DSHOT_600);
    CHECK(d != NULL);
    for (uint32_t i = 0; i < 4; i++) CHECK(sm_hal_dshot_add_channel(d, i) == (int32_t)i);
    const uint8_t idx[4] = { 3, 2, 0, 1 };                    /* motor -> kênh */
    const uint16_t us[4] = { 1000, 1500, 2000, 1180 };
    CHECK(esc_dshot_write_us(d, idx, us, 1000, 2000) == SM_ERR);   /* chưa start */
    CHECK(sm_hal_dshot_start(d) == SM_OK);
    CHECK(esc_dshot_write_us(d, idx, us, 1000, 2000) == SM_OK);
    CHECK(host_dshot_get_frame(d, 3) == esc_dshot_frame(0, false));
    CHECK(host_dshot_get_frame(d, 2) == esc_dshot_frame(1048, false));
    CHECK(host_dshot_get_frame(d, 0) == esc_dshot_frame(2047, false));
    CHECK(host_dshot_get_frame(d, 1) == esc_dshot_frame(408, false));
    CHECK(esc_dshot_command(d, idx, 0x1u, ESC_DSHOT_CMD_BEEP1) == SM_OK);
    CHECK(host_dshot_get_frame(d, 3) == esc_dshot_frame(1, true));
    CHECK(host_dshot_get_frame(d, 2) == esc_dshot_frame(0, false));
    CHECK(esc_dshot_command(d, idx, 0x1u, (esc_dshot_cmd_t)48) == SM_ERR_PARAM);
    sm_hal_dshot_deinit(d);
}

static void test_ringbuf(void)
{
    printf("ringbuf\n");
    uint8_t mem[8], out[8];
    sm_ringbuf_t rb;
    CHECK(sm_ringbuf_init(&rb, mem, 6) == SM_ERR_PARAM);
    CHECK(sm_ringbuf_init(&rb, mem, 8) == SM_OK);
    CHECK(sm_ringbuf_write(&rb, (const uint8_t *)"abcdefghij", 10) == 8);
    CHECK(sm_ringbuf_read(&rb, out, 3) == 3 && memcmp(out, "abc", 3) == 0);
    CHECK(sm_ringbuf_write(&rb, (const uint8_t *)"XYZ", 3) == 3);
    const uint8_t *p;
    CHECK(sm_ringbuf_peek_contig(&rb, &p) == 5);
    sm_ringbuf_skip(&rb, 5);
    CHECK(sm_ringbuf_read(&rb, out, 8) == 3 && memcmp(out, "XYZ", 3) == 0);
}

/* ------------------------------------------------------------------ */
/*  tích hợp: fc_init + fc_step với cảm biến mô phỏng                  */
/* ------------------------------------------------------------------ */

static sim_icm_t g_icm;
static sim_bmp_t g_bmp;
static host_spi_bus_t g_icm_bus = { sim_icm_xfer, &g_icm };
static host_spi_bus_t g_bmp_bus = { sim_bmp_xfer, &g_bmp };
static fc_board_t g_board;
static sm_hal_pwm_t *g_pwm;
static sm_hal_uart_t *g_uart;
static sm_hal_adc_t *g_adc;
static uint16_t g_rc[8];
static sm_hal_uart_t *g_rcu;          /* UART điều khiển riêng phía FC */
static sm_hal_uart_t *g_ctu;          /* UART của bộ điều khiển */
static sm_hal_uart_t *g_wire;         /* UART phía FC đang nối dây với bộ điều khiển */
static bool g_ctrl_on;
static bool g_rc_on;
static char g_tx[8192];
static size_t g_tx_len;

static void board_setup_once(void)
{
    static bool done;
    if (done) return;
    done = true;
    sm_hal_sys_init(NULL);
    g_board.imu_spi = sm_hal_spi_init(&g_icm_bus, sm_hal_io_init(NULL, 1), SM_HAL_SPI_MODE_3, 1000000);
    g_board.baro_spi = sm_hal_spi_init(&g_bmp_bus, sm_hal_io_init(NULL, 2), SM_HAL_SPI_MODE_3, 8000000);
    g_pwm = sm_hal_pwm_init(NULL, 1000000, 1.0f, 0.0f);
    for (int i = 0; i < 4; i++) {
        g_board.motor_pwm[i] = g_pwm;
        g_board.motor_index[i] = (uint8_t)sm_hal_pwm_add_channel(g_pwm, (uint32_t)i);
    }
    g_uart = sm_hal_uart_init(NULL, 115200, 1, 8);
    g_board.tlm_uart = g_uart;
    g_adc = sm_hal_adc_init(NULL, 3300);
    g_board.vbat_index = (uint8_t)sm_hal_adc_add_channel(g_adc, 0);
    g_board.vbat_adc = g_adc;
    g_rcu = sm_hal_uart_init(NULL, 115200, 1, 8);
    g_ctu = sm_hal_uart_init(NULL, 115200, 1, 8);
    g_board.led_green = sm_hal_io_init(NULL, 3);
    g_board.led_red = sm_hal_io_init(NULL, 4);
}

static void tx_append(const uint8_t *buf, uint32_t n)
{
    if (g_tx_len + n >= sizeof(g_tx) - 1) {
        /* giữ nửa sau */
        memmove(g_tx, g_tx + sizeof(g_tx) / 2, g_tx_len - sizeof(g_tx) / 2);
        g_tx_len -= sizeof(g_tx) / 2;
    }
    memcpy(g_tx + g_tx_len, buf, n);
    g_tx_len += n;
    g_tx[g_tx_len] = 0;
}

/* "Dây" giữa hai UART: TX bên này -> RX bên kia, cả hai chiều. */
static void wire_step(void)
{
    uint8_t buf[256];
    uint32_t n;
    if (g_wire) {
        while ((n = host_uart_take_tx(g_ctu, buf, sizeof(buf))) > 0) {
            host_uart_inject_rx(g_wire, buf, n);
        }
    }
    if (g_wire == g_rcu) {
        while ((n = host_uart_take_tx(g_rcu, buf, sizeof(buf))) > 0) {
            host_uart_inject_rx(g_ctu, buf, n);
        }
    } else {
        while ((n = host_uart_take_tx(g_rcu, buf, sizeof(buf))) > 0) {
        }
    }
    while ((n = host_uart_take_tx(g_uart, buf, sizeof(buf))) > 0) {
        tx_append(buf, n);
        if (g_wire == g_uart) {
            host_uart_inject_rx(g_ctu, buf, n);
        }
    }
}

static void run_ms(uint32_t ms)
{
    const uint32_t steps = ms * FC_LOOP_HZ / 1000u;
    for (uint32_t i = 0; i < steps; i++) {
        host_sys_advance_us(FC_LOOP_PERIOD_US);
        if (g_rc_on && (sm_hal_sys_get_us() / FC_LOOP_PERIOD_US) % 10u == 0u) {
            ppm_frame(g_rc);
        }
        if (g_ctrl_on && (sm_hal_sys_get_us() / FC_LOOP_PERIOD_US) % 10u == 5u) {
            rc_ctrl_step();                  /* bộ điều khiển gửi 50 Hz */
        }
        fc_step();
        wire_step();
    }
}

static void send_cmd(const char *s)
{
    host_uart_inject_rx(g_uart, (const uint8_t *)s, (uint32_t)strlen(s));
}

static bool tx_has(const char *s)
{
    const size_t n = strlen(s);
    for (size_t i = 0; i + n <= g_tx_len; i++) {   /* buffer có thể chứa byte 0 */
        if (memcmp(g_tx + i, s, n) == 0) return true;
    }
    return false;
}

static uint32_t motor(int i)
{
    return host_pwm_get_pulse_us(g_pwm, (uint8_t)i);
}

/* Accel mô phỏng nằm phẳng SAU khi cộng offset cấu hình. */
static void level(float gx, float gy, float gz)
{
    sim_icm_set(&g_icm, -FC_ACC_OFFSET_X_G, -FC_ACC_OFFSET_Y_G, 1.0f - FC_ACC_OFFSET_Z_G,
                gx, gy, gz);
}

static void fc_fresh_with(const fc_board_t *b)
{
    board_setup_once();
    sim_icm_init(&g_icm);
    level(0.3f, -0.2f, 0.1f);                                     /* gyro lệch nhẹ */
    sim_bmp_init(&g_bmp, 10);
    host_adc_set_mv(g_adc, 0, 1145);                              /* 12.6 V */
    const uint16_t rc0[8] = { 1500, 1500, 1000, 1500, 1000, 1000, 1500, 1500 };
    memcpy(g_rc, rc0, sizeof(g_rc));
    g_rc_on = true;
    g_tx_len = 0;
    g_tx[0] = 0;
    CHECK(fc_init(b) == SM_OK);
    ppm_start();
}

static void fc_fresh(void)
{
    fc_fresh_with(&g_board);
}

/* FC có UART điều khiển nối dây với bộ điều khiển (rc_ctrl). */
static void fc_fresh_rc(sm_hal_uart_t *fc_side)
{
    g_board.rc_uart = fc_side;
    g_wire = fc_side;
    g_ctrl_on = false;
    fc_fresh();
    uint8_t junk[512];
    while (host_uart_take_tx(g_ctu, junk, sizeof(junk)) > 0) {}
    rc_ctrl_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.uart = g_ctu;
    CHECK(rc_ctrl_init(&cfg) == SM_OK);
}

static void test_fc_flow(void)
{
    printf("fc: calib -> arm -> bay -> failsafe\n");
    fc_fresh();
    CHECK(host_pwm_running(g_pwm));
    CHECK(motor(0) == FC_MOTOR_OFF_US);
    CHECK(fc_get_state() == FC_STATE_CALIBRATING);

    g_rc[5] = 2000;                                  /* cấp nguồn khi công tắc arm đang bật */
    run_ms(1500);
    CHECK(fc_get_state() == FC_STATE_CALIBRATING);
    run_ms(2000);                                    /* 2 s gyro + 1 s baro */
    CHECK(fc_get_state() == FC_STATE_DISARMED);
    CHECK(fc_get_status()->baro_ok);
    CHECK(fc_get_status()->rc_link);
    CHECK_NEAR(fc_get_status()->vbat_v, 12.6f, 0.1f);
    CHECK(fabsf(fc_get_status()->rate_dps[0]) < 0.1f);   /* bias đã trừ */

    /* tự cân bằng giữ gyro bias, góc ~ 0 */
    CHECK_NEAR(fc_get_status()->roll_deg, 0.0f, 0.5f);

    /* công tắc arm bật từ lúc cấp nguồn -> phải gạt xuống rồi lên */
    run_ms(100);
    CHECK(fc_get_state() == FC_STATE_DISARMED);
    CHECK(fc_get_status()->arm_block & FC_ARMBLOCK_SWITCH_EDGE);
    g_rc[5] = 1000; run_ms(100);
    g_rc[2] = 1300; g_rc[5] = 2000; run_ms(100);      /* ga cao: chặn arm */
    CHECK(fc_get_state() == FC_STATE_DISARMED);
    CHECK(fc_get_status()->arm_block & FC_ARMBLOCK_THROTTLE);
    g_rc[5] = 1000; run_ms(100);
    g_rc[2] = 1000; g_rc[5] = 2000; run_ms(100);
    CHECK(fc_get_state() == FC_STATE_ARMED);
    CHECK(motor(0) == FC_MOTOR_IDLE_US && motor(3) == FC_MOTOR_IDLE_US);

    g_rc[2] = 1500; run_ms(500);
    CHECK(motor(0) > 1400 && motor(0) < 1600);

    /* alt hold + kéo ga về đáy: KHÔNG được cắt motor (lỗi của V1) */
    g_rc[4] = 2000; run_ms(200);
    CHECK(fc_get_status()->althold);
    g_rc[2] = 1000; run_ms(500);
    CHECK(fc_get_state() == FC_STATE_ARMED);
    CHECK(motor(0) >= FC_MOTOR_IDLE_US);

    /* RX failsafe: ga 900 µs -> mất link -> FAILSAFE, motor vẫn chạy */
    g_rc[2] = 900; run_ms(200);
    CHECK(fc_get_state() == FC_STATE_FAILSAFE);
    CHECK(motor(0) >= FC_MOTOR_IDLE_US);
    /* link về + công tắc giữ độ cao đang bật -> giữ độ cao, không nhảy ga */
    g_rc[2] = 1500; run_ms(500);
    CHECK(fc_get_state() == FC_STATE_ARMED);
    CHECK(fc_get_status()->althold);

    /* mất hẳn PPM -> FAILSAFE -> disarm sau FC_FS_DISARM_MS */
    g_rc_on = false;
    run_ms(300);
    CHECK(fc_get_state() == FC_STATE_FAILSAFE);
    run_ms(FC_FS_DISARM_MS);
    CHECK(fc_get_state() == FC_STATE_DISARMED);
    CHECK(motor(0) == FC_MOTOR_OFF_US && motor(2) == FC_MOTOR_OFF_US);

    /* có link lại nhưng công tắc arm vẫn bật -> không tự arm */
    g_rc_on = true; g_rc[2] = 1000; g_rc[4] = 1000;
    run_ms(300);
    CHECK(fc_get_state() == FC_STATE_DISARMED);

    /* telemetry */
    CHECK(tx_has("T,"));
    CHECK(tx_has("S,"));
}

static void test_fc_cmds(void)
{
    printf("fc: lệnh telemetry\n");
    fc_fresh();
    run_ms(3600);
    g_tx_len = 0; g_tx[0] = 0;
    send_cmd("SET,PRateRoll,1.8\n");
    run_ms(20);
    CHECK(tx_has("OK,PRateRoll,1.8000"));
    send_cmd("SET,PRateRoll,55\n");
    run_ms(20);
    CHECK(tx_has("ERR,RANGE,PRateRoll"));
    send_cmd("SET,Foo,1\r\n");
    run_ms(20);
    CHECK(tx_has("ERR,UNKNOWN,Foo"));
    send_cmd("GET,PRatePitch\n");
    run_ms(20);
    CHECK(tx_has("P,PRatePitch,1.8000"));
    send_cmd("SAVE\n");
    run_ms(200);
    CHECK(tx_has("P,DVelocityVertical,"));
    CHECK(tx_has("P,END"));
    send_cmd("VIBE\n");
    run_ms(20);
    CHECK(tx_has("ERR,NODATA"));

    /* ACCCAL: accel mô phỏng (0.02, -0.01, 0.98) -> offset (-0.02, 0.01, 0.02) */
    sim_icm_set(&g_icm, 0.02f, -0.01f, 0.98f, 0.0f, 0.0f, 0.0f);
    send_cmd("ACCCAL\n");
    run_ms(2500);
    CHECK(tx_has("OK,ACCCAL"));
    const char *a = strstr(g_tx, "ACC,");
    CHECK(a != NULL);
    if (a) {
        float ox = 0, oy = 0, oz = 0;
        sscanf(a, "ACC,%f,%f,%f", &ox, &oy, &oz);
        CHECK_NEAR(ox, -0.02f, 0.001f);
        CHECK_NEAR(oy, 0.01f, 0.001f);
        CHECK_NEAR(oz, 0.02f, 0.001f);
    }
}

static void test_fc_faults(void)
{
    printf("fc: lỗi IMU, lật\n");
    fc_fresh();
    run_ms(3600);
    g_rc[5] = 1000; run_ms(100);
    g_rc[5] = 2000; run_ms(100);
    CHECK(fc_get_state() == FC_STATE_ARMED);
    g_rc[2] = 1500; run_ms(200);

    /* lật 90 độ quanh trục roll -> disarm sau FC_CRASH_TIME_MS */
    sim_icm_set(&g_icm, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    run_ms(FC_CRASH_TIME_MS + 3000);
    CHECK(fc_get_state() == FC_STATE_DISARMED);

    level(0.0f, 0.0f, 0.0f);
    g_icm.fail = true;
    run_ms(100);
    CHECK(fc_get_state() == FC_STATE_FAULT);
    CHECK(motor(1) == FC_MOTOR_OFF_US);
}

static void test_baro_stuck(void)
{
    printf("fc: baro không ra mẫu mới\n");
    fc_fresh();
    g_bmp.drdy_every = 0xFFFFFFFFu;          /* không bao giờ drdy */
    run_ms(2500);
    CHECK(fc_get_state() == FC_STATE_CALIBRATING);
    run_ms(FC_BARO_REF_TIMEOUT_MS + 200);
    CHECK(fc_get_state() == FC_STATE_DISARMED);
    CHECK(!fc_get_status()->baro_ok);
    /* không baro: công tắc alt hold không có tác dụng nhưng vẫn bay được */
    g_rc[5] = 1000; run_ms(100);
    g_rc[5] = 2000; run_ms(100);
    CHECK(fc_get_state() == FC_STATE_ARMED);
}

static void test_vibe(void)
{
    printf("fc: phân tích rung\n");
    fc_fresh();
    run_ms(3600);
    g_rc[5] = 1000; run_ms(100);
    g_rc[5] = 2000; g_rc[2] = 1000; run_ms(100);
    CHECK(fc_get_state() == FC_STATE_ARMED);
    g_rc[2] = 1500;
    /* rung 150 Hz biên độ 20 °/s trên trục roll */
    for (uint32_t i = 0; i < 2 * FC_VIBE_SAMPLES; i++) {
        const float t = (float)i / (float)FC_LOOP_HZ;
        level(20.0f * sinf(2.0f * 3.14159265f * 150.0f * t), 0.0f, 0.0f);
        run_ms(1000 / FC_LOOP_HZ);
    }
    level(0.0f, 0.0f, 0.0f);
    g_rc[5] = 1000; run_ms(100);
    CHECK(fc_get_state() == FC_STATE_DISARMED);
    g_tx_len = 0; g_tx[0] = 0;
    send_cmd("VIBE\n");
    run_ms(2000);
    const char *p = strstr(g_tx, "VPEAK,");
    CHECK(p != NULL);
    if (p) {
        int f = 0;
        sscanf(p, "VPEAK,%d", &f);
        CHECK(f >= 148 && f <= 152);
    }
}

static uint16_t dshot_val(sm_hal_dshot_t *d, int i)
{
    return (uint16_t)(host_dshot_get_frame(d, (uint8_t)i) >> 5);
}

static void test_fc_dshot(void)
{
    printf("fc: motor DShot\n");
    static fc_board_t b;
    static sm_hal_dshot_t *d;
    board_setup_once();
    if (!d) {
        d = sm_hal_dshot_init(NULL, 0, SM_HAL_DSHOT_600);
        for (uint32_t i = 0; i < 4; i++) (void)sm_hal_dshot_add_channel(d, i);
    }
    b = g_board;
    for (int i = 0; i < 4; i++) {
        b.motor_pwm[i] = NULL;
        b.motor_index[i] = (uint8_t)i;
    }
    b.motor_dshot = d;
    fc_fresh_with(&b);
    CHECK(host_dshot_running(d));
    CHECK(host_dshot_get_frame(d, 0) == 0u);
    run_ms(3600);
    CHECK(fc_get_state() == FC_STATE_DISARMED);
    const uint32_t w = host_dshot_writes(d);
    run_ms(100);
    CHECK(host_dshot_writes(d) - w == 100u * FC_LOOP_HZ / 1000u);   /* 1 khung / step */
    CHECK(dshot_val(d, 0) == 0u && dshot_val(d, 3) == 0u);

    g_rc[5] = 1000; run_ms(100);
    g_rc[5] = 2000; run_ms(100);
    CHECK(fc_get_state() == FC_STATE_ARMED);
    CHECK(fc_get_status()->motor_us[0] == FC_MOTOR_IDLE_US);
    CHECK(dshot_val(d, 0) == esc_dshot_from_us(FC_MOTOR_IDLE_US, FC_MOTOR_OFF_US, FC_MOTOR_MAX_US));
    g_rc[2] = 1500; run_ms(500);
    CHECK(dshot_val(d, 0) > 800u && dshot_val(d, 0) < 1300u);

    g_rc[5] = 1000; run_ms(100);
    CHECK(fc_get_state() == FC_STATE_DISARMED);
    CHECK(dshot_val(d, 0) == 0u && dshot_val(d, 2) == 0u);
}

static void test_rc_link_proto(void)
{
    printf("rc_link: giao thức\n");
    rcl_rc_t rc = { .count = 8, .flags = 0 };
    for (int i = 0; i < 8; i++) rc.ch_us[i] = (uint16_t)(1000 + 100 * i);
    uint8_t f[RCL_FRAME_MAX];
    const size_t n = rcl_encode_rc(f, sizeof(f), 7, &rc);
    CHECK(n == 5u + 18u + 2u);

    rcl_decoder_t d;
    rcl_decoder_init(&d);
    const uint8_t junk[] = { 0x00, 0xA5, 0x13, 'O', 'K', 0xA5 };   /* rác + sync giả */
    for (size_t i = 0; i < sizeof(junk); i++) CHECK(rcl_decode_byte(&d, junk[i]) == 0);
    uint8_t got = 0;
    for (size_t i = 0; i < n; i++) got = rcl_decode_byte(&d, f[i]);
    CHECK(got == RCL_MSG_RC);
    rcl_rc_t out;
    CHECK(rcl_parse_rc(&d, &out) && out.count == 8 && out.ch_us[7] == 1700);

    f[10] ^= 0x01;                                                  /* hỏng 1 bit */
    got = 0;
    for (size_t i = 0; i < n; i++) got = rcl_decode_byte(&d, f[i]);
    CHECK(got == 0 && d.crc_errors == 1);
    f[10] ^= 0x01;

    rcl_encode_rc(f, sizeof(f), 10, &rc);                           /* seq 7 -> 10: mất 2 */
    for (size_t i = 0; i < n; i++) got = rcl_decode_byte(&d, f[i]);
    CHECK(got == RCL_MSG_RC && d.seq_lost == 2);

    const rcl_status_t st = { 3, RCL_ST_LINK | RCL_ST_SRC_UART, -1234, 567, 18000, -250, 12450 };
    const size_t m = rcl_encode_status(f, sizeof(f), 1, &st);
    for (size_t i = 0; i < m; i++) got = rcl_decode_byte(&d, f[i]);
    rcl_status_t so;
    CHECK(got == RCL_MSG_STATUS && rcl_parse_status(&d, &so));
    CHECK(so.roll_cdeg == -1234 && so.alt_cm == -250 && so.vbat_mv == 12450 && so.state == 3);
    CHECK(rcl_encode(f, sizeof(f), 1, 0, NULL, 40) == 0);            /* payload quá dài */
}

static void test_rc_uart(void)
{
    printf("fc: điều khiển qua UART (2 UART nối nhau)\n");
    fc_fresh_rc(g_rcu);
    run_ms(3600);
    CHECK(fc_get_state() == FC_STATE_DISARMED);
    CHECK(fc_get_status()->rc_source == FC_RC_SRC_PPM);       /* chưa có UART: dùng PPM */

    g_ctrl_on = true;                                          /* bật bộ điều khiển */
    run_ms(200);
    CHECK(fc_get_status()->rc_source == FC_RC_SRC_UART);      /* UART là nguồn ưu tiên */
    CHECK(fc_get_status()->rcl_frames > 5);

    /* arm qua UART: công tắc kênh 6 tắt rồi bật */
    rc_ctrl_set_channel(5, 1000); run_ms(100);
    rc_ctrl_set_channel(5, 2000); run_ms(100);
    CHECK(fc_get_state() == FC_STATE_ARMED);
    rc_ctrl_set_channel(2, 1500); run_ms(300);
    CHECK(motor(0) > 1400 && motor(0) < 1600);

    rcl_status_t st;
    uint32_t age = 999;
    CHECK(rc_ctrl_fc_status(&st, &age));
    CHECK(age < 200 && st.state == FC_STATE_ARMED && (st.flags & RCL_ST_SRC_UART));

    /* bộ điều khiển mất; PPM còn sóng nhưng công tắc arm PPM TẮT:
     * không được chuyển sang PPM (sẽ disarm giữa trời) -> FAILSAFE */
    g_rc[5] = 1000; g_rc[2] = 1500;
    g_ctrl_on = false;
    run_ms(300);
    CHECK(fc_get_state() == FC_STATE_FAILSAFE);
    CHECK(motor(0) >= FC_MOTOR_IDLE_US);
    /* phi công bật công tắc arm trên tay cầm PPM -> lấy lại quyền */
    g_rc[5] = 2000;
    run_ms(500);
    CHECK(fc_get_state() == FC_STATE_ARMED);
    CHECK(fc_get_status()->rc_source == FC_RC_SRC_PPM);

    /* bộ điều khiển quay lại: nguồn ưu tiên UART thắng */
    g_ctrl_on = true;
    run_ms(200);
    CHECK(fc_get_status()->rc_source == FC_RC_SRC_UART);
    CHECK(fc_get_state() == FC_STATE_ARMED);

    /* khung đúng CRC nhưng giá trị kênh vô lý -> bị bỏ, đếm lỗi */
    const uint32_t err0 = fc_get_status()->rcl_errors;
    rcl_rc_t bad = { .count = 8 };
    for (int i = 0; i < 8; i++) bad.ch_us[i] = 5000;
    uint8_t f[RCL_FRAME_MAX];
    const size_t n = rcl_encode_rc(f, sizeof(f), 0, &bad);
    host_uart_inject_rx(g_rcu, f, (uint32_t)n);
    run_ms(20);
    CHECK(fc_get_status()->rcl_errors == err0 + 1);
    CHECK(motor(0) > 1300);

    /* bên gửi báo FAILSAFE (cờ trong khung) + không có PPM -> FAILSAFE */
    g_rc_on = false;
    run_ms(200);
    CHECK(fc_get_state() == FC_STATE_ARMED);                   /* UART vẫn sống */
    rc_ctrl_set_channel(5, 2000);
    g_ctrl_on = false;
    for (int k = 0; k < 10; k++) {                             /* gửi tay khung có cờ FS */
        rcl_rc_t fs = { .count = 8, .flags = RCL_RC_FLAG_FAILSAFE };
        for (int i = 0; i < 8; i++) fs.ch_us[i] = 1500;
        const size_t m = rcl_encode_rc(f, sizeof(f), (uint8_t)k, &fs);
        host_uart_inject_rx(g_rcu, f, (uint32_t)m);
        run_ms(20);
    }
    CHECK(fc_get_state() == FC_STATE_FAILSAFE);
    g_board.rc_uart = NULL;
    g_wire = NULL;
}

static void test_rc_uart_shared(void)
{
    printf("fc: rc_link và telemetry text chung 1 UART\n");
    fc_fresh_rc(g_uart);
    g_ctrl_on = true;
    run_ms(3600);
    CHECK(fc_get_status()->rc_source == FC_RC_SRC_UART);
    g_tx_len = 0; g_tx[0] = 0;
    send_cmd("SET,PRateRoll,1.9\n");
    run_ms(60);
    CHECK(tx_has("OK,PRateRoll,1.9000"));
    CHECK(!tx_has("ERR,CMD"));                    /* khung nhị phân không sinh trả lời rác */
    rc_ctrl_set_channel(5, 1000); run_ms(100);
    rc_ctrl_set_channel(5, 2000); run_ms(100);
    CHECK(fc_get_state() == FC_STATE_ARMED);
    rcl_status_t st;
    CHECK(rc_ctrl_fc_status(&st, NULL) && st.state == FC_STATE_ARMED);
    g_ctrl_on = false;
    g_board.rc_uart = NULL;
    g_wire = NULL;
}

int main(void)
{
    test_filters();
    test_pid();
    test_ekf();
    test_rc();
    test_mixer();
    test_params_tlm();
    test_ringbuf();
    test_dshot();
    test_fc_flow();
    test_fc_cmds();
    test_fc_faults();
    test_baro_stuck();
    test_vibe();
    test_rc_link_proto();
    test_rc_uart();
    test_rc_uart_shared();
    test_fc_dshot();
    printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
