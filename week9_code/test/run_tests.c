/* run_tests.c - Kiểm thử trên PC: chạy ĐÚNG mã nguồn drone và tay cầm, nối với nhau qua
 * đường RF giả (có thể mất gói / hỏng gói) và mô hình vật lý.
 *   Linux/WSL/MinGW:  sh test/run.sh */
#include "fc_config.h"
#include "quad_model.h"
#include "rc_app.h"
#include "safety.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int n_ok, n_fail;
#define CHECK(c, ...) do { int ok_ = !!(c); ok_ ? n_ok++ : n_fail++; \
    printf("  [%s] ", ok_ ? "DAT " : "HONG"); printf(__VA_ARGS__); printf("\n"); } while (0)

/* ================= Hệ thống mô phỏng đầy đủ ================= */
static struct {
    uint32_t ms;                       /* 1 bước = 2 ms */
    quad_t q; attitude_t att; control_t ctl; rf_link_t link; battery_t bat; fsm_t fsm;
    setpoint_t sp; motor_mode_t mode; control_out_t out;
    bool calib_ok, imu_ok, has_cmd; proto_cmd_t cmd; int imu_bad;
    rc_app_t app; rc_raw_t raw;
    uint8_t up[PROTO_MAX_LEN], dn[PROTO_MAX_LEN]; size_t up_n, dn_n;
    bool rf_on, handset_on, imu_dead, pilot; int corrupt_every, pass_every; uint32_t up_cnt;
    float target_z, vbat, rc_thr_max_seen;
    FILE *csv;
} S;

static void p_read(rc_raw_t *o) { *o = S.raw; }
static void p_send(const uint8_t *d, size_t n) { memcpy(S.up, d, n); S.up_n = n; }
static size_t p_recv(uint8_t *d, size_t max) { (void)max; size_t n = S.dn_n; memcpy(d, S.dn, n); S.dn_n = 0; return n; }
static void p_draw(const rc_t *rc, bool b) { (void)rc; (void)b; }
static const rc_port_t PORT = { p_read, p_send, p_recv, p_draw };
static const rc_config_t CFG = { RC_THR_INCREMENTAL, {0,2048,4095,false}, {0,2048,4095,false},
                                 {0,2048,4095,false}, {0,2048,4095,false} };

static void sys_init(void)
{
    memset(&S, 0, sizeof S);
    quad_init(&S.q); att_init(&S.att); control_reset(&S.ctl); rf_link_init(&S.link);
    fsm_init(&S.fsm, 0); S.imu_ok = true;
    S.raw = (rc_raw_t){ 2048, 2048, 2048, 2048, 4000, false, false };
    S.rf_on = S.handset_on = true; S.vbat = 4000; S.target_z = 1.0f;
    rc_app_init(&S.app, &CFG, &PORT, 0);
}

static uint16_t stick_adc(float x) { x = x > 1 ? 1 : (x < -1 ? -1 : x); return (uint16_t)(2048 + 2047 * x); }

static void drone_rx(void)              /* Hình 7, nhánh nhận gói */
{
    proto_cmd_t c;
    if (!proto_unpack_cmd(S.up, S.up_n, &c)) { rf_link_on_crc_error(&S.link); return; }
    if (!(c.flags & CMD_FLAG_SYNC)) { rf_link_on_valid(&S.link, c.seq, S.ms); S.cmd = c; S.has_cmd = true; }
    proto_tlm_t t = { .seq = c.seq, .vbat_mv = (uint16_t)S.bat.mv, .roll_cdeg = (int16_t)(S.att.roll * 100),
        .pitch_cdeg = (int16_t)(S.att.pitch * 100), .yaw_cdeg = (int16_t)(S.att.yaw * 100),
        .state = S.fsm.state, .ack_seq = c.seq, .thr_pct = (uint8_t)(S.fsm.thr * 100),
        .flags = (S.bat.warn ? TLM_FLAG_BAT_WARN : 0) | (S.bat.land ? TLM_FLAG_BAT_LAND : 0) };
    S.dn_n = proto_pack_tlm(&t, S.dn);
}

static void step(void)
{
    S.ms += 2;
    /* người lái giả: nhìn độ cao rồi gạt cần ga */
    if (S.pilot && S.ms % 20 == 0) {
        float want = FC_THR_HOVER + 0.15f * (S.target_z - S.q.z) - 0.15f * S.q.vz;
        S.raw.thr = stick_adc(8 * (want - (S.app.rc.thr - 1000) / 1000));
    }
    if (S.ms % RC_PERIOD_MS == 0 && S.handset_on) {
        rc_app_step(&S.app, S.ms);
        S.up_cnt++;
        bool pass = S.rf_on && (!S.pass_every || S.up_cnt % S.pass_every == 0);
        if (!pass) S.dn_n = 0;
        else {
            if (S.corrupt_every && S.up_cnt % S.corrupt_every == 0) S.up[4] ^= 0x10;
            drone_rx();
        }
    }
    if (S.ms % 10 == 0) {
        battery_update(&S.bat, S.vbat, S.ms);
        fsm_in_t in = { S.ms, S.calib_ok, S.imu_ok, S.bat.land, rf_link_lost_ms(&S.link, S.ms),
                        S.has_cmd, S.cmd, S.att.roll, S.att.pitch };
        fsm_step(&S.fsm, &in, &S.sp, &S.mode);
    }
    quad_step(&S.q, S.out.m, FC_DT);
    imu_sample_t s; quad_imu(&S.q, &s);
    if (S.imu_dead) { if (++S.imu_bad >= FC_IMU_FAIL_MAX) S.imu_ok = false; }
    else if (!S.calib_ok) S.calib_ok = att_calibrate(&S.att, &s) == CALIB_DONE;
    else att_update(&S.att, &s, FC_DT);
    control_step(&S.ctl, S.imu_ok ? S.mode : MOTORS_OFF, &S.sp, &S.att, FC_DT, &S.out);
    if (S.csv && S.ms % 20 == 0)
        fprintf(S.csv, "%.2f,%d,%.3f,%.2f,%.2f,%.2f,%.3f,%u\n", S.ms / 1000.0, S.fsm.state, S.q.z,
                S.q.roll * 57.29578f, S.att.roll, S.sp.roll, S.fsm.thr,
                rf_link_lost_ms(&S.link, S.ms) > 99999 ? 99999 : rf_link_lost_ms(&S.link, S.ms));
}
static void run(uint32_t ms) { for (uint32_t e = S.ms + ms; S.ms < e;) step(); }
static void press_arm(void) { S.raw.btn_arm = true; run(100); S.raw.btn_arm = false; run(100); }
static void press_rtl(void) { S.raw.btn_rtl = true; run(100); S.raw.btn_rtl = false; run(100); }
static bool run_until(fsm_state_t st, uint32_t max) { for (uint32_t e = S.ms + max; S.ms < e;) { step(); if (S.fsm.state == st) return true; } return false; }
static bool motors_off(void) { return S.out.m[0] == 0 && S.out.m[1] == 0 && S.out.m[2] == 0 && S.out.m[3] == 0; }
static void fly(float z) { sys_init(); run(3000); press_arm(); S.pilot = true; S.target_z = z; run(12000); }
static const char *st(void) { return fsm_state_name(S.fsm.state); }

/* ================= Các bài kiểm thử ================= */
static void t_protocol(void)
{
    printf("\n1. Goi tin + CRC (Hinh 4, 7)\n");
    CHECK(proto_crc16((const uint8_t *)"123456789", 9) == 0x29B1, "CRC-16/CCITT-FALSE chuan = 0x29B1");
    proto_cmd_t c = { 7, 1234, 1600, 1400, 1999, CMD_FLAG_ARM }, d; uint8_t b[32];
    size_t n = proto_pack_cmd(&c, b);
    CHECK(n == 14 && proto_unpack_cmd(b, n, &d) && d.throttle == 1234 && d.roll == 1600 && d.pitch == 1400 && d.yaw == 1999 && d.flags == 1 && d.seq == 7, "Goi lenh dong/mo dung, %zu byte", n);
    int caught = 0, tot = 0;
    for (size_t i = 0; i < n * 8; i++) for (size_t j = i; j < n * 8; j++) {
        uint8_t e[32]; memcpy(e, b, n); e[i / 8] ^= 1 << (i % 8); if (j != i) e[j / 8] ^= 1 << (j % 8);
        tot++; caught += !proto_unpack_cmd(e, n, &d);
    }
    CHECK(caught == tot, "Loai %d/%d goi hong 1-2 bit", caught, tot);
    b[1] = 0x11; uint16_t k = proto_crc16(b, 12); b[12] = k & 255; b[13] = k >> 8;
    CHECK(!proto_unpack_cmd(b, n, &d), "Loai goi dung CRC nhung sai dia chi cap");
    proto_tlm_t t = { 3, 3712, -1234, 555, -17999, 4, 5, 9, 2, 65, 777 }, u;
    n = proto_pack_tlm(&t, b);
    CHECK(proto_unpack_tlm(b, n, &u) && u.roll_cdeg == -1234 && u.yaw_cdeg == -17999 && u.vbat_mv == 3712 && u.thr_pct == 65 && u.loop_max_us == 777, "Telemetry dong/mo dung, %zu byte", n);
}

static void t_attitude(void)
{
    printf("\n2. Uoc luong tu the (Hinh 5)\n");
    float worst = 0;
    const float A[] = { 0, 10, -10, 20, -20 };
    for (int ax = 0; ax < 2; ax++) for (int i = 0; i < 5; i++) {
        quad_t q; attitude_t a; imu_sample_t s; quad_init(&q); att_init(&a);
        do quad_imu(&q, &s); while (att_calibrate(&a, &s) != CALIB_DONE);
        float r = ax ? 0 : A[i] / 57.29578f, p = ax ? A[i] / 57.29578f : 0;
        q.fx = -sinf(p); q.fy = sinf(r) * cosf(p); q.fz = cosf(r) * cosf(p);
        for (int k = 0; k < 5000; k++) { quad_imu(&q, &s); att_update(&a, &s, FC_DT); }
        float e = fabsf((ax ? a.pitch : a.roll) - A[i]); if (e > worst) worst = e;
    }
    CHECK(worst <= 1.5f, "Goc tinh 0/+-10/+-20 do: sai so lon nhat %.2f do (yeu cau <= 1,5)", worst);

    quad_t q; attitude_t a; imu_sample_t s; quad_init(&q); att_init(&a);
    int moved = 0; bool done = false;
    for (int k = 0; k < 3000; k++) { quad_imu(&q, &s); s.gx += 30 * sinf(k * 0.02f); calib_result_t r = att_calibrate(&a, &s); moved += r == CALIB_MOVED; done |= r == CALIB_DONE; }
    CHECK(moved == 3 && !done, "Lac drone luc hieu chuan: tu choi va lam lai (%d lan)", moved);

    /* vừa nghiêng vừa xoay: so góc ước lượng với góc thật */
    quad_init(&q); att_init(&a);
    do quad_imu(&q, &s); while (att_calibrate(&a, &s) != CALIB_DONE);
    float R = 0, P = 0.35f, err = 0;               /* nghiêng 20 độ, xoay yaw 120 deg/s giữ nguyên R, P */
    for (int k = 0; k < 2500; k++) {
        float yd = 120 / 57.29578f;
        q.p = -yd * sinf(P); q.q = yd * sinf(R) * cosf(P); q.r = yd * cosf(R) * cosf(P);
        q.fx = -sinf(P); q.fy = 0; q.fz = cosf(P);
        quad_imu(&q, &s); att_update(&a, &s, FC_DT);
        if (k > 1500) err = fmaxf(err, fmaxf(fabsf(a.roll), fabsf(a.pitch - P * 57.29578f)));
    }
    CHECK(err < 2.0f, "Nghieng 20 do + xoay 120 do/s: sai so %.2f do", err);
}

static void t_mixer(void)
{
    printf("\n3. PID + bo tron luc (Hinh 6)\n");
    float m[4];
    mixer_x(.5f, .1f, 0, 0, m); CHECK(m[0] > m[1] && m[3] > m[2], "Roll phai: tang M1, M4 (ben trai)");
    mixer_x(.5f, 0, .1f, 0, m); CHECK(m[2] > m[0] && m[3] > m[1], "Pitch tien: tang M3, M4 (phia sau)");
    mixer_x(.5f, 0, 0, .1f, m); CHECK(m[1] > m[0] && m[3] > m[2] && m[1] == m[3], "Yaw phai: tang cap cheo M2, M4");
    mixer_x(1.f, .2f, 0, 0, m); CHECK(m[0] <= 1 && fabsf((m[0] - m[1]) - .4f) < 1e-5f, "Ga 100%%: van giu du luc chinh roll (chenh %.2f)", m[0] - m[1]);
    pid_gain_t g = { 0, 1, 0, .1f, .3f }; pid_st_t p = { 0 };
    for (int i = 0; i < 5000; i++) pid_step(&p, &g, 10, 0, FC_DT);
    CHECK(p.i <= .1f + 1e-6f, "Anti-windup: I bi kep o %.2f", p.i);
}

static void t_arm(void)
{
    printf("\n4. ARM/DISARM (Hinh 3, TC-F01)\n");
    sys_init(); run(1500); CHECK(S.fsm.state == ST_BOOT && motors_off(), "Dang hieu chuan: %s, motor tat", st());
    run(1500); CHECK(S.fsm.state == ST_DISARMED, "Hieu chuan xong: %s", st());
    int ok = 0;
    for (int i = 0; i < 10; i++) { press_arm(); bool a = S.fsm.state == ST_ARMED && !motors_off(); press_arm(); ok += a && S.fsm.state == ST_DISARMED && motors_off(); run(300); }
    CHECK(ok == 10, "ARM -> DISARM lap lai: %d/10", ok);
    sys_init(); S.raw.btn_arm = true; run(5000); CHECK(S.fsm.state == ST_DISARMED, "Giu san nut ARM khi bat nguon: %s", st());

    /* kiểm tra trực tiếp FSM với các điều kiện sai */
    struct { const char *n; float thr, roll; bool land, imu; uint32_t lost; } C[] = {
        { "ga 10%", .10f, 0, 0, 1, 0 }, { "ga 50%", .5f, 0, 0, 1, 0 }, { "nghieng 20 do", 0, 20, 0, 1, 0 },
        { "pin can", 0, 0, 1, 1, 0 }, { "loi IMU", 0, 0, 0, 0, 0 }, { "mat song", 0, 0, 0, 1, 5000 } };
    for (unsigned i = 0; i < sizeof C / sizeof *C; i++) {
        fsm_t f; fsm_init(&f, 0); setpoint_t sp; motor_mode_t md;
        fsm_in_t in = { 10, true, true, false, 0, true, { 0, 1000, 1500, 1500, 1500, 0 }, 0, 0 };
        for (int k = 0; k < 5; k++) { in.now_ms += 10; fsm_step(&f, &in, &sp, &md); }
        in.cmd.throttle = (uint16_t)(1000 + 1000 * C[i].thr); in.roll = C[i].roll; in.bat_land = C[i].land;
        in.imu_ok = C[i].imu; in.rf_lost_ms = C[i].lost; in.cmd.flags = CMD_FLAG_ARM;
        for (int k = 0; k < 5; k++) { in.now_ms += 10; fsm_step(&f, &in, &sp, &md); }
        CHECK(f.state == ST_DISARMED && md == MOTORS_OFF, "Tu choi ARM khi %s", C[i].n);
    }
}

static void t_flight(void)
{
    printf("\n5. Bay vong kin (Hinh 5 + 6 + 7, tren mo hinh vat ly)\n");
    fly(1.0f);
    float mx = 0; for (uint32_t e = S.ms + 10000; S.ms < e;) { step(); mx = fmaxf(mx, fmaxf(fabsf(S.q.roll), fabsf(S.q.pitch)) * 57.29578f); }
    CHECK(S.fsm.state == ST_FLYING && mx <= 5 && fabsf(S.q.z - 1) < .3f, "Treo 10 s: %s, do cao %.2f m, nghieng lon nhat %.2f do (<= 5)", st(), S.q.z, mx);

    float worst_os = 0, worst_t = 0;
    for (int ax = 0; ax < 2; ax++) for (int sg = -1; sg <= 1; sg += 2) {
        fly(3.0f);
        float *ang = ax ? &S.q.pitch : &S.q.roll; *ang += sg * 20 / 57.29578f;
        if (ax) S.att.pitch += sg * 20; else S.att.roll += sg * 20;
        uint32_t t0 = S.ms, tin = 0; float os = 0;
        while (S.ms < t0 + 2500) { step(); float a = *ang * 57.29578f * sg; os = fmaxf(os, -a); if (fabsf(a) > 3) tin = S.ms - t0; }
        worst_os = fmaxf(worst_os, os); worst_t = fmaxf(worst_t, tin);
    }
    CHECK(worst_t <= 1000 && worst_os <= 6, "Day lech +-20 do: ve +-3 do sau %.0f ms (<= 1000), vot lo %.1f do (<= 6)", worst_t, worst_os);

    fly(2.0f); S.raw.roll = stick_adc(0.5f); run(1500); float r = S.q.roll * 57.29578f, y = S.q.y;
    CHECK(r > 6 && r < 13 && y < 0, "Gat roll phai 50%%: nghieng %.1f do, troi sang phai", r);
    S.raw.roll = 2048; S.raw.pitch = stick_adc(0.5f); float x0 = S.q.vx; run(1500);
    CHECK(S.q.pitch > 0.1f && S.q.vx > x0, "Gat pitch tien 50%%: chui %.1f do, tien ve truoc", S.q.pitch * 57.29578f);
    S.raw.pitch = 2048; S.raw.yaw = stick_adc(0.5f); float y0 = S.att.yaw; run(500);
    CHECK(S.att.yaw - y0 > 10, "Gat yaw phai: xoay phai %.0f do trong 0,5 s", S.att.yaw - y0);
    S.raw.yaw = 2048; run(500);

    fly(2.0f); S.q.dist_roll = 0.004f; uint32_t t0 = S.ms, tin = 0; mx = 0;
    while (S.ms < t0 + 10000) { step(); mx = fmaxf(mx, fabsf(S.q.roll) * 57.29578f); }
    S.q.dist_roll = 0; t0 = S.ms; float mb = 0;
    while (S.ms < t0 + 3000) { step(); float a = fabsf(S.q.roll) * 57.29578f; mb = fmaxf(mb, a); if (a > 5) tin = S.ms - t0; }
    CHECK(S.fsm.state == ST_FLYING && mx < 30 && tin <= 2000, "Mo men nhieu 4 mN.m trong 10 s roi tat: lech toi da %.1f / %.1f do, ve +-5 do sau %u ms (<= 2000)", mx, mb, tin);
}

static void t_failsafe(void)
{
    printf("\n6. Failsafe RF (Hinh 3, 7; TC-F06, TC-NF07). Nguong dang dung: %u / %u ms\n", FC_RF_FAILSAFE1_MS, FC_RF_FAILSAFE2_MS);
    float d1max = 0, d1min = 1e9, d2max = 0, d2min = 1e9; int ok = 0;
    for (int i = 0; i < 10; i++) {
        fly(1.0f); run(i * 34); S.raw.roll = stick_adc(.6f); run(300);
        S.rf_on = false; uint32_t t0 = S.link.last_rx_ms;
        if (!run_until(ST_FAILSAFE, 5000)) continue;
        float d1 = S.ms - t0; run(200); bool level = S.sp.roll == 0 && S.mode == MOTORS_RUN;
        if (!run_until(ST_LAND, 5000)) continue;
        float d2 = S.ms - t0; d1max = fmaxf(d1max, d1); d1min = fminf(d1min, d1); d2max = fmaxf(d2max, d2); d2min = fminf(d2min, d2);
        bool dis = run_until(ST_DISARMED, 30000); ok += level && dis && S.q.z < 0.05f && motors_off();
    }
    CHECK(ok == 10, "Mat song hoan toan: dua ve 0 do -> ha canh -> khoa motor tren mat dat, %d/10", ok);
    CHECK(d1min >= FC_RF_FAILSAFE1_MS && d1max <= FC_RF_FAILSAFE1_MS + 50 && d2min >= FC_RF_FAILSAFE2_MS && d2max <= FC_RF_FAILSAFE2_MS + 50, "Thoi gian muc 1: %.0f-%.0f ms, muc 2: %.0f-%.0f ms (sai lech <= 50)", d1min, d1max, d2min, d2max);

    fly(1.0f); S.rf_on = false; run_until(ST_FAILSAFE, 5000); run(300); S.rf_on = true; bool back = run_until(ST_FLYING, 400); float thr0 = S.fsm.thr, jump = 0;
    for (int k = 0; k < 500; k++) { float p = S.fsm.thr; step(); jump = fmaxf(jump, fabsf(S.fsm.thr - p)); }
    CHECK(back && jump < 0.02f, "Co lai song: ve FLYING, ga %.2f, buoc nhay ga lon nhat %.3f", thr0, jump);

    fly(1.0f); S.pass_every = 25; bool fs = run_until(ST_FAILSAFE, 3000), ld = run_until(ST_LAND, 3000);
    CHECK(fs && ld, "Song chap chon 2 goi/s: van vao FAILSAFE roi LAND");

    fly(1.0f); S.corrupt_every = 1; fs = run_until(ST_FAILSAFE, 3000);
    CHECK(fs && S.link.crc_err >= FC_RF_FAILSAFE1_MS / RC_PERIOD_MS - 2, "Nhan lien tuc goi hong CRC (%u goi): van tinh la mat song", S.link.crc_err);

    fly(1.0f); S.corrupt_every = 10; run(5000);
    CHECK(S.fsm.state == ST_FLYING && S.link.loss_pct >= 8 && S.link.loss_pct <= 12, "Mat 10%% goi: van bay on, do duoc loss %u%%", S.link.loss_pct);

    fly(1.0f); S.handset_on = false; run(FC_RF_FAILSAFE1_MS + 100); S.dn_n = 0;
    rc_app_init(&S.app, &CFG, &PORT, S.ms); S.handset_on = true; run(150); bool alive = !motors_off() && S.fsm.state != ST_DISARMED; run(500);
    CHECK(alive && S.fsm.state == ST_FLYING, "Tay cam reset khi dang bay: drone khong tat motor, trang thai %s, ga %.2f", st(), S.fsm.thr);
}

static void t_safety(void)
{
    printf("\n7. RTL, pin yeu, lat, loi IMU, ngat khan cap (Hinh 3; TC-F03, F05, F06)\n");
    const float Z[] = { 0.5f, 1.0f, 1.5f };
    for (int i = 0; i < 3; i++) {
        fly(Z[i]); press_rtl(); bool l = S.fsm.state == ST_LAND; uint32_t t0 = S.ms; S.pilot = false; S.raw.thr = 2048;
        float v = 0; uint32_t tt = 0; while (S.ms < t0 + 30000 && S.fsm.state == ST_LAND) { step(); if (!tt && S.q.z <= 0) { tt = S.ms - t0; v = S.q.touch_v; } }
        CHECK(l && S.fsm.state == ST_DISARMED && S.q.z < .05f, "RTL tu %.1f m: cham dat sau %.1f s o %.2f m/s, tu ve %s", Z[i], tt / 1000.0, v, st());
    }
    for (int i = 0; i < 2; i++) {               /* pin/khối lượng khác danh định: ga hover thật lệch đi */
        float k = i ? 0.85f : 1.2f, z0, zmax = 0;
        sys_init(); S.q.thrust_k = k; run(3000); press_arm(); S.pilot = true; run(15000); z0 = S.q.z; S.pilot = false; S.raw.thr = 2048;
        press_rtl(); uint32_t t0 = S.ms; while (S.ms < t0 + 30000 && S.fsm.state == ST_LAND) { step(); zmax = fmaxf(zmax, S.q.z); }
        CHECK(S.fsm.state == ST_DISARMED && S.q.z < .05f && zmax < z0 + 0.3f, "RTL khi luc day %+.0f%%: ga hover hoc duoc %.2f, tu %.2f m len cao nhat %.2f m, cham dat %.2f m/s", (k - 1) * 100, S.fsm.hover, z0, zmax, S.q.touch_v);
    }
    fly(1.5f); press_rtl(); run(500); press_rtl(); CHECK(S.fsm.state == ST_FLYING, "Bam RTL lan hai: huy ha canh, ve %s", st());
    fly(1.5f); press_arm(); CHECK(S.fsm.state == ST_DISARMED && motors_off(), "Ngat khan cap khi dang bay: motor tat");

    fly(1.0f); S.vbat = 3480; run(1500); bool early = S.bat.warn; run(3000); CHECK(!early && S.bat.warn && !S.bat.land && S.fsm.state == ST_FLYING && S.app.rc.drone_bat_low, "Pin 3,48 V: chi canh bao, tay cam nhan duoc");
    int tog = 0; bool w = S.bat.warn; for (int k = 0; k < 10000; k++) { S.vbat = 3500 + ((k / 500) & 1 ? 50 : -50); step(); tog += w != S.bat.warn; w = S.bat.warn; }
    CHECK(tog == 0, "Pin dao dong 3,45-3,55 V: canh bao khong nhap nhay");
    S.vbat = 3280; run(200); CHECK(S.fsm.state == ST_FLYING, "Pin sut 3,28 V trong 0,2 s: chua ha canh"); S.vbat = 3600; run(500);
    S.vbat = 3280; bool l = run_until(ST_LAND, 4000); S.raw.thr = 4095; S.pilot = false; run(1500); CHECK(l && S.fsm.state == ST_LAND && S.fsm.thr < .65f, "Pin 3,28 V qua 2 s: bat buoc ha canh, day ga khong co tac dung");

    fly(2.0f); S.att.roll = 90; S.q.roll = 1.57f; uint32_t t0 = S.ms; S.q.dist_roll = 0; bool cut = false; while (S.ms < t0 + 600 && !cut) { S.att.roll = 90; step(); cut = S.fsm.state == ST_DISARMED; }
    CHECK(cut && S.ms - t0 >= 240 && S.ms - t0 <= 300, "Lat > 60 do: tat motor sau %u ms", S.ms - t0);
    fly(1.0f); S.imu_dead = true; t0 = S.ms; while (S.ms < t0 + 500 && !motors_off()) step();
    CHECK(S.ms - t0 <= 100, "Mat IMU: tat motor sau %u ms (<= 100)", S.ms - t0);
    sys_init(); run(3000); press_arm(); S.rf_on = false; run(FC_RF_FAILSAFE1_MS + 100); CHECK(S.fsm.state == ST_DISARMED, "ARMED tren dat ma mat song: %s", st());
    sys_init(); run(3000); press_arm(); run(10500); CHECK(S.fsm.state == ST_DISARMED && !S.app.rc.arm, "ARMED 10 s khong cat canh: tu khoa, tay cam dong bo theo");
}

static void t_handset(void)
{
    printf("\n8. Tay cam (Hinh 4)\n");
    rc_t rc; rc_config_t c = CFG; c.thr_mode = RC_THR_DIRECT; rc_init(&rc, &c, 0); uint8_t b[32]; proto_cmd_t k;
    rc_raw_t r = { 0, 2048 + 80, 2048 - 80, 2048, 4000, 0, 0 }; for (int i = 0; i < 50; i++) rc_process_sticks(&rc, &r, i * 20);
    proto_unpack_cmd(b, rc_build_packet(&rc, b), &k); CHECK(k.throttle == 1000 && k.yaw == 1500 && k.pitch == 1500, "Deadzone: lech +-80 LSB van gui 1500; ga DIRECT duoi cung = 1000");
    r = (rc_raw_t){ 4095, 4095, 0, 4095, 4000, 0, 0 }; for (int i = 50; i < 100; i++) rc_process_sticks(&rc, &r, i * 20);
    proto_unpack_cmd(b, rc_build_packet(&rc, b), &k); CHECK(k.throttle == 2000 && k.yaw == 2000 && k.pitch == 1000 && k.roll == 2000, "Hai dau can: dung 1000 va 2000");
    sys_init(); run(3000); int chg = 0; bool a = S.app.rc.arm; for (int i = 0; i < 12; i++) { S.raw.btn_arm = !S.raw.btn_arm; run(20); chg += a != S.app.rc.arm; } S.raw.btn_arm = false; run(100);
    CHECK(chg == 0 && !S.app.rc.arm, "Nut doi lien tuc moi 20 ms: khong nhan nham lenh");
    S.rf_on = false; run(400); bool e = S.app.rc.link_lost; run(200); CHECK(!e && S.app.rc.link_lost, "Bao mat song sau 0,5 s, khong bao chi vi roi 1 goi");
    S.raw.vbat_mv = 3300; run(3000); CHECK(S.app.rc.rc_bat_low, "Canh bao pin tay cam 3,30 V");
}

int main(int argc, char **argv)
{
    t_protocol(); t_attitude(); t_mixer(); t_arm(); t_flight(); t_failsafe(); t_safety(); t_handset();
    if (argc > 1 && argv[1][0]) {        /* xuất một chuyến bay mẫu ra CSV */
        sys_init(); S.csv = fopen(argv[1], "w"); fprintf(S.csv, "t_s,state,z_m,roll_that,roll_uoc_luong,roll_dat,ga,rf_lost_ms\n");
        run(3000); press_arm(); S.pilot = true; run(9000); S.raw.roll = stick_adc(.5f); run(800); S.raw.roll = stick_adc(-.5f); run(800); S.raw.roll = 2048; run(2000);
        S.rf_on = false; run(FC_RF_FAILSAFE1_MS + 400); S.rf_on = true; run(3500); S.rf_on = false; run(14000); fclose(S.csv);
    }
    printf("\n==> %d dat, %d hong\n", n_ok, n_fail);
    return n_fail != 0;
}
