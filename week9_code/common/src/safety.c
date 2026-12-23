#include "safety.h"
#include "fc_config.h"
#include <math.h>
#include <string.h>

/* ===================== Liên kết RF ===================== */
void rf_link_init(rf_link_t *l) { memset(l, 0, sizeof *l); l->weak = true; }

void rf_link_on_valid(rf_link_t *l, uint8_t seq, uint32_t now)
{
    uint32_t gap = now - l->last_rx_ms;
    if (l->ever) {
        uint8_t miss = (uint8_t)(seq - l->last_seq - 1);
        if (miss > 100) miss = 0;                       /* tay cầm khởi động lại */
        l->lost_total += miss;
        l->win_n += miss + 1; l->win_lost += miss;
        if (l->win_n >= 100) {
            l->loss_pct = (uint8_t)(100u * l->win_lost / l->win_n);
            l->win_n = l->win_lost = 0;
        }
        if (gap > FC_RF_GAP_MS && !l->weak) { l->weak = true; l->lost_since_ms = l->last_rx_ms; }
    }
    /* Sóng chập chờn (1-2 gói/s) không được xóa bộ đếm mất sóng: cần một chuỗi gói liền mạch */
    if (l->weak) {
        l->good_run = (l->ever && gap <= FC_RF_GAP_MS) ? l->good_run + 1 : 1;
        if (l->good_run >= FC_RF_RECOVER_PKTS) l->weak = false;
    }
    l->ever = true; l->last_seq = seq; l->last_rx_ms = now; l->rx_total++;
}

void rf_link_on_crc_error(rf_link_t *l) { l->crc_err++; }

uint32_t rf_link_lost_ms(const rf_link_t *l, uint32_t now)
{
    if (!l->ever) return UINT32_MAX;
    if (l->weak) return l->lost_since_ms ? now - l->lost_since_ms : UINT32_MAX;
    uint32_t gap = now - l->last_rx_ms;
    return gap > FC_RF_GAP_MS ? gap : 0;
}

/* ===================== Pin ===================== */
static void bat_flag(bool *flag, uint32_t *t, float mv, float on, float off, uint32_t now)
{
    bool want = *flag ? (mv < off) : (mv <= on);
    if (want == *flag) { *t = now; return; }
    if (now - *t >= FC_BAT_HOLD_MS) { *flag = want; *t = now; }
}

void battery_update(battery_t *b, float mv, uint32_t now)
{
    if (!b->primed) { b->mv = mv; b->primed = true; b->t_warn = b->t_land = now; }
    b->mv += (mv - b->mv) * 0.2f;                       /* lọc trung bình trượt */
    bat_flag(&b->warn, &b->t_warn, b->mv, FC_BAT_WARN_MV, FC_BAT_WARN_MV + FC_BAT_HYST_MV, now);
    bat_flag(&b->land, &b->t_land, b->mv, FC_BAT_LAND_MV, FC_BAT_LAND_MV + FC_BAT_HYST_MV, now);
}

/* ===================== Máy trạng thái ===================== */
void fsm_init(fsm_t *f, uint32_t now)
{
    memset(f, 0, sizeof *f);
    f->state = ST_BOOT; f->t_enter = f->t_prev = now; f->hover = FC_THR_HOVER;
}

static void go(fsm_t *f, fsm_state_t s, fsm_why_t why, uint32_t now)
{
    f->state = s; f->why = why; f->t_enter = now;
    f->arm_seen_low = false; f->rejoin = false;
    if (s == ST_DISARMED) f->thr = 0;
}

static float slew(float x, float to, float step)
{
    return to > x + step ? x + step : (to < x - step ? x - step : to);
}
static float stick(uint16_t v) { return ((float)v - 1500.0f) / 500.0f; }

void fsm_step(fsm_t *f, const fsm_in_t *in, setpoint_t *sp, motor_mode_t *mode)
{
    const uint32_t now = in->now_ms;
    const float dt = (now - f->t_prev) * 0.001f;
    f->t_prev = now;

    const bool  rf_ok = in->has_cmd && in->rf_lost_ms < FC_RF_FAILSAFE1_MS;
    const bool  arm   = in->has_cmd && (in->cmd.flags & CMD_FLAG_ARM);
    const bool  rtl   = in->has_cmd && (in->cmd.flags & CMD_FLAG_RTL);
    const float thr   = in->has_cmd ? ((float)in->cmd.throttle - 1000.0f) / 1000.0f : 0.0f;
    const float tilt  = fmaxf(fabsf(in->roll), fabsf(in->pitch));

    /* --- Ngắt an toàn, ưu tiên cao nhất (tuần 12) --- */
    if (tilt > FC_TILT_CUT_DEG) {
        if (!f->tilt_active) { f->tilt_active = true; f->t_tilt = now; }
    } else f->tilt_active = false;

    if (f->state != ST_BOOT && f->state != ST_DISARMED) {
        if (!in->imu_ok)
            go(f, ST_DISARMED, WHY_IMU, now);
        else if (f->tilt_active && now - f->t_tilt >= FC_TILT_CUT_MS)
            go(f, ST_DISARMED, WHY_TILT, now);
        else if (in->has_cmd && !arm && f->prev_arm)    /* DISARM có hiệu lực ở mọi trạng thái */
            go(f, ST_DISARMED, WHY_DISARM, now);
    }

    switch (f->state) {
    case ST_BOOT:
        if (in->calib_ok && in->imu_ok) go(f, ST_DISARMED, WHY_CALIB_OK, now);
        break;

    case ST_DISARMED:
        /* Phải thấy nút ARM ở mức nhả rồi mới nhận nhấn: chống tự ARM khi nút bị giữ sẵn */
        if (rf_ok && !arm) f->arm_seen_low = true;
        if (arm && f->arm_seen_low) {
            f->arm_seen_low = false;                     /* mỗi lần nhấn chỉ xét một lần */
            if (in->rf_lost_ms == 0 && in->imu_ok && thr <= FC_THR_ARM_MAX &&
                tilt < FC_TILT_ARM_DEG && !in->bat_land && !rtl)
                go(f, ST_ARMED, WHY_ARM, now);
        }
        break;

    case ST_ARMED:
        f->thr = thr;
        if (!rf_ok)                                       go(f, ST_DISARMED, WHY_RF_LOST, now);
        else if (in->bat_land)                            go(f, ST_DISARMED, WHY_BATTERY, now);
        else if (thr > FC_THR_TAKEOFF)                    go(f, ST_FLYING, WHY_TAKEOFF, now);
        else if (now - f->t_enter >= FC_ARMED_TIMEOUT_MS) go(f, ST_DISARMED, WHY_TIMEOUT, now);
        break;

    case ST_FLYING:
        if (f->rejoin) {
            f->thr = slew(f->thr, thr, FC_THR_REJOIN_PER_S * dt);
            if (fabsf(f->thr - thr) < 0.01f) f->rejoin = false;
        } else f->thr = thr;
        f->hover += (f->thr - f->hover) * dt / (FC_THR_HOVER_TAU_S + dt);
        f->hover = fminf(fmaxf(f->hover, FC_THR_HOVER - FC_THR_HOVER_TOL), FC_THR_HOVER + FC_THR_HOVER_TOL);
        if (!rf_ok)            go(f, ST_FAILSAFE, WHY_RF_LOST, now);
        else if (in->bat_land) go(f, ST_LAND, WHY_BATTERY, now);
        else if (rtl)          go(f, ST_LAND, WHY_RTL, now);
        break;

    case ST_FAILSAFE:            /* mức 1: góc về 0, giữ ga nhưng không quá ga hover */
        if (f->thr > f->hover) f->thr = f->hover;
        if (in->rf_lost_ms >= FC_RF_FAILSAFE2_MS) go(f, ST_LAND, WHY_RF_LONG, now);
        else if (in->bat_land)                    go(f, ST_LAND, WHY_BATTERY, now);
        else if (in->rf_lost_ms == 0) { go(f, ST_FLYING, WHY_RF_BACK, now); f->rejoin = true; }
        break;

    case ST_LAND: {
        const float top = f->hover * FC_LAND_START_RATIO;
        if (f->thr > top) f->thr = slew(f->thr, top, FC_THR_REJOIN_PER_S * dt);
        else              f->thr -= FC_LAND_RAMP_PER_S * dt;
        if (f->thr <= top - FC_LAND_DROP) go(f, ST_DISARMED, WHY_TOUCHDOWN, now);
        /* Chỉ hủy được khi người lái tự bấm RTL. Pin cạn hoặc mất RF lâu thì hạ cánh tới cùng. */
        else if (f->why == WHY_RTL && in->bat_land) f->why = WHY_BATTERY;
        else if (f->why == WHY_RTL && !rf_ok)       f->why = WHY_RF_LONG;
        else if (f->why == WHY_RTL && !rtl) { go(f, ST_FLYING, WHY_RTL_CANCEL, now); f->rejoin = true; }
        break;
    }
    }
    if (in->has_cmd) f->prev_arm = arm;

    /* --- Setpoint + chế độ motor --- */
    memset(sp, 0, sizeof *sp);
    sp->throttle = f->thr;
    if (f->state == ST_FLYING) {
        sp->roll     = stick(in->cmd.roll)  * FC_ANGLE_MAX_DEG;
        sp->pitch    = stick(in->cmd.pitch) * FC_ANGLE_MAX_DEG;
        sp->yaw_rate = stick(in->cmd.yaw)   * FC_YAW_RATE_MAX_DPS;
    }
    /* Khác Hình 6: PID phải chạy cả ở FAILSAFE và LAND, nếu không drone rơi tự do */
    *mode = (f->state == ST_FLYING || f->state == ST_FAILSAFE || f->state == ST_LAND) ? MOTORS_RUN
          : f->state == ST_ARMED ? MOTORS_IDLE : MOTORS_OFF;
}

const char *fsm_state_name(fsm_state_t s)
{
    static const char *const n[] = { "?", "BOOT", "DISARMED", "ARMED", "FLYING", "LAND", "FAILSAFE" };
    return (unsigned)s <= ST_FAILSAFE ? n[s] : "?";
}

const char *fsm_why_name(fsm_why_t w)
{
    static const char *const n[] = { "-", "calib_ok", "lenh_arm", "lenh_disarm", "tang_ga", "nut_rtl",
        "pin_yeu", "mat_rf", "mat_rf_keo_dai", "co_lai_song", "cham_dat", "lat_qua_60", "loi_imu",
        "armed_qua_lau", "huy_rtl" };
    return (unsigned)w <= WHY_RTL_CANCEL ? n[w] : "?";
}
