#include "rc_logic.h"
#include <string.h>

/* Giá trị trạng thái drone gửi về, trùng fsm_state_t (Hình 3) */
enum { D_BOOT = 1, D_DISARMED, D_ARMED, D_FLYING, D_LAND, D_FAILSAFE };

void rc_init(rc_t *rc, const rc_config_t *cfg, uint32_t now)
{
    memset(rc, 0, sizeof *rc);
    rc->cfg = *cfg; rc->thr = 1000; rc->t_prev = rc->t_tlm = now;
    rc->link_lost = true;
}

/* ADC -> -1..1 với điểm giữa đã hiệu chỉnh và vùng chết không nhảy bậc */
static float norm(const rc_cal_t *c, uint16_t raw)
{
    float x = raw >= c->mid ? (float)(raw - c->mid) / (float)(c->max - c->mid)
                            : -(float)(c->mid - raw) / (float)(c->mid - c->min);
    if (c->invert) x = -x;
    if (x > 1) x = 1;
    if (x < -1) x = -1;
    if (x > RC_DEADZONE)  return (x - RC_DEADZONE) / (1 - RC_DEADZONE);
    if (x < -RC_DEADZONE) return (x + RC_DEADZONE) / (1 - RC_DEADZONE);
    return 0;
}

void rc_process_sticks(rc_t *rc, const rc_raw_t *r, uint32_t now)
{
    float dt = (now - rc->t_prev) * 0.001f;
    rc->t_prev = now;
    if (dt > 0.1f) dt = 0.1f;
    float k = rc->primed ? RC_LPF : 1.0f;
    rc->f_thr   += k * (norm(&rc->cfg.thr,   r->thr)   - rc->f_thr);
    rc->f_yaw   += k * (norm(&rc->cfg.yaw,   r->yaw)   - rc->f_yaw);
    rc->f_pitch += k * (norm(&rc->cfg.pitch, r->pitch) - rc->f_pitch);
    rc->f_roll  += k * (norm(&rc->cfg.roll,  r->roll)  - rc->f_roll);

    if (rc->cfg.thr_mode == RC_THR_DIRECT) {
        rc->thr = 1500 + 500 * rc->f_thr;
    } else if (rc->arm) {
        rc->thr += rc->f_thr * RC_THR_RATE_PER_S * dt;
        if (rc->thr > 2000) rc->thr = 2000;
        if (rc->thr < 1000) rc->thr = 1000;
    } else if (rc->synced) rc->thr = 1000;       /* chưa ARM: ga luôn bằng 0 */

    rc->vbat_mv = rc->primed ? rc->vbat_mv + 0.05f * (r->vbat_mv - rc->vbat_mv) : r->vbat_mv;
    rc->primed = true;
}

/* Trả về true đúng một lần cho mỗi lần nhấn đã hết dội */
static bool btn_pressed(rc_btn_t *b, bool level, uint32_t now)
{
    if (level != b->last) { b->last = level; b->t = now; return false; }
    if (level != b->stable && now - b->t >= RC_DEBOUNCE_MS) { b->stable = level; return level; }
    return false;
}

void rc_process_buttons(rc_t *rc, const rc_raw_t *r, uint32_t now)
{
    bool p_arm = btn_pressed(&rc->b_arm, r->btn_arm, now);
    bool p_rtl = btn_pressed(&rc->b_rtl, r->btn_rtl, now);
    if (!rc->synced) return;
    if (p_arm) {
        rc->arm_refused = false;
        if (rc->arm) { rc->arm = false; rc->rtl = false; rc->t_arm_change = now; }  /* DISARM: luôn nhận */
        else if (rc->thr <= RC_THR_ARM_MAX && !rc->link_lost) { rc->arm = true; rc->t_arm_change = now; }
        else rc->arm_refused = true;                              /* ga chưa về 0 hoặc mất sóng */
    }
    if (p_rtl && rc->arm) rc->rtl = !rc->rtl;
}

size_t rc_build_packet(rc_t *rc, uint8_t *out)
{
    proto_cmd_t c = {
        .seq = rc->seq++,
        .throttle = (uint16_t)(rc->thr + 0.5f),
        .roll  = (uint16_t)(1500.5f + 500 * rc->f_roll),
        .pitch = (uint16_t)(1500.5f + 500 * rc->f_pitch),
        .yaw   = (uint16_t)(1500.5f + 500 * rc->f_yaw),
        .flags = (uint8_t)((rc->arm ? CMD_FLAG_ARM : 0) | (rc->rtl ? CMD_FLAG_RTL : 0) |
                           (rc->synced ? 0 : CMD_FLAG_SYNC)),
    };
    return proto_pack_cmd(&c, out);
}

bool rc_on_packet(rc_t *rc, const uint8_t *in, size_t n, uint32_t now)
{
    proto_tlm_t t;
    if (!proto_unpack_tlm(in, n, &t)) { rc->crc_err++; return false; }
    rc->tlm = t; rc->have_tlm = true; rc->t_tlm = now;
    rc->miss_count = 0; rc->link_lost = false;

    if (!rc->synced) {
        /* Vừa bật tay cầm: nhận lại đúng trạng thái drone đang có. Nếu drone đang bay thì giữ
         * cờ ARM và mức ga hiện tại thay vì gửi "DISARM, ga 0". */
        rc->arm = t.state >= D_ARMED;
        rc->thr = 1000 + 10.0f * t.thr_pct;
        rc->synced = true; rc->t_arm_change = now;
    } else if (rc->arm && t.state <= D_DISARMED && now - rc->t_arm_change > 500) {
        /* Drone từ chối ARM hoặc đã tự khóa (chạm đất, lật, lỗi IMU): đồng bộ lại cờ */
        rc->arm = false; rc->rtl = false; rc->arm_refused = true;
    }
    return true;
}

void rc_on_no_packet(rc_t *rc, uint32_t now)
{
    rc->miss_count++;
    if (now - rc->t_tlm > RC_LINK_LOST_MS) rc->link_lost = true;
}

void rc_check_battery(rc_t *rc)
{
    rc->rc_bat_low = rc->vbat_mv < RC_BAT_WARN_MV + (rc->rc_bat_low ? RC_BAT_HYST_MV : 0);
    rc->drone_bat_low = rc->have_tlm && (rc->tlm.flags & (TLM_FLAG_BAT_WARN | TLM_FLAG_BAT_LAND));
}
