#include "control.h"
#include "fc_config.h"
#include <string.h>

static const pid_gain_t G_ANG  = { FC_ANG_KP, FC_ANG_KI, FC_ANG_KD, 20.0f, FC_RATE_SP_MAX_DPS };
static const pid_gain_t G_RP   = { FC_RATE_RP_KP, FC_RATE_RP_KI, FC_RATE_RP_KD, FC_RATE_I_LIM, FC_RATE_OUT_LIM };
static const pid_gain_t G_YAW  = { FC_RATE_Y_KP, FC_RATE_Y_KI, FC_RATE_Y_KD, FC_RATE_I_LIM, FC_RATE_OUT_LIM };

static float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

void control_reset(control_t *c) { memset(c, 0, sizeof *c); }

float pid_step(pid_st_t *s, const pid_gain_t *g, float sp, float meas, float dt)
{
    float e = sp - meas;
    if (!s->primed) { s->prev_meas = meas; s->primed = true; }
    /* D tính trên số đo (không giật khi đổi setpoint) và qua LPF */
    float k = 6.2831853f * FC_DTERM_LPF_HZ * dt;
    k /= 1.0f + k;
    s->d += (-(meas - s->prev_meas) / dt - s->d) * k;
    s->prev_meas = meas;

    float pd = g->kp * e + g->kd * s->d;
    float i  = clampf(s->i + g->ki * e * dt, -g->i_lim, g->i_lim);
    float u  = pd + i;
    /* Anti-windup: khi đầu ra đã bão hòa thì chỉ cho I đi theo hướng thoát bão hòa */
    if (!((u > g->out_lim && e > 0) || (u < -g->out_lim && e < 0))) s->i = i;
    return clampf(pd + s->i, -g->out_lim, g->out_lim);
}

/* M1 trước-trái, M2 trước-phải, M3 sau-phải, M4 sau-trái (suy ra từ dấu trong Hình 6).
 * M1, M3 quay cùng chiều; M2, M4 quay chiều còn lại. */
void mixer_x(float thr, float ur, float up, float uy, float m[4])
{
    const float d[4] = { -up + ur - uy, -up - ur + uy, up - ur - uy, up + ur + uy };
    float hi = d[0];
    for (int i = 1; i < 4; i++) if (d[i] > hi) hi = d[i];
    /* Lưu đồ chỉ kẹp từng motor: khi ga cao sẽ mất lực chỉnh. Hạ bớt ga chung để giữ lực chỉnh. */
    if (thr + hi > FC_PWM_MAX) thr = FC_PWM_MAX - hi;
    for (int i = 0; i < 4; i++) m[i] = clampf(thr + d[i], FC_PWM_MIN, FC_PWM_MAX);
}

void control_step(control_t *c, motor_mode_t mode, const setpoint_t *sp,
                  const attitude_t *a, float dt, control_out_t *o)
{
    memset(o, 0, sizeof *o);
    if (mode != MOTORS_RUN) {                       /* nhánh "Sai": I = 0, PWM = 0 (hoặc idle) */
        control_reset(c);
        for (int i = 0; i < 4; i++) o->m[i] = mode == MOTORS_IDLE ? FC_PWM_IDLE : 0.0f;
        return;
    }
    if (sp->throttle < FC_THR_ARM_MAX) {            /* còn trên đất: không tích lũy I */
        c->rate_r.i = c->rate_p.i = c->rate_y.i = 0;
    }
    /* Vòng ngoài: góc -> tốc độ góc đặt */
    float wr = pid_step(&c->ang_r, &G_ANG, sp->roll,  a->roll,  dt);
    float wp = pid_step(&c->ang_p, &G_ANG, sp->pitch, a->pitch, dt);
    /* Vòng trong: tốc độ góc -> lực chỉnh. Yaw chỉ có vòng trong. */
    o->ur = pid_step(&c->rate_r, &G_RP,  wr, a->f.gx, dt);
    o->up = pid_step(&c->rate_p, &G_RP,  wp, a->f.gy, dt);
    o->uy = pid_step(&c->rate_y, &G_YAW, sp->yaw_rate, -a->f.gz, dt);
    mixer_x(sp->throttle, o->ur, o->up, o->uy, o->m);
}
