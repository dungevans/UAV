#include "quad_model.h"
#include <math.h>
#include <string.h>

#define G      9.81f
#define MASS   0.070f       /* kg */
#define TWR    2.0f         /* lực đẩy cực đại / trọng lượng */
#define ARM    0.045f       /* m, khoảng cách motor tới trục x, y */
#define IXX    4.0e-5f
#define IZZ    7.0e-5f
#define KYAW   0.006f       /* N.m mômen cản trên mỗi N lực đẩy */
#define TAU_M  0.045f       /* s, trễ motor chổi than */
#define DRAG   0.05f        /* N.s/m */
#define RAD    57.2957795f

void quad_init(quad_t *q)
{
    memset(q, 0, sizeof *q);
    q->rng = 12345; q->noise_g = 0.4f; q->noise_a = 0.03f;
    q->gbias[0] = 1.2f; q->gbias[1] = -0.8f; q->gbias[2] = 0.5f;
    q->fz = 1.0f; q->thrust_k = 1.0f;
}

static float rnd(quad_t *q)          /* xấp xỉ phân bố chuẩn, độ lệch chuẩn 1 */
{
    float s = 0;
    for (int i = 0; i < 4; i++) {
        q->rng = q->rng * 1664525u + 1013904223u;
        s += (float)(q->rng >> 16) / 65536.0f - 0.5f;
    }
    return s * 1.732f;
}

static float thrust(float u) { return MASS * G * TWR / 4 * (0.3f * u + 0.7f * u * u); }

void quad_step(quad_t *s, const float pwm[4], float dt)
{
    float t[4], T = 0;
    for (int i = 0; i < 4; i++) {
        s->m[i] += (pwm[i] - s->m[i]) * dt / (TAU_M + dt);
        t[i] = s->thrust_k * thrust(s->m[i]); T += t[i];
    }
    /* M1 trước-trái, M2 trước-phải, M3 sau-phải, M4 sau-trái; trục y hướng trái, z hướng lên */
    float mx = ARM * ((t[0] + t[3]) - (t[1] + t[2])) + s->dist_roll;
    float my = ARM * ((t[2] + t[3]) - (t[0] + t[1])) + s->dist_pitch;
    float mz = -KYAW * ((t[1] + t[3]) - (t[0] + t[2]));    /* uy + => quay phải => r âm */

    float cr = cosf(s->roll), sr = sinf(s->roll), cp = cosf(s->pitch), sp = sinf(s->pitch);
    float cy = cosf(s->yaw_left), sy = sinf(s->yaw_left);
    int ground = s->z <= 0.0f;

    s->p += (mx + (IXX - IZZ) * s->q * s->r) / IXX * dt;
    s->q += (my + (IZZ - IXX) * s->p * s->r) / IXX * dt;
    s->r += mz / IZZ * dt;
    if (ground && T < MASS * G) { s->p = s->q = s->r = 0; }

    float tp = sp / (fabsf(cp) < 0.05f ? 0.05f : cp);
    float w = sr * s->q + cr * s->r;
    s->roll  += (s->p + tp * w) * dt;
    s->pitch += (cr * s->q - sr * s->r) * dt;
    s->yaw_left += w / (fabsf(cp) < 0.05f ? 0.05f : cp) * dt;

    /* hướng lực đẩy trong hệ đất: R * (0,0,1) */
    float ux = cy * sp * cr + sy * sr, uy = sy * sp * cr - cy * sr, uz = cp * cr;
    float ax = (T * ux - DRAG * s->vx) / MASS, ay = (T * uy - DRAG * s->vy) / MASS;
    float az = (T * uz - DRAG * s->vz) / MASS - G;
    if (ground && az < 0) { ax = ay = az = 0; }
    s->vx += ax * dt; s->vy += ay * dt; s->vz += az * dt;
    s->x += s->vx * dt; s->y += s->vy * dt; s->z += s->vz * dt;
    if (s->z <= 0) {
        if (s->vz < -0.02f) s->touch_v = -s->vz;
        s->z = 0; s->vx = s->vy = 0;
        if (s->vz < 0) s->vz = 0;
        if (T < MASS * G * 0.9f) { s->roll *= 0.9f; s->pitch *= 0.9f; }
    }
    /* lực riêng trong hệ thân = R^T * (a + g) / g */
    float gx = ax / G, gy = ay / G, gz = az / G + 1;
    s->fx = cy * cp * gx + sy * cp * gy - sp * gz;
    s->fy = (cy * sp * sr - sy * cr) * gx + (sy * sp * sr + cy * cr) * gy + cp * sr * gz;
    s->fz = (cy * sp * cr + sy * sr) * gx + (sy * sp * cr - cy * sr) * gy + cp * cr * gz;
}

void quad_imu(quad_t *s, imu_sample_t *o)
{
    float vib = 0.3f + 3.0f * (s->m[0] + s->m[1] + s->m[2] + s->m[3]) / 4;  /* rung theo ga */
    o->gx = s->p * RAD + s->gbias[0] + rnd(s) * s->noise_g * vib;
    o->gy = s->q * RAD + s->gbias[1] + rnd(s) * s->noise_g * vib;
    o->gz = s->r * RAD + s->gbias[2] + rnd(s) * s->noise_g * vib;
    o->ax = s->fx + rnd(s) * s->noise_a * vib;
    o->ay = s->fy + rnd(s) * s->noise_a * vib;
    o->az = s->fz + rnd(s) * s->noise_a * vib;
}
