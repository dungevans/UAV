#include "attitude.h"
#include "fc_config.h"
#include <math.h>
#include <string.h>

#define RAD 57.2957795f

void att_init(attitude_t *a) { memset(a, 0, sizeof *a); }

/* Hình 5, cột trái: cộng dồn tới khi đủ mẫu. Bổ sung so với lưu đồ: nếu drone bị lắc thì làm lại. */
calib_result_t att_calibrate(attitude_t *a, const imu_sample_t *s)
{
    const float v[6] = { s->gx, s->gy, s->gz, s->ax, s->ay, s->az };
    a->n++;
    for (int i = 0; i < 6; i++) {
        float d = v[i] - a->mean[i];
        a->mean[i] += d / a->n;
        if (i < 3) a->m2[i] += d * (v[i] - a->mean[i]);
    }
    if (a->n < FC_CALIB_SAMPLES) return CALIB_RUNNING;

    float vmax = FC_CALIB_GYRO_MAX_STD * FC_CALIB_GYRO_MAX_STD * a->n;
    bool moved = a->m2[0] > vmax || a->m2[1] > vmax || a->m2[2] > vmax;
    /* accel lệch xa (0,0,1): drone đang nghiêng nhiều hoặc sai trục, không được lấy làm mốc 0 độ */
    bool tilted = fabsf(a->mean[3]) > 0.15f || fabsf(a->mean[4]) > 0.15f ||
                  fabsf(a->mean[5] - 1.0f) > 0.15f;
    if (moved || tilted) { att_init(a); return CALIB_MOVED; }

    a->bias = (imu_sample_t){ a->mean[0], a->mean[1], a->mean[2],
                              a->mean[3], a->mean[4], a->mean[5] - 1.0f };
    return CALIB_DONE;
}

static float lpf(float y, float x, float hz, float dt)
{
    float k = 6.2831853f * hz * dt;
    return y + (x - y) * k / (1.0f + k);
}

static float wrap180(float x) { return x > 180.f ? x - 360.f : (x < -180.f ? x + 360.f : x); }

void att_update(attitude_t *a, const imu_sample_t *s, float dt)
{
    imu_sample_t v = { s->gx - a->bias.gx, s->gy - a->bias.gy, s->gz - a->bias.gz,
                       s->ax - a->bias.ax, s->ay - a->bias.ay, s->az - a->bias.az };
    imu_sample_t *f = &a->f;
    if (!a->primed) *f = v;
    f->gx = lpf(f->gx, v.gx, FC_GYRO_LPF_HZ, dt);
    f->gy = lpf(f->gy, v.gy, FC_GYRO_LPF_HZ, dt);
    f->gz = lpf(f->gz, v.gz, FC_GYRO_LPF_HZ, dt);
    f->ax = lpf(f->ax, v.ax, FC_ACC_LPF_HZ, dt);
    f->ay = lpf(f->ay, v.ay, FC_ACC_LPF_HZ, dt);
    f->az = lpf(f->az, v.az, FC_ACC_LPF_HZ, dt);

    float roll_acc  = atan2f(f->ay, f->az) * RAD;
    float pitch_acc = atan2f(-f->ax, sqrtf(f->ay * f->ay + f->az * f->az)) * RAD;
    if (!a->primed) { a->roll = roll_acc; a->pitch = pitch_acc; a->primed = true; }

    /* Đổi tốc độ góc thân sang đạo hàm góc Euler. Lưu đồ dùng thẳng omega: chỉ đúng khi
     * drone gần phẳng, vừa nghiêng vừa xoay yaw thì góc sẽ sai dần. */
    float sr = sinf(a->roll / RAD), cr = cosf(a->roll / RAD), p = a->pitch;
    if (p > 80.f) p = 80.f;
    if (p < -80.f) p = -80.f;
    float cp = cosf(p / RAD), tp = sinf(p / RAD) / cp;
    float q = f->gy, r = f->gz;
    float yaw_left = sr * q + cr * r;
    float droll    = f->gx + tp * yaw_left;
    float dpitch   = cr * q - sr * r;

    /* Chỉ tin accel khi độ lớn gần 1 g (không va đập, không tăng tốc mạnh) */
    float n2 = f->ax * f->ax + f->ay * f->ay + f->az * f->az;
    float alpha = (n2 > 0.49f && n2 < 1.69f) ? FC_COMP_TAU_S / (FC_COMP_TAU_S + dt) : 1.0f;

    /* Góc = alpha*(Góc_cũ + omega*dt) + (1-alpha)*Góc_acc */
    float gr = wrap180(a->roll + droll * dt);
    a->roll  = wrap180(gr + (1.0f - alpha) * wrap180(roll_acc - gr));
    a->pitch = alpha * (a->pitch + dpitch * dt) + (1.0f - alpha) * pitch_acc;
    /* Yaw không có góc accel để bù: chỉ tích phân gyro, sẽ trôi chậm */
    a->yaw = wrap180(a->yaw - yaw_left / cp * dt);
}
