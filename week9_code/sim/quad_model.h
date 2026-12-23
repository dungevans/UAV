/* quad_model.h - Mô hình vật lý đơn giản của drone, dùng để kiểm thử vòng kín không cần phần cứng.
 * Khối lượng, lực đẩy, quán tính là GIÁ TRỊ GIẢ ĐỊNH hợp lý cho drone 716/720, chưa phải số đo thật. */
#pragma once
#include "attitude.h"
#include <stdint.h>

typedef struct {
    float roll, pitch, yaw_left;       /* rad */
    float p, q, r;                     /* rad/s, trục thân */
    float x, y, z, vx, vy, vz;         /* m, z lên */
    float m[4];                        /* đáp ứng motor sau trễ, 0..1 */
    float dist_roll, dist_pitch;       /* mômen nhiễu, N.m */
    float touch_v;                     /* vận tốc lúc chạm đất gần nhất, m/s */
    float gbias[3], noise_g, noise_a;  /* lỗi cảm biến */
    float fx, fy, fz;                  /* lực riêng, g */
    float thrust_k;                    /* 1 = danh định; đổi để giả lập pin/motor/khối lượng khác */
    uint32_t rng;
} quad_t;

void quad_init(quad_t *q);
void quad_step(quad_t *q, const float pwm[4], float dt);
void quad_imu(quad_t *q, imu_sample_t *out);
