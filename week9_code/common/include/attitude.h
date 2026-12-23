/* attitude.h - Hình 5: hiệu chuẩn, trừ bias, lọc thông thấp, góc từ accel, bộ lọc bù. */
#pragma once
#include <stdbool.h>

/* Số đo đã quy về hệ trục thân: x = mũi, y = trái, z = lên. Nằm phẳng: acc = (0, 0, +1 g). */
typedef struct { float gx, gy, gz;   /* deg/s */
                 float ax, ay, az;   /* g */ } imu_sample_t;

typedef enum { CALIB_RUNNING, CALIB_DONE, CALIB_MOVED /* bị lắc, bắt đầu lại */ } calib_result_t;

typedef struct {
    int   n;
    float mean[6], m2[3];          /* trung bình + phương sai cộng dồn (Welford) */
    imu_sample_t bias;
    imu_sample_t f;                /* số đo sau bias + LPF, gyro dùng cho vòng trong */
    float roll, pitch, yaw;        /* deg */
    bool  primed;
} attitude_t;

void           att_init(attitude_t *a);
calib_result_t att_calibrate(attitude_t *a, const imu_sample_t *raw);
void           att_update(attitude_t *a, const imu_sample_t *raw, float dt);
