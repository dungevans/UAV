/* control.h - Hình 6: PID xếp tầng + anti-windup + bộ trộn lực khung X. */
#pragma once
#include "attitude.h"
#include <stdbool.h>

typedef struct { float kp, ki, kd, i_lim, out_lim; } pid_gain_t;
typedef struct { float i, prev_meas, d; bool primed; } pid_st_t;
typedef struct { pid_st_t ang_r, ang_p, rate_r, rate_p, rate_y; } control_t;

/* Lệnh đặt đưa vào vòng điều khiển */
typedef struct { float throttle;   /* 0..1 */
                 float roll, pitch;/* deg */
                 float yaw_rate;   /* deg/s */ } setpoint_t;
typedef enum { MOTORS_OFF, MOTORS_IDLE, MOTORS_RUN } motor_mode_t;
typedef struct { float ur, up, uy; float m[4]; } control_out_t;

void  control_reset(control_t *c);
float pid_step(pid_st_t *s, const pid_gain_t *g, float sp, float meas, float dt);
void  mixer_x(float thr, float ur, float up, float uy, float m[4]);
void  control_step(control_t *c, motor_mode_t mode, const setpoint_t *sp,
                   const attitude_t *att, float dt, control_out_t *out);
