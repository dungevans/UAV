/* fc_config.h - Toàn bộ ngưỡng và hệ số của drone, gom về một chỗ để dễ chỉnh.
 * Quy ước dấu: roll + = nghiêng phải, pitch + = chúi mũi (bay tiến), yaw + = quay phải. */
#pragma once

/* ---- Vòng điều khiển (Hình 6) ---- */
#define FC_LOOP_HZ            500
#define FC_DT                 (1.0f / FC_LOOP_HZ)

/* ---- Failsafe RF. Mặc định theo tuần 4 + tuần 9; định nghĩa FC_FAILSAFE_W12 để dùng tuần 12 ---- */
#ifdef FC_FAILSAFE_W12
#define FC_RF_FAILSAFE1_MS    300u    /* mức 1: đưa góc về 0 */
#define FC_RF_FAILSAFE2_MS    1000u   /* mức 2: hạ cánh */
#else
#define FC_RF_FAILSAFE1_MS    1000u
#define FC_RF_FAILSAFE2_MS    2000u
#endif
#define FC_RF_GAP_MS          150u    /* khoảng trống dài hơn mức này => link bị coi là "suy giảm" */
#define FC_RF_RECOVER_PKTS    10u     /* cần chừng này gói liền mạch mới coi là có lại sóng */

/* ---- Pin LiPo 1S (tuần 12, TC-F05) ---- */
#define FC_BAT_WARN_MV        3500
#define FC_BAT_LAND_MV        3300
#define FC_BAT_HYST_MV        150
#define FC_BAT_HOLD_MS        2000u

/* ---- Điều kiện ARM và bảo vệ ---- */
#define FC_THR_ARM_MAX        0.05f   /* ga tối đa khi ARM */
#define FC_THR_TAKEOFF        0.10f   /* ga vượt mức này: ARMED -> FLYING */
#define FC_TILT_ARM_DEG       15.0f
#define FC_TILT_CUT_DEG       60.0f
#define FC_TILT_CUT_MS        250u
#define FC_ARMED_TIMEOUT_MS   10000u  /* ARMED mà không cất cánh: tự khóa */

/* ---- Hạ cánh. FC_THR_HOVER PHẢI đo lại trên drone thật; khi bay, FSM tự học lại ga hover ---- */
#define FC_THR_HOVER          0.65f
#define FC_THR_HOVER_TOL      0.15f   /* ga hover học được chỉ lệch tối đa chừng này */
#define FC_THR_HOVER_TAU_S    3.0f
#define FC_LAND_START_RATIO   0.97f   /* ga đầu pha hạ cánh = ratio * ga hover */
#define FC_LAND_RAMP_PER_S    0.03f   /* giảm ga mỗi giây */
#define FC_LAND_DROP          0.20f   /* giảm thêm chừng này so với đầu pha: coi như đã chạm đất */
#define FC_THR_REJOIN_PER_S   0.50f   /* tốc độ bám lại cần ga sau failsafe, tránh vọt ga */

/* ---- Giới hạn lệnh lái ---- */
#define FC_ANGLE_MAX_DEG      20.0f
#define FC_YAW_RATE_MAX_DPS   120.0f
#define FC_RATE_SP_MAX_DPS    200.0f

/* ---- Ước lượng tư thế (Hình 5) ---- */
#define FC_CALIB_SAMPLES      1000    /* 2 s ở 500 Hz */
#define FC_CALIB_GYRO_MAX_STD 1.5f    /* deg/s: lắc hơn mức này thì hiệu chuẩn lại */
#define FC_GYRO_LPF_HZ        80.0f
#define FC_ACC_LPF_HZ         15.0f
/* alpha = tau / (tau + dt) = 0,9995. Khi drone nghiêng và đang tăng tốc, accel vẫn báo "phẳng",
 * nên tau nhỏ (alpha 0,98-0,998 hay gặp trên mạng) sẽ kéo góc ước lượng về 0 và drone nghiêng quá lệnh. */
#define FC_COMP_TAU_S         4.0f

/* ---- PID (Hình 6). Bộ số này chỉ mới chỉnh trên MÔ HÌNH, phải tune lại trên giá 1-DOF ---- */
#define FC_ANG_KP             5.0f
#define FC_ANG_KI             0.0f
#define FC_ANG_KD             0.0f
#define FC_RATE_RP_KP         0.00090f
#define FC_RATE_RP_KI         0.00150f
#define FC_RATE_RP_KD         0.000022f
#define FC_RATE_Y_KP          0.00250f
#define FC_RATE_Y_KI          0.00200f
#define FC_RATE_Y_KD          0.0f
#define FC_RATE_I_LIM         0.10f
#define FC_RATE_OUT_LIM       0.30f
#define FC_DTERM_LPF_HZ       60.0f

/* ---- PWM (tỉ lệ 0..1) ---- */
#define FC_PWM_IDLE           0.06f   /* motor quay chậm khi ARMED */
#define FC_PWM_MIN            0.06f
#define FC_PWM_MAX            1.00f

/* ---- Lỗi IMU khi đang chạy: 20 mẫu hỏng liên tiếp = 40 ms (< 100 ms, tuần 12) ---- */
#define FC_IMU_FAIL_MAX       20
/* Số đo y hệt nhau suốt 40 mẫu (80 ms) = cảm biến bị đóng băng */
#define FC_IMU_FROZEN_MAX     40
