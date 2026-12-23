/* rc_logic.h - Thuật toán tay cầm RC (Hình 4). C thuần, không phụ thuộc HAL,
 * nên biên dịch được cho STM32F401 (CubeIDE), cho Wokwi và cho PC. */
#pragma once
#include "protocol.h"
#include <stdbool.h>
#include <stdint.h>

#define RC_PERIOD_MS        20      /* 50 gói/s */
#define RC_UI_PERIOD_MS     100     /* vẽ TFT 10 lần/s, không vẽ mỗi chu kỳ RF */
#define RC_DEBOUNCE_MS      30
#define RC_DEADZONE         0.05f   /* 5 % quanh điểm giữa */
#define RC_LPF              0.4f
#define RC_LINK_LOST_MS     500     /* không có telemetry quá mức này: báo mất sóng */
#define RC_BAT_WARN_MV      3400    /* Li-ion 1S của tay cầm */
#define RC_BAT_HYST_MV      150
#define RC_THR_ARM_MAX      1050

/* Cách hiểu cần ga:
 *  INCREMENTAL: joystick tự về giữa. Gạt lên = tăng ga dần, gạt xuống = giảm dần, thả tay = giữ ga.
 *  DIRECT     : cần ga không có lò xo về giữa. Vị trí cần = mức ga (đúng như ô "Map" trong Hình 4). */
typedef enum { RC_THR_INCREMENTAL, RC_THR_DIRECT } rc_thr_mode_t;
#define RC_THR_RATE_PER_S   500.0f  /* INCREMENTAL: gạt hết cần tăng 50 % ga mỗi giây */

typedef struct { uint16_t min, mid, max; bool invert; } rc_cal_t;
typedef struct {
    rc_thr_mode_t thr_mode;
    rc_cal_t thr, yaw, pitch, roll;
} rc_config_t;

typedef struct {                    /* số đo thô của một chu kỳ */
    uint16_t thr, yaw, pitch, roll; /* mã ADC 12 bit */
    uint16_t vbat_mv;
    bool     btn_arm, btn_rtl;      /* true = đang nhấn */
} rc_raw_t;

typedef struct { bool stable, last; uint32_t t; } rc_btn_t;

typedef struct {
    rc_config_t cfg;
    float    f_thr, f_yaw, f_pitch, f_roll;     /* sau LPF, -1..1 */
    float    thr;                               /* 1000..2000 */
    bool     primed, synced, arm, rtl, arm_refused;
    rc_btn_t b_arm, b_rtl;
    uint32_t t_prev, t_arm_change;
    uint8_t  seq;
    /* liên kết + telemetry */
    bool        have_tlm, link_lost;
    proto_tlm_t tlm;
    uint32_t    t_tlm, miss_count, crc_err;
    /* pin */
    float vbat_mv;
    bool  rc_bat_low, drone_bat_low;
} rc_t;

void   rc_init(rc_t *rc, const rc_config_t *cfg, uint32_t now);
void   rc_process_sticks(rc_t *rc, const rc_raw_t *raw, uint32_t now);   /* Lọc nhiễu & Chuẩn hóa */
void   rc_process_buttons(rc_t *rc, const rc_raw_t *raw, uint32_t now);  /* Có ngắt nút ARM/RTL? */
size_t rc_build_packet(rc_t *rc, uint8_t *out);                          /* Đóng gói TAER + Cờ + CRC */
bool   rc_on_packet(rc_t *rc, const uint8_t *in, size_t n, uint32_t now);/* Kiểm tra CRC & Giải mã */
void   rc_on_no_packet(rc_t *rc, uint32_t now);                          /* Tăng bộ đếm mất gói */
void   rc_check_battery(rc_t *rc);                                       /* Pin Drone/RC dưới ngưỡng? */
