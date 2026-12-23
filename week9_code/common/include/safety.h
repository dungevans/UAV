/* safety.h - Hình 3 (máy trạng thái) + phần giám sát RF/pin của Hình 7. */
#pragma once
#include "control.h"
#include "protocol.h"
#include <stdbool.h>
#include <stdint.h>

/* ---------- Giám sát liên kết RF ---------- */
typedef struct {
    uint32_t last_rx_ms, lost_since_ms;
    bool     ever, weak;
    uint8_t  good_run, last_seq;
    uint32_t rx_total, lost_total, crc_err;
    uint8_t  win_n, win_lost, loss_pct;
} rf_link_t;
void     rf_link_init(rf_link_t *l);
void     rf_link_on_valid(rf_link_t *l, uint8_t seq, uint32_t now);  /* CHỈ gọi khi CRC đúng */
void     rf_link_on_crc_error(rf_link_t *l);
uint32_t rf_link_lost_ms(const rf_link_t *l, uint32_t now);          /* 0 = link tốt */

/* ---------- Giám sát pin ---------- */
typedef struct { float mv; bool primed, warn, land; uint32_t t_warn, t_land; } battery_t;
void battery_update(battery_t *b, float mv, uint32_t now);

/* ---------- Máy trạng thái: số thứ tự đúng như Hình 3 ---------- */
typedef enum { ST_BOOT = 1, ST_DISARMED, ST_ARMED, ST_FLYING, ST_LAND, ST_FAILSAFE } fsm_state_t;
typedef enum { WHY_NONE, WHY_CALIB_OK, WHY_ARM, WHY_DISARM, WHY_TAKEOFF, WHY_RTL, WHY_BATTERY,
               WHY_RF_LOST, WHY_RF_LONG, WHY_RF_BACK, WHY_TOUCHDOWN, WHY_TILT, WHY_IMU,
               WHY_TIMEOUT, WHY_RTL_CANCEL } fsm_why_t;

typedef struct {
    uint32_t now_ms;
    bool     calib_ok, imu_ok, bat_land;
    uint32_t rf_lost_ms;
    bool     has_cmd;
    proto_cmd_t cmd;
    float    roll, pitch;
} fsm_in_t;

typedef struct {
    fsm_state_t  state;
    fsm_why_t    why;          /* lý do của lần chuyển gần nhất, để ghi log */
    uint32_t     t_enter, t_tilt, t_prev;
    bool         tilt_active, prev_arm, arm_seen_low, rejoin;
    float        thr;          /* ga thực sự đưa vào vòng điều khiển */
    float        hover;        /* ga hover ước lượng = trung bình trượt của ga khi FLYING */
} fsm_t;

void         fsm_init(fsm_t *f, uint32_t now);
void         fsm_step(fsm_t *f, const fsm_in_t *in, setpoint_t *sp, motor_mode_t *mode);
const char  *fsm_state_name(fsm_state_t s);
const char  *fsm_why_name(fsm_why_t w);
