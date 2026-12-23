/* protocol.h - Gói tin RF hai chiều giữa tay cầm và drone (Hình 1, 4, 7).
 * Đóng gói từng byte, little-endian, không phụ thuộc cách compiler căn struct. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define PROTO_LINK_ID     0x5A      /* đổi số này cho mỗi cặp drone/tay cầm */
#define PROTO_TYPE_CMD    0xC1
#define PROTO_TYPE_TLM    0xD1
#define PROTO_CMD_LEN     14
#define PROTO_TLM_LEN     20
#define PROTO_MAX_LEN     32

#define CMD_FLAG_ARM      0x01
#define CMD_FLAG_RTL      0x02
/* Tay cầm vừa khởi động, chưa biết drone đang ở trạng thái nào. Drone chỉ trả telemetry,
 * KHÔNG thi hành lệnh trong gói. Nhờ đó tay cầm reset giữa chuyến bay không làm drone tắt motor. */
#define CMD_FLAG_SYNC     0x80

#define TLM_FLAG_BAT_WARN 0x01
#define TLM_FLAG_BAT_LAND 0x02
#define TLM_FLAG_IMU_ERR  0x04
#define TLM_FLAG_RF_WEAK  0x08

/* Lệnh: 4 kênh 1000..2000 theo thứ tự TAER = Throttle, Aileron(Roll), Elevator(Pitch), Rudder(Yaw) */
typedef struct {
    uint8_t  seq;
    uint16_t throttle, roll, pitch, yaw;
    uint8_t  flags;
} proto_cmd_t;

typedef struct {
    uint8_t  seq;
    uint16_t vbat_mv;
    int16_t  roll_cdeg, pitch_cdeg, yaw_cdeg;   /* 0,01 độ */
    uint8_t  state;                             /* fsm_state_t */
    uint8_t  flags;
    uint8_t  ack_seq;                           /* seq lệnh gần nhất drone nhận được */
    uint8_t  loss_pct;                          /* % gói lệnh mất trong ~100 gói gần nhất */
    uint8_t  thr_pct;                           /* ga drone đang dùng, 0..100 */
    uint16_t loop_max_us;                       /* thời gian tính lớn nhất của vòng PID */
} proto_tlm_t;

uint16_t proto_crc16(const uint8_t *d, size_t n);               /* CRC-16/CCITT-FALSE */
size_t   proto_pack_cmd(const proto_cmd_t *c, uint8_t *out);
bool     proto_unpack_cmd(const uint8_t *in, size_t n, proto_cmd_t *c);
size_t   proto_pack_tlm(const proto_tlm_t *t, uint8_t *out);
bool     proto_unpack_tlm(const uint8_t *in, size_t n, proto_tlm_t *t);
