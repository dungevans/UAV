#include "protocol.h"

uint16_t proto_crc16(const uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= (uint16_t)(*d++) << 8;
        for (int i = 0; i < 8; i++)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static uint16_t get16(const uint8_t *p)   { return (uint16_t)(p[0] | (p[1] << 8)); }

static size_t seal(uint8_t *b, size_t len)
{
    put16(b + len - 2, proto_crc16(b, len - 2));
    return len;
}

static bool check(const uint8_t *b, size_t n, size_t len, uint8_t type)
{
    return n == len && b[0] == type && b[1] == PROTO_LINK_ID &&
           get16(b + len - 2) == proto_crc16(b, len - 2);
}

size_t proto_pack_cmd(const proto_cmd_t *c, uint8_t *b)
{
    b[0] = PROTO_TYPE_CMD; b[1] = PROTO_LINK_ID; b[2] = c->seq;
    put16(b + 3, c->throttle); put16(b + 5, c->roll);
    put16(b + 7, c->pitch);    put16(b + 9, c->yaw);
    b[11] = c->flags;
    return seal(b, PROTO_CMD_LEN);
}

static bool ch_ok(uint16_t v) { return v >= 1000 && v <= 2000; }

bool proto_unpack_cmd(const uint8_t *b, size_t n, proto_cmd_t *c)
{
    if (!check(b, n, PROTO_CMD_LEN, PROTO_TYPE_CMD)) return false;
    proto_cmd_t t = { .seq = b[2], .throttle = get16(b + 3), .roll = get16(b + 5),
                      .pitch = get16(b + 7), .yaw = get16(b + 9), .flags = b[11] };
    if (!ch_ok(t.throttle) || !ch_ok(t.roll) || !ch_ok(t.pitch) || !ch_ok(t.yaw)) return false;
    *c = t;
    return true;
}

size_t proto_pack_tlm(const proto_tlm_t *t, uint8_t *b)
{
    b[0] = PROTO_TYPE_TLM; b[1] = PROTO_LINK_ID; b[2] = t->seq;
    put16(b + 3, t->vbat_mv);
    put16(b + 5, (uint16_t)t->roll_cdeg);
    put16(b + 7, (uint16_t)t->pitch_cdeg);
    put16(b + 9, (uint16_t)t->yaw_cdeg);
    b[11] = t->state; b[12] = t->flags; b[13] = t->ack_seq; b[14] = t->loss_pct;
    b[15] = t->thr_pct;
    put16(b + 16, t->loop_max_us);
    return seal(b, PROTO_TLM_LEN);
}

bool proto_unpack_tlm(const uint8_t *b, size_t n, proto_tlm_t *t)
{
    if (!check(b, n, PROTO_TLM_LEN, PROTO_TYPE_TLM)) return false;
    t->seq = b[2]; t->vbat_mv = get16(b + 3);
    t->roll_cdeg = (int16_t)get16(b + 5); t->pitch_cdeg = (int16_t)get16(b + 7);
    t->yaw_cdeg = (int16_t)get16(b + 9);
    t->state = b[11]; t->flags = b[12]; t->ack_seq = b[13]; t->loss_pct = b[14];
    t->thr_pct = b[15]; t->loop_max_us = get16(b + 16);
    return true;
}
