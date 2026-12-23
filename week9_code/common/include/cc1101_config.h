/* cc1101_config.h - Bộ thanh ghi CC1101 dùng CHUNG cho drone và tay cầm (hai bên phải giống hệt nhau).
 * 433,92 MHz, GFSK 100 kbps, lệch tần 47,6 kHz, băng thông 325 kHz, thạch anh 26 MHz. */
#pragma once
#include <stdint.h>
static const uint8_t CC1101_REGS[][2] = {
    {0x02, 0x06},                              /* IOCFG0: GDO0 cao khi có sync, thấp khi hết gói */
    {0x03, 0x47},                              /* FIFOTHR */
    {0x04, 0xD3}, {0x05, 0x91},                /* từ đồng bộ */
    {0x06, 0x20},                              /* PKTLEN tối đa 32 */
    {0x07, 0x04}, {0x08, 0x05},                /* thêm RSSI/LQI; độ dài thay đổi, CRC phần cứng */
    {0x0B, 0x08}, {0x0C, 0x00},
    {0x0D, 0x10}, {0x0E, 0xB0}, {0x0F, 0x71},  /* FREQ = 433,92 MHz */
    {0x10, 0x5B}, {0x11, 0xF8}, {0x12, 0x13}, {0x13, 0x22}, {0x14, 0xF8},
    {0x15, 0x47},                              /* DEVIATN */
    {0x17, 0x0F},                              /* MCSM1: sau RX và sau TX đều về RX */
    {0x18, 0x18},                              /* MCSM0: tự hiệu chuẩn khi IDLE -> RX/TX */
    {0x19, 0x1D}, {0x1A, 0x1C}, {0x1B, 0xC7}, {0x1C, 0x00}, {0x1D, 0xB2},
    {0x21, 0xB6}, {0x22, 0x10}, {0x23, 0xEA}, {0x24, 0x2A}, {0x25, 0x00}, {0x26, 0x1F},
    {0x2C, 0x81}, {0x2D, 0x35}, {0x2E, 0x09},
};
#define CC1101_PATABLE 0x60   /* khoảng 0 dBm ở 433 MHz. Kiểm tra quy định phát sóng trước khi tăng */
