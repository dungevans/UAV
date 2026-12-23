/* board.h - Sơ đồ chân ESP32-C3 (ĐỀ XUẤT, chưa đối chiếu mạch hàn thật) và giao diện driver. */
#pragma once
#include "attitude.h"
#include "sdkconfig.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Chân strapping 2, 8, 9 cần mức cao lúc khởi động nên chỉ gán cho đường có sẵn điện trở kéo lên.
 * Không đưa motor vào GPIO21 (U0TXD): ROM giữ mức cao và phát log lúc khởi động, motor sẽ giật. */
#define PIN_M1        5     /* trước-trái  */
#define PIN_M2        6     /* trước-phải  */
#define PIN_M3        7     /* sau-phải    */
#define PIN_M4        10    /* sau-trái. Cả 4 cực G của AO3400: thêm 10k kéo xuống GND */
#define PIN_I2C_SDA   8     /* kéo lên 3V3 (GY-801 có sẵn) */
#define PIN_I2C_SCL   9     /* kéo lên 3V3 (GY-801 có sẵn) */
#define PIN_RF_SCK    4
#define PIN_RF_MISO   3
#define PIN_RF_MOSI   1
#define PIN_RF_CS     2     /* thêm 10k kéo lên 3V3 */
#define PIN_RF_GDO0   20
#define PIN_VBAT      0     /* ADC1_CH0, cầu chia 100k/100k + tụ 100 nF */
#define VBAT_DIVIDER  2.0f

/* Chân riêng cho bản Wokwi (CC1101 không có trên Wokwi nên các chân RF được rảnh) */
#define PIN_WK_THR    1
#define PIN_WK_ROLL   3
#define PIN_WK_PITCH  4
#define PIN_WK_RFOFF  2     /* nối GND = mất sóng */
#define PIN_WK_ARM    18
#define PIN_WK_RTL    19

/* ---- Driver ---- */
bool     imu_init(void);
bool     imu_read(imu_sample_t *s);          /* false = lỗi bus */
bool     imu_detects_freeze(void);           /* cảm biến thật luôn có nhiễu, mô phỏng thì không */
void     motor_init(void);
void     motor_write(const float m[4]);      /* 0..1 */
void     adc_init(void);
uint16_t adc_raw(int gpio);
float    battery_read_mv(void);
bool     rf_init(void);                      /* gọi trong task truyền thông */
void     rf_send(const uint8_t *d, size_t n);
size_t   rf_recv(uint8_t *d, size_t max, uint32_t wait_ms);
