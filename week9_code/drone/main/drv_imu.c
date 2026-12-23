/* drv_imu.c - Hình 5, ô "Khởi tạo I2C & GY-801", "Kết nối cảm biến hợp lệ?", "Đọc dữ liệu thô".
 * GY-801 = L3G4200D (gyro 0x69) + ADXL345 (accel 0x53) + HMC5883L + BMP180.
 * Từ kế và khí áp kế chưa đọc: chưa có lưu đồ nào dùng tới chúng. */
#include "board.h"

#if CONFIG_UAV_TARGET_SIL
#include "fc_config.h"
#include "quad_model.h"
quad_t g_quad;
float  g_quad_pwm[4];
bool imu_init(void) { quad_init(&g_quad); return true; }
bool imu_detects_freeze(void) { return true; }
bool imu_read(imu_sample_t *s) { quad_step(&g_quad, g_quad_pwm, FC_DT); quad_imu(&g_quad, s); return true; }

#else
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
static const char *TAG = "imu";
static i2c_master_bus_handle_t s_bus;
#define I2C_TIMEOUT_MS 4

static i2c_master_dev_handle_t add(uint8_t addr)
{
    i2c_device_config_t c = { .dev_addr_length = I2C_ADDR_BIT_LEN_7, .device_address = addr, .scl_speed_hz = 400000 };
    i2c_master_dev_handle_t h = NULL;
    return i2c_master_bus_add_device(s_bus, &c, &h) == ESP_OK ? h : NULL;
}
static bool wr(i2c_master_dev_handle_t d, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    return i2c_master_transmit(d, b, 2, I2C_TIMEOUT_MS) == ESP_OK;
}
static bool rd(i2c_master_dev_handle_t d, uint8_t reg, uint8_t *out, size_t n)
{
    return i2c_master_transmit_receive(d, &reg, 1, out, n, I2C_TIMEOUT_MS) == ESP_OK;
}
static bool bus_init(void)
{
    if (s_bus) return true;
    i2c_master_bus_config_t c = { .i2c_port = I2C_NUM_0, .sda_io_num = PIN_I2C_SDA, .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT, .glitch_ignore_cnt = 7, .flags.enable_internal_pullup = true };
    return i2c_new_master_bus(&c, &s_bus) == ESP_OK;
}

#if CONFIG_UAV_TARGET_HW
/* Xoay trục cảm biến về trục thân (x = mũi, y = trái, z = lên).
 * { trục nguồn, dấu }. PHẢI kiểm tra bằng tay theo README trước khi gắn cánh. */
static const struct { uint8_t src; int8_t sign; } MAP_G[3] = { {0, 1}, {1, 1}, {2, 1} },
                                                  MAP_A[3] = { {0, 1}, {1, 1}, {2, 1} };
static i2c_master_dev_handle_t s_gyro, s_acc;

bool imu_init(void)
{
    uint8_t id = 0;
    if (!bus_init()) return false;
    if (!s_gyro) s_gyro = add(0x69);
    if (!s_acc)  s_acc  = add(0x53);
    if (!s_gyro || !s_acc) return false;
    if (!rd(s_gyro, 0x0F, &id, 1) || id != 0xD3) { ESP_LOGE(TAG, "L3G4200D khong tra loi (id=0x%02X, can 0xD3)", id); return false; }
    id = 0;
    if (!rd(s_acc, 0x00, &id, 1) || id != 0xE5) { ESP_LOGE(TAG, "ADXL345 khong tra loi (id=0x%02X, can 0xE5)", id); return false; }
    return wr(s_gyro, 0x20, 0xFF)      /* CTRL_REG1: ODR 800 Hz, cắt 110 Hz, bật 3 trục */
        && wr(s_gyro, 0x23, 0xA0)      /* CTRL_REG4: BDU, dải đo 2000 dps */
        && wr(s_acc, 0x2C, 0x0D)       /* BW_RATE: 800 Hz */
        && wr(s_acc, 0x31, 0x0A)       /* DATA_FORMAT: full resolution, +-8 g */
        && wr(s_acc, 0x2D, 0x08);      /* POWER_CTL: đo liên tục */
}
bool imu_detects_freeze(void) { return true; }
bool imu_read(imu_sample_t *s)
{
    uint8_t g[6], a[6];
    if (!rd(s_gyro, 0x28 | 0x80, g, 6) || !rd(s_acc, 0x32, a, 6)) return false;
    float gv[3], av[3];
    for (int i = 0; i < 3; i++) {
        gv[i] = (int16_t)(g[2 * i] | g[2 * i + 1] << 8) * 0.070f;     /* 70 mdps/LSB */
        av[i] = (int16_t)(a[2 * i] | a[2 * i + 1] << 8) * 0.0039f;    /* 3,9 mg/LSB */
    }
    s->gx = MAP_G[0].sign * gv[MAP_G[0].src]; s->gy = MAP_G[1].sign * gv[MAP_G[1].src]; s->gz = MAP_G[2].sign * gv[MAP_G[2].src];
    s->ax = MAP_A[0].sign * av[MAP_A[0].src]; s->ay = MAP_A[1].sign * av[MAP_A[1].src]; s->az = MAP_A[2].sign * av[MAP_A[2].src];
    return true;
}

#else  /* Wokwi: MPU6050 */
static i2c_master_dev_handle_t s_mpu;
bool imu_init(void)
{
    uint8_t id = 0;
    if (!bus_init()) return false;
    if (!s_mpu) s_mpu = add(0x68);
    if (!s_mpu || !rd(s_mpu, 0x75, &id, 1) || id != 0x68) { ESP_LOGE(TAG, "MPU6050 khong tra loi (id=0x%02X)", id); return false; }
    return wr(s_mpu, 0x6B, 0x00) && wr(s_mpu, 0x1A, 0x02) && wr(s_mpu, 0x1B, 0x18) && wr(s_mpu, 0x1C, 0x10);
}
bool imu_detects_freeze(void) { return false; }
bool imu_read(imu_sample_t *s)
{
    uint8_t b[14];
    if (!rd(s_mpu, 0x3B, b, 14)) return false;
    #define W(i) ((float)(int16_t)(b[i] << 8 | b[(i) + 1]))
    s->ax = W(0) / 4096; s->ay = W(2) / 4096;  s->az = W(4) / 4096;
    s->gx = W(8) / 16.4f; s->gy = W(10) / 16.4f; s->gz = W(12) / 16.4f;
    return true;
}
#endif
#endif
