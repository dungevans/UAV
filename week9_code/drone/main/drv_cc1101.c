/* drv_cc1101.c - Driver RF CC1101 qua SPI (Hình 1, Hình 2 tầng 3). Bản Wokwi/SIL nằm ở virtual_handset.c */
#include "board.h"
#if CONFIG_UAV_TARGET_HW
#include "cc1101_config.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "cc1101";
static spi_device_handle_t s_spi;
static TaskHandle_t s_task;
static int64_t s_last_ok;
enum { SRES = 0x30, SRX = 0x34, STX = 0x35, SIDLE = 0x36, SFRX = 0x3A, SFTX = 0x3B,
       R_PARTNUM = 0x30, R_VERSION = 0x31, R_MARCSTATE = 0x35, R_RXBYTES = 0x3B, PATABLE = 0x3E, FIFO = 0x3F };

static void xfer(const uint8_t *tx, uint8_t *rx, size_t n)
{
    spi_transaction_t t = { .length = n * 8, .tx_buffer = tx, .rx_buffer = rx };
    ESP_ERROR_CHECK_WITHOUT_ABORT(spi_device_polling_transmit(s_spi, &t));
}
static void strobe(uint8_t c) { uint8_t r; xfer(&c, &r, 1); }
static void wreg(uint8_t a, uint8_t v) { uint8_t b[2] = { a, v }, r[2]; xfer(b, r, 2); }
static uint8_t rstat(uint8_t a) { uint8_t b[2] = { a | 0xC0, 0 }, r[2] = { 0 }; xfer(b, r, 2); return r[1]; }
static void enter_rx(void) { strobe(SIDLE); strobe(SFRX); strobe(SRX); }

static void IRAM_ATTR on_gdo0(void *arg)
{
    BaseType_t hp = pdFALSE;
    vTaskNotifyGiveFromISR(s_task, &hp);
    portYIELD_FROM_ISR(hp);
}

bool rf_init(void)
{
    s_task = xTaskGetCurrentTaskHandle();
    spi_bus_config_t b = { .mosi_io_num = PIN_RF_MOSI, .miso_io_num = PIN_RF_MISO, .sclk_io_num = PIN_RF_SCK,
                           .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = 64 };
    spi_device_interface_config_t d = { .clock_speed_hz = 4000000, .mode = 0, .spics_io_num = PIN_RF_CS,
                                        .queue_size = 1, .cs_ena_pretrans = 4, .cs_ena_posttrans = 2 };
    if (spi_bus_initialize(SPI2_HOST, &b, SPI_DMA_DISABLED) != ESP_OK ||
        spi_bus_add_device(SPI2_HOST, &d, &s_spi) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(5));
    strobe(SRES);
    vTaskDelay(pdMS_TO_TICKS(5));
    uint8_t pn = rstat(R_PARTNUM), ver = rstat(R_VERSION);
    ESP_LOGI(TAG, "PARTNUM=0x%02X VERSION=0x%02X PATABLE=0x%02X f=433.92 MHz", pn, ver, CC1101_PATABLE);
    if (ver == 0x00 || ver == 0xFF) { ESP_LOGE(TAG, "Khong thay CC1101"); return false; }
    for (size_t i = 0; i < sizeof CC1101_REGS / sizeof CC1101_REGS[0]; i++) wreg(CC1101_REGS[i][0], CC1101_REGS[i][1]);
    wreg(PATABLE, CC1101_PATABLE);

    gpio_config_t g = { .pin_bit_mask = 1ULL << PIN_RF_GDO0, .mode = GPIO_MODE_INPUT, .intr_type = GPIO_INTR_NEGEDGE };
    gpio_config(&g);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(PIN_RF_GDO0, on_gdo0, NULL);
    enter_rx();
    s_last_ok = esp_timer_get_time();
    return true;
}

void rf_send(const uint8_t *d, size_t n)
{
    uint8_t b[36] = { FIFO | 0x40, (uint8_t)n }, r[36];
    if (n > 32) return;
    memcpy(b + 2, d, n);
    strobe(SIDLE); strobe(SFTX);
    xfer(b, r, n + 2);
    strobe(STX);                       /* phát xong tự về RX nhờ MCSM1 */
}

size_t rf_recv(uint8_t *d, size_t max, uint32_t wait_ms)
{
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wait_ms));
    if (gpio_get_level(PIN_RF_GDO0)) return 0;          /* đang thu hoặc đang phát dở gói */
    uint8_t n = rstat(R_RXBYTES), m;
    while ((m = rstat(R_RXBYTES)) != n) n = m;          /* errata: đọc tới khi hai lần giống nhau */
    if (n == 0) {
        /* Im lặng quá lâu: chip có thể kẹt trạng thái, đưa về RX lại */
        if (esp_timer_get_time() - s_last_ok > 200000) {
            if ((rstat(R_MARCSTATE) & 0x1F) != 0x0D) enter_rx();
            s_last_ok = esp_timer_get_time();
        }
        return 0;
    }
    uint8_t tx[40] = { FIFO | 0xC0 }, rx[40] = { 0 };
    size_t total = n & 0x7F;
    bool bad = (n & 0x80) || total > 35 || total < 4;    /* tràn FIFO hoặc độ dài vô lý */
    size_t len = 0;
    if (!bad) {
        xfer(tx, rx, total + 1);
        len = rx[1];
        bad = len + 3 != total || len > max || !(rx[1 + len + 2] & 0x80);   /* bit CRC_OK phần cứng */
    }
    if (bad) { enter_rx(); d[0] = 0; return 1; }         /* báo lên tầng trên là một gói hỏng */
    memcpy(d, rx + 2, len);
    s_last_ok = esp_timer_get_time();
    return len;
}
#endif
