/* drv_adc.c - Hình 7, ô "Đọc ADC Pin LiPo 1S". Lọc trung bình 8 mẫu, phần lọc trượt nằm ở battery_update(). */
#include "board.h"

#if CONFIG_UAV_TARGET_SIL
float g_sil_vbat = 4000;
void     adc_init(void) {}
uint16_t adc_raw(int gpio) { (void)gpio; return 2048; }
float    battery_read_mv(void) { return g_sil_vbat; }
#else
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;

static void ch_init(int gpio)       /* trên ESP32-C3: GPIO0..4 = ADC1_CH0..4 */
{
    adc_oneshot_chan_cfg_t c = { .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12 };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, (adc_channel_t)gpio, &c));
}
void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t u = { .unit_id = ADC_UNIT_1 };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&u, &s_adc));
    ch_init(PIN_VBAT);
#if CONFIG_UAV_TARGET_WOKWI
    ch_init(PIN_WK_THR); ch_init(PIN_WK_ROLL); ch_init(PIN_WK_PITCH);
#endif
    adc_cali_curve_fitting_config_t k = { .unit_id = ADC_UNIT_1, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12 };
    if (adc_cali_create_scheme_curve_fitting(&k, &s_cali) != ESP_OK) s_cali = NULL;
}
uint16_t adc_raw(int gpio)
{
    int v = 0;
    return adc_oneshot_read(s_adc, (adc_channel_t)gpio, &v) == ESP_OK ? (uint16_t)v : 0;
}
float battery_read_mv(void)
{
    int sum = 0;
    for (int i = 0; i < 8; i++) sum += adc_raw(PIN_VBAT);
#if CONFIG_UAV_TARGET_WOKWI
    return 3000 + 1200.0f * sum / 8 / 4095;                /* chiết áp quét 3,0-4,2 V cho dễ thử */
#else
    int mv = 0;
    if (!s_cali || adc_cali_raw_to_voltage(s_cali, sum / 8, &mv) != ESP_OK) mv = sum / 8 * 2900 / 4095;
    return mv * VBAT_DIVIDER;
#endif
}
#endif
