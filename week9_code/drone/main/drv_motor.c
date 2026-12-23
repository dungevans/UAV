/* drv_motor.c - Hình 6, ô "Xuất 4 kênh PWM": LEDC 20 kHz, 11 bit, kích MOSFET AO3400 kênh N. */
#include "board.h"

#if CONFIG_UAV_TARGET_SIL
#include <string.h>
extern float g_quad_pwm[4];
void motor_init(void) {}
void motor_write(const float m[4]) { memcpy(g_quad_pwm, m, sizeof g_quad_pwm); }
#else
#include "driver/ledc.h"
#define DUTY_MAX 2047
void motor_init(void)
{
    const int pin[4] = { PIN_M1, PIN_M2, PIN_M3, PIN_M4 };
    ledc_timer_config_t t = { .speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_11_BIT,
        .timer_num = LEDC_TIMER_0, .freq_hz = 20000, .clk_cfg = LEDC_AUTO_CLK };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    for (int i = 0; i < 4; i++) {
        ledc_channel_config_t c = { .gpio_num = pin[i], .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)i, .timer_sel = LEDC_TIMER_0, .duty = 0 };
        ESP_ERROR_CHECK(ledc_channel_config(&c));
    }
}
void motor_write(const float m[4])
{
    for (int i = 0; i < 4; i++) {
        float x = m[i] > 0 ? (m[i] < 1 ? m[i] : 1) : 0;    /* NaN cũng thành 0 */
        ledc_set_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i, (uint32_t)(x * DUTY_MAX));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, (ledc_channel_t)i);
    }
}
#endif
