/* virtual_handset.c - Tay cầm ảo cho bản Wokwi và SIL. Chạy ĐÚNG mã nguồn trong ../handset (Hình 4),
 * gói tin vẫn được đóng gói, tính CRC, giải mã như thật, chỉ thay sóng RF bằng hàng đợi FreeRTOS. */
#include "board.h"
#if !CONFIG_UAV_TARGET_HW
#include "esp_log.h"
#include "esp_timer.h"
#include "fc_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "rc_app.h"
#include <string.h>

typedef struct { uint8_t n, d[PROTO_MAX_LEN]; } frame_t;
static QueueHandle_t q_up, q_dn;
static rc_app_t s_app;
static bool s_rf_on = true;

/* ---- phía drone ---- */
void rf_send(const uint8_t *d, size_t n)
{
    frame_t f = { .n = (uint8_t)n };
    memcpy(f.d, d, n);
    if (s_rf_on) xQueueOverwrite(q_dn, &f);
}
size_t rf_recv(uint8_t *d, size_t max, uint32_t wait_ms)
{
    frame_t f;
    if (xQueueReceive(q_up, &f, pdMS_TO_TICKS(wait_ms)) != pdTRUE || f.n > max) return 0;
    memcpy(d, f.d, f.n);
    return f.n;
}

/* ---- phía tay cầm ---- */
static void port_send(const uint8_t *d, size_t n)
{
    frame_t f = { .n = (uint8_t)n };
    memcpy(f.d, d, n);
    if (s_rf_on) xQueueSend(q_up, &f, 0);
}
static size_t port_recv(uint8_t *d, size_t max)
{
    frame_t f;
    if (xQueueReceive(q_dn, &f, 0) != pdTRUE || f.n > max) return 0;
    memcpy(d, f.d, f.n);
    return f.n;
}
static void port_draw(const rc_t *rc, bool blink) { (void)rc; (void)blink; }

#if CONFIG_UAV_TARGET_WOKWI
#include "driver/gpio.h"
static void inputs_init(void)
{
    gpio_config_t g = { .pin_bit_mask = 1ULL << PIN_WK_ARM | 1ULL << PIN_WK_RTL | 1ULL << PIN_WK_RFOFF,
                        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
    gpio_config(&g);
}
static void port_read(rc_raw_t *r)
{
    s_rf_on = gpio_get_level(PIN_WK_RFOFF);
    *r = (rc_raw_t){ .thr = adc_raw(PIN_WK_THR), .roll = adc_raw(PIN_WK_ROLL), .pitch = adc_raw(PIN_WK_PITCH),
        .yaw = 2048, .vbat_mv = 4000, .btn_arm = !gpio_get_level(PIN_WK_ARM), .btn_rtl = !gpio_get_level(PIN_WK_RTL) };
}
#else   /* SIL: người lái ảo theo kịch bản, giữ độ cao 1 m bằng cách nhìn mô hình */
#include "quad_model.h"
extern quad_t g_quad;
static void inputs_init(void) {}
static uint16_t adc_of(float x) { x = x > 1 ? 1 : (x < -1 ? -1 : x); return (uint16_t)(2048 + 2047 * x); }
static void port_read(rc_raw_t *r)
{
    float t = esp_timer_get_time() * 1e-6f;
    *r = (rc_raw_t){ 2048, 2048, 2048, 2048, 4000, false, false };
    r->btn_arm = t > 4.0f && t < 4.1f;
    if (t > 5 && t < 32) {
        float want = FC_THR_HOVER + 0.15f * (1.0f - g_quad.z) - 0.15f * g_quad.vz;
        r->thr = adc_of(8 * (want - (s_app.rc.thr - 1000) / 1000));
    }
    if (t > 14 && t < 15) r->roll = adc_of(0.5f);
    if (t > 15 && t < 16) r->roll = adc_of(-0.5f);
    s_rf_on = !((t > 18 && t < 19.5f) || t > 24);        /* mất sóng ngắn, rồi mất hẳn */
}
#endif

static void handset_task(void *arg)
{
    static const rc_port_t port = { port_read, port_send, port_recv, port_draw };
    static const rc_config_t cfg = { RC_THR_INCREMENTAL, {0, 2048, 4095, false}, {0, 2048, 4095, false},
                                     {0, 2048, 4095, false}, {0, 2048, 4095, false} };
    (void)arg;
    rc_app_init(&s_app, &cfg, &port, (uint32_t)(esp_timer_get_time() / 1000));
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        rc_app_step(&s_app, (uint32_t)(esp_timer_get_time() / 1000));
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(RC_PERIOD_MS));
    }
}
bool rf_init(void)
{
    q_up = xQueueCreate(4, sizeof(frame_t));
    q_dn = xQueueCreate(1, sizeof(frame_t));
    inputs_init();
    return xTaskCreate(handset_task, "tay_cam", 4096, NULL, 6, NULL) == pdPASS;
}
#endif
