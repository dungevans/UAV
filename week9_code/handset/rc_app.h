/* rc_app.h - Vòng lặp chính của tay cầm, bám đúng thứ tự các ô trong Hình 4.
 * Phần cứng được đưa vào qua rc_port_t: chỉ cần viết 4 hàm này bằng HAL là chạy trên STM32. */
#pragma once
#include "rc_logic.h"

typedef struct {
    void   (*read_inputs)(rc_raw_t *out);           /* đọc bộ đệm ADC+DMA và mức nút nhấn */
    void   (*rf_send)(const uint8_t *d, size_t n);  /* ghi FIFO CC1101 rồi phát, không chờ */
    size_t (*rf_recv)(uint8_t *d, size_t max);      /* 0 nếu chưa có gói nào từ lần gọi trước */
    void   (*draw)(const rc_t *rc, bool blink);     /* vẽ TFT, nên dùng DMA */
} rc_port_t;

typedef struct { rc_t rc; const rc_port_t *port; uint32_t t_ui; } rc_app_t;

void rc_app_init(rc_app_t *a, const rc_config_t *cfg, const rc_port_t *port, uint32_t now);
void rc_app_step(rc_app_t *a, uint32_t now);        /* gọi đều mỗi RC_PERIOD_MS */
