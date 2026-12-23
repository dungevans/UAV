#include "rc_app.h"

void rc_app_init(rc_app_t *a, const rc_config_t *cfg, const rc_port_t *port, uint32_t now)
{
    rc_init(&a->rc, cfg, now);
    a->port = port; a->t_ui = now;
}

void rc_app_step(rc_app_t *a, uint32_t now)
{
    rc_raw_t raw;
    uint8_t  buf[PROTO_MAX_LEN];
    size_t   n;

    a->port->read_inputs(&raw);                         /* Đọc ADC+DMA */
    rc_process_sticks(&a->rc, &raw, now);               /* Lọc nhiễu & Chuẩn hóa */
    rc_process_buttons(&a->rc, &raw, now);              /* Có ngắt nút ARM/RTL? -> Cập nhật cờ */

    /* Lấy telemetry đã nhận từ chu kỳ trước TRƯỚC khi phát: CC1101 là bán song công và chỉ có
     * một FIFO. Trong Hình 4 ô này đứng ngay sau ô gửi, lúc đó drone chưa kịp trả lời. */
    n = a->port->rf_recv(buf, sizeof buf);
    if (!n || !rc_on_packet(&a->rc, buf, n, now)) rc_on_no_packet(&a->rc, now);

    n = rc_build_packet(&a->rc, buf);                   /* Đóng gói & Gửi RF */
    a->port->rf_send(buf, n);

    rc_check_battery(&a->rc);                           /* Pin Drone/RC dưới ngưỡng? */
    if (now - a->t_ui >= RC_UI_PERIOD_MS) {             /* Cập nhật màn hình TFT */
        a->t_ui = now;
        a->port->draw(&a->rc, (now / 500) & 1);
    }
}
