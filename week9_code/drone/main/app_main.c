/* app_main.c - Drone mini ESP32-C3: 4 task FreeRTOS đúng như tầng 1 của Hình 2.
 *   Task Điều khiển  500 Hz  ưu tiên 20  Hình 5 (cột phải) + Hình 6
 *   Task An toàn     100 Hz  ưu tiên 15  Hình 3 + phần pin của Hình 7
 *   Task Truyền thông (theo gói) ưu tiên 12  Hình 7 (nhận lệnh, gửi telemetry)
 *   Task Log          50 Hz  ưu tiên 2   Hình 7, ô "Ghi log không nghẽn" */
#include "board.h"
#include "control.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "fc_config.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "safety.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "uav";

/* ---- Dữ liệu dùng chung giữa các task, bảo vệ bằng spinlock ---- */
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static struct {
    float roll, pitch, yaw;                 /* điều khiển -> an toàn, truyền thông, log */
    float m[4];
    bool  calib_ok, imu_ok;
    uint32_t exec_max_us, period_max_us, overrun;
    setpoint_t   sp;                        /* an toàn -> điều khiển */
    motor_mode_t mode;
    fsm_state_t  state;
    float        thr;
    battery_t    bat;
    proto_cmd_t  cmd;                       /* truyền thông -> an toàn */
    bool         has_cmd;
    rf_link_t    link;
} g = { .mode = MOTORS_OFF, .state = ST_BOOT };
#define LOCK()   portENTER_CRITICAL(&s_mux)
#define UNLOCK() portEXIT_CRITICAL(&s_mux)

typedef struct {
    uint32_t ms, rec_id, rf_lost_ms;
    float roll, pitch, yaw, roll_sp, pitch_sp, thr, m[4], vbat;
    uint32_t exec_us, period_us, overrun, crc_err;
    uint8_t state, why, loss_pct;
} log_rec_t;
static QueueHandle_t q_log;
static uint32_t s_log_drop;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* ===================== Task Điều khiển ===================== */
static TaskHandle_t h_ctrl;
static void on_tick(void *arg) { (void)arg; xTaskNotifyGive(h_ctrl); }

static void control_task(void *arg)
{
    (void)arg;
    static attitude_t att;
    static control_t  ctl;
    imu_sample_t s, last = { 0 };
    control_out_t out;
    int  bad = 0, frozen = 0;
    bool ok = false, calib = false;

    h_ctrl = xTaskGetCurrentTaskHandle();
    att_init(&att); control_reset(&ctl);
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    /* Hình 5: khởi tạo + kiểm tra kết nối. Lỗi thì báo và thử lại, FSM đứng ở BOOT nên không ARM được */
    while (!imu_init()) {
        ESP_LOGE(TAG, "LOI IMU: khong cho phep ARM, thu lai...");
        esp_task_wdt_reset();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    LOCK(); g.imu_ok = true; UNLOCK();
    ESP_LOGI(TAG, "IMU OK, dang hieu chuan: dat drone phang va dung yen");

    esp_timer_handle_t tm;
    const esp_timer_create_args_t ta = { .callback = on_tick, .name = "pid" };
    ESP_ERROR_CHECK(esp_timer_create(&ta, &tm));
    ESP_ERROR_CHECK(esp_timer_start_periodic(tm, 1000000 / FC_LOOP_HZ));

    int64_t prev = esp_timer_get_time();
    for (;;) {
        uint32_t ticks = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t t0 = esp_timer_get_time();
        uint32_t period = (uint32_t)(t0 - prev);
        prev = t0;

        /* Đọc dữ liệu thô */
        ok = imu_read(&s);
        if (ok && imu_detects_freeze()) {
            frozen = memcmp(&s, &last, sizeof s) == 0 ? frozen + 1 : 0;
            last = s;
        }
        bad = ok ? 0 : bad + 1;
        bool fault = bad >= FC_IMU_FAIL_MAX || frozen >= FC_IMU_FROZEN_MAX;

        if (ok) {
            if (calib) att_update(&att, &s, period < 10000 ? period * 1e-6f : FC_DT);
            else {
                calib_result_t r = att_calibrate(&att, &s);
                if (r == CALIB_MOVED) ESP_LOGW(TAG, "Drone bi lac hoac nghieng: hieu chuan lai");
                calib = r == CALIB_DONE;
            }
        }
        setpoint_t sp; motor_mode_t mode;
        LOCK(); sp = g.sp; mode = g.mode; UNLOCK();
        /* Lỗi IMU: ngắt motor ngay tại đây, không chờ Task An toàn */
        control_step(&ctl, fault ? MOTORS_OFF : mode, &sp, &att, FC_DT, &out);
        motor_write(out.m);

        uint32_t exec = (uint32_t)(esp_timer_get_time() - t0);
        LOCK();
        g.roll = att.roll; g.pitch = att.pitch; g.yaw = att.yaw;
        memcpy(g.m, out.m, sizeof g.m);
        g.calib_ok = calib; g.imu_ok = !fault;
        if (exec > g.exec_max_us) g.exec_max_us = exec;
        if (period > g.period_max_us) g.period_max_us = period;
        g.overrun += ticks - 1;
        UNLOCK();
        esp_task_wdt_reset();
    }
}

/* ===================== Task An toàn ===================== */
static void safety_task(void *arg)
{
    (void)arg;
    fsm_t fsm; battery_t bat = { 0 };
    uint32_t rec = 0; bool tick = false;
    fsm_init(&fsm, now_ms());
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(10));
        uint32_t now = now_ms();
        battery_update(&bat, battery_read_mv(), now);

        fsm_in_t in = { .now_ms = now, .bat_land = bat.land };
        log_rec_t r;
        LOCK();
        in.calib_ok = g.calib_ok; in.imu_ok = g.imu_ok; in.roll = g.roll; in.pitch = g.pitch;
        in.cmd = g.cmd; in.has_cmd = g.has_cmd; in.rf_lost_ms = rf_link_lost_ms(&g.link, now);
        UNLOCK();

        setpoint_t sp; motor_mode_t mode;
        fsm_step(&fsm, &in, &sp, &mode);

        LOCK();
        g.sp = sp; g.mode = mode; g.state = fsm.state; g.thr = fsm.thr; g.bat = bat;
        r = (log_rec_t){ .ms = now, .rf_lost_ms = in.rf_lost_ms, .roll = g.roll, .pitch = g.pitch, .yaw = g.yaw,
            .roll_sp = sp.roll, .pitch_sp = sp.pitch, .thr = fsm.thr, .vbat = bat.mv, .exec_us = g.exec_max_us,
            .period_us = g.period_max_us, .overrun = g.overrun, .crc_err = g.link.crc_err,
            .state = fsm.state, .why = fsm.why, .loss_pct = g.link.loss_pct };
        memcpy(r.m, g.m, sizeof r.m);
        tick = !tick;
        if (tick) g.exec_max_us = g.period_max_us = 0;
        UNLOCK();
        if (tick) {                                     /* 50 bản ghi/s, đầy hàng đợi thì bỏ, không chờ */
            r.rec_id = rec++;
            if (xQueueSend(q_log, &r, 0) != pdTRUE) s_log_drop++;
        }
        esp_task_wdt_reset();
    }
}

/* ===================== Task Truyền thông ===================== */
static void comm_task(void *arg)
{
    (void)arg;
    uint8_t buf[PROTO_MAX_LEN];
    LOCK(); rf_link_init(&g.link); UNLOCK();
    while (!rf_init()) { ESP_LOGE(TAG, "LOI RF: thu lai sau 1 s"); vTaskDelay(pdMS_TO_TICKS(1000)); }
    uint8_t seq = 0;
    for (;;) {
        size_t n = rf_recv(buf, sizeof buf, 5);         /* Có gói RF mới từ CC1101? */
        if (!n) continue;                               /* thời gian mất RF do Task An toàn tự tính */
        proto_cmd_t c;
        if (!proto_unpack_cmd(buf, n, &c)) {            /* CRC sai: KHÔNG reset bộ đếm mất sóng */
            LOCK(); rf_link_on_crc_error(&g.link); UNLOCK();
            continue;
        }
        proto_tlm_t t = { .seq = seq++, .ack_seq = c.seq };
        LOCK();
        if (!(c.flags & CMD_FLAG_SYNC)) {               /* Cập nhật setpoint & reset timer RF */
            rf_link_on_valid(&g.link, c.seq, now_ms());
            g.cmd = c; g.has_cmd = true;
        }
        t.vbat_mv = (uint16_t)g.bat.mv; t.state = g.state; t.loss_pct = g.link.loss_pct;
        t.roll_cdeg = (int16_t)(g.roll * 100); t.pitch_cdeg = (int16_t)(g.pitch * 100); t.yaw_cdeg = (int16_t)(g.yaw * 100);
        t.thr_pct = (uint8_t)(g.thr * 100 + 0.5f); t.loop_max_us = (uint16_t)g.exec_max_us;
        t.flags = (g.bat.warn ? TLM_FLAG_BAT_WARN : 0) | (g.bat.land ? TLM_FLAG_BAT_LAND : 0) |
                  (g.imu_ok ? 0 : TLM_FLAG_IMU_ERR) | (g.link.weak ? TLM_FLAG_RF_WEAK : 0);
        UNLOCK();
        /* Chỉ phát ngay sau khi nhận lệnh: hai phía không bao giờ phát đè lên nhau */
        rf_send(buf, proto_pack_tlm(&t, buf));
    }
}

/* ===================== Task Log ===================== */
static void log_task(void *arg)
{
    (void)arg;
    log_rec_t r; uint8_t prev = 0;
    printf("ms,rec,state,roll,pitch,yaw,roll_sp,pitch_sp,thr,m1,m2,m3,m4,vbat_mv,rf_lost_ms,loss_pct,crc_err,exec_us,period_us,overrun,log_drop\n");
    for (;;) {
        xQueueReceive(q_log, &r, portMAX_DELAY);
        if (r.state != prev) {
            printf("# %" PRIu32 " ms: %s -> %s (%s)\n", r.ms, fsm_state_name((fsm_state_t)prev), fsm_state_name((fsm_state_t)r.state), fsm_why_name((fsm_why_t)r.why));
            prev = r.state;
        }
#if CONFIG_UAV_LOG_TELEPLOT
        printf(">roll:%.2f\n>pitch:%.2f\n>roll_sp:%.2f\n>thr:%.3f\n>vbat:%.0f\n>state:%u\n", r.roll, r.pitch, r.roll_sp, r.thr, r.vbat, r.state);
#else
        printf("%" PRIu32 ",%" PRIu32 ",%u,%.2f,%.2f,%.2f,%.1f,%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.0f,%" PRIu32 ",%u,%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "\n",
               r.ms, r.rec_id, r.state, r.roll, r.pitch, r.yaw, r.roll_sp, r.pitch_sp, r.thr, r.m[0], r.m[1], r.m[2], r.m[3],
               r.vbat, r.rf_lost_ms == UINT32_MAX ? 0 : r.rf_lost_ms, r.loss_pct, r.crc_err, r.exec_us, r.period_us, r.overrun, s_log_drop);
#endif
    }
}

void app_main(void)
{
    motor_init();                                       /* việc đầu tiên: kéo cả 4 kênh PWM về 0 */
    adc_init();
    ESP_LOGI(TAG, "Ly do khoi dong: %d | failsafe %u/%u ms | PID %d Hz", esp_reset_reason(),
             (unsigned)FC_RF_FAILSAFE1_MS, (unsigned)FC_RF_FAILSAFE2_MS, FC_LOOP_HZ);
    q_log = xQueueCreate(64, sizeof(log_rec_t));
    xTaskCreate(log_task,     "log",       4096, NULL, 2,  NULL);
    xTaskCreate(comm_task,    "rf",        4096, NULL, 12, NULL);
    xTaskCreate(safety_task,  "an_toan",   4096, NULL, 15, NULL);
    xTaskCreate(control_task, "dieu_khien", 4096, NULL, 20, NULL);
}
